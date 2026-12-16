#include "ros_debug_task.hpp"

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "nav_msgs/msg/odometry.h"
#include "rcl/error_handling.h"
#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rmw_microros/rmw_microros.h"
#include "rosidl_runtime_c/string_functions.h"
#include "sensor_msgs/msg/imu.h"
#include "sdkconfig.h"

#include "otos_task.hpp"
#include "ros_debug_messages.hpp"

#if defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) || defined(CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG) || defined(CONFIG_ESP_CONSOLE_USB_CDC)
#error "HUB_ROS_DEBUG requires native USB reserved for XRCE-DDS. Use UART0 or no console and disable the secondary USB console."
#endif

namespace {
constexpr char kTag[] = "ros_debug";
constexpr int kAgentTimeoutMs = 100;
constexpr int64_t kAgentCheckUs = 1000000;
constexpr int64_t kClockResyncUs = 10000000;

bool openUsb(uxrCustomTransport*) { return true; }
bool closeUsb(uxrCustomTransport*) { return true; }

size_t writeUsb(uxrCustomTransport*, const uint8_t* data, size_t length, uint8_t* error) {
    const int count = usb_serial_jtag_write_bytes(data, length, pdMS_TO_TICKS(20));
    *error = count < 0 ? 1 : 0;
    return count > 0 ? static_cast<size_t>(count) : 0;
}

size_t readUsb(uxrCustomTransport*, uint8_t* data, size_t length, int timeout_ms, uint8_t* error) {
    const auto wait_ticks = timeout_ms > 0 ? pdMS_TO_TICKS(timeout_ms) : 0;
    const int count = usb_serial_jtag_read_bytes(data, static_cast<uint32_t>(length), wait_ticks);
    *error = count < 0 ? 1 : 0;
    return count > 0 ? static_cast<size_t>(count) : 0;
}

struct RosSession {
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support{};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t odom = rcl_get_zero_initialized_publisher();
    rcl_publisher_t imu = rcl_get_zero_initialized_publisher();
    bool has_support = false;
    bool has_node = false;
    bool has_odom = false;
    bool has_imu = false;

    bool connect() {
        // rclc retains the allocator pointer and can fail after opening its context.
        const auto result = rclc_support_init(&support, 0, nullptr, &allocator);
        has_support = rcl_context_is_valid(&support.context);
        if (result != RCL_RET_OK) return false;
        auto node_options = rcl_node_get_default_options();
        // Reserve the two publisher slots for sensor messages.
        node_options.enable_rosout = false;
        has_node = rclc_node_init_with_options(&node, "otos_odometry", "", &support,
                                              &node_options) == RCL_RET_OK;
        if (rcl_node_options_fini(&node_options) != RCL_RET_OK) rcl_reset_error();
        if (!has_node) return false;
        has_odom = rclc_publisher_init_best_effort(&odom, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom") == RCL_RET_OK;
        if (!has_odom) return false;
        has_imu = rclc_publisher_init_best_effort(&imu, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu") == RCL_RET_OK;
        return has_imu;
    }

    ~RosSession() {
        if (!has_support) return;
        // The cable may be gone. Release local entities without waiting for acknowledgments.
        rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
        if (has_imu && rcl_publisher_fini(&imu, &node) != RCL_RET_OK) rcl_reset_error();
        if (has_odom && rcl_publisher_fini(&odom, &node) != RCL_RET_OK) rcl_reset_error();
        if (has_node && rcl_node_fini(&node) != RCL_RET_OK) rcl_reset_error();
        if (rclc_support_fini(&support) != RCL_RET_OK) rcl_reset_error();
    }
};

void publishSession(RosSession& session, QueueHandle_t queue, nav_msgs__msg__Odometry& odom,
                    sensor_msgs__msg__Imu& imu) {
    if (rmw_uros_sync_session(kAgentTimeoutMs) != RMW_RET_OK) return;
    int64_t next_check = esp_timer_get_time() + kAgentCheckUs;
    int64_t next_sync = esp_timer_get_time() + kClockResyncUs;
    while (true) {
        OtosUpdate update{};
        const bool received = xQueueReceive(queue, &update, pdMS_TO_TICKS(100)) == pdTRUE;
        const int64_t now = esp_timer_get_time();
        if (now >= next_check) {
            if (rmw_uros_ping_agent(kAgentTimeoutMs, 1) != RMW_RET_OK) return;
            next_check = now + kAgentCheckUs;
        }
        if (now >= next_sync) {
            if (rmw_uros_sync_session(kAgentTimeoutMs) != RMW_RET_OK) return;
            next_sync = now + kClockResyncUs;
        }
        if (!received || !update.valid) continue;

        const int64_t epoch = rmw_uros_epoch_nanos();
        const int64_t stamp = ros_debug::sampleEpochNanos(epoch, esp_timer_get_time(),
                                                         update.odometry.monotonic_time_us);
        if (stamp == 0) continue;
        ros_debug::fillOdometry(odom, update.odometry, stamp);
        ros_debug::fillImu(imu, update.odometry, stamp);
        if (rcl_publish(&session.odom, &odom, nullptr) != RCL_RET_OK ||
            rcl_publish(&session.imu, &imu, nullptr) != RCL_RET_OK) return;
    }
}
}

void runRosDebugTask(void* debug_queue) {
    const auto queue = static_cast<QueueHandle_t>(debug_queue);
    usb_serial_jtag_driver_config_t usb_config{};
    usb_config.tx_buffer_size = 2048;
    usb_config.rx_buffer_size = 2048;
    if (usb_serial_jtag_driver_install(&usb_config) != ESP_OK) {
        ESP_LOGW(kTag, "USB serial driver unavailable");
        vTaskDelete(nullptr);
        return;
    }

    nav_msgs__msg__Odometry odom{};
    sensor_msgs__msg__Imu imu{};
    // Assign the frame strings once. Publish only updates numeric fields.
    const bool frames_ready = rosidl_runtime_c__String__assign(&odom.header.frame_id, "odom") &&
        rosidl_runtime_c__String__assign(&odom.child_frame_id, "base_link") &&
        rosidl_runtime_c__String__assign(&imu.header.frame_id, "base_link");
    if (frames_ready && rmw_uros_set_custom_transport(true, nullptr, openUsb, closeUsb,
                                                       writeUsb, readUsb) == RMW_RET_OK) {
        while (true) {
            if (rmw_uros_ping_agent(kAgentTimeoutMs, 1) == RMW_RET_OK) {
                RosSession session;
                if (session.connect()) publishSession(session, queue, odom, imu);
                rcl_reset_error();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    ESP_LOGW(kTag, "Could not initialize micro-ROS debug transport");
    rosidl_runtime_c__String__fini(&imu.header.frame_id);
    rosidl_runtime_c__String__fini(&odom.child_frame_id);
    rosidl_runtime_c__String__fini(&odom.header.frame_id);
    usb_serial_jtag_driver_uninstall();
    vTaskDelete(nullptr);
}
