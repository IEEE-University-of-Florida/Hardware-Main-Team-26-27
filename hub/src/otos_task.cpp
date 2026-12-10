#include "otos_task.hpp"

#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace {
constexpr char kTag[] = "otos";
constexpr TickType_t kSamplePeriod =
    (configTICK_RATE_HZ + CONFIG_HUB_OTOS_RATE_HZ / 2) / CONFIG_HUB_OTOS_RATE_HZ;
static_assert(kSamplePeriod > 0, "OTOS sample rate exceeds the FreeRTOS tick rate");

constexpr float kMillimetersToMeters = 0.001f;
constexpr float kMillidegreesToRadians = 3.14159265358979323846f / 180000.0f;
constexpr OtosCalibration kCalibration{
    CONFIG_HUB_OTOS_LINEAR_SCALAR_MILLI / 1000.0f,
    CONFIG_HUB_OTOS_ANGULAR_SCALAR_MILLI / 1000.0f,
    {CONFIG_HUB_OTOS_OFFSET_X_MM * kMillimetersToMeters,
     CONFIG_HUB_OTOS_OFFSET_Y_MM * kMillimetersToMeters,
     CONFIG_HUB_OTOS_OFFSET_YAW_MDEG * kMillidegreesToRadians}
};
}

void runOtosTask(void* context) {
    const auto& config = *static_cast<const OtosTaskConfig*>(context);
    OtosLocalization localization;
    OtosOdometryConverter converter;
    ESP_LOGI(kTag, "Keep the robot still during OTOS calibration");
    auto result = localization.begin(config.bus, kCalibration);
    while (result != otos::Err::Ok) {
        ESP_LOGW(kTag, "Startup failed: %s; retrying in 2 seconds", otos::errName(result));
        vTaskDelay(pdMS_TO_TICKS(2000));
        result = localization.begin(config.bus, kCalibration);
    }

#ifdef CONFIG_HUB_OTOS_CALIBRATION_PRINT
    ESP_LOGI(kTag, "OTOS_CAL,time_us,x_m,y_m,yaw_rad,vx_body_mps,vy_body_mps,yaw_rate_radps,status");
#endif

    unsigned samples_since_log = 0;
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        OtosSample sample{};
        OtosUpdate update{};
        const auto now_us = static_cast<uint64_t>(esp_timer_get_time());
        update.odometry.monotonic_time_us = now_us;
        result = localization.read(now_us, sample);
        update.valid = result == otos::Err::Ok && converter.update(sample, update.odometry);
        xQueueOverwrite(config.navigation_queue, &update);
#ifdef CONFIG_HUB_ROS_DEBUG
        if (config.debug_queue) xQueueOverwrite(config.debug_queue, &update);
#endif

        if (++samples_since_log == CONFIG_HUB_OTOS_LOG_INTERVAL) {
            samples_since_log = 0;
            if (result != otos::Err::Ok) {
                ESP_LOGW(kTag, "Read failed: %s", otos::errName(result));
#ifdef CONFIG_HUB_OTOS_CALIBRATION_PRINT
            } else if (update.valid) {
                const auto& reading = update.odometry;
                ESP_LOGI(kTag, "OTOS_CAL,%" PRIu64 ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u",
                         reading.monotonic_time_us, reading.odom_pose.x, reading.odom_pose.y,
                         reading.odom_pose.h, reading.body_velocity_x, reading.body_velocity_y,
                         reading.yaw_rate, static_cast<unsigned>(sample.status.raw));
#endif
            } else if (sample.status.anyProblem()) {
                ESP_LOGW(kTag, "Tracking status: 0x%02x", static_cast<unsigned>(sample.status.raw));
            } else {
                const auto& pose = update.odometry.odom_pose;
                ESP_LOGI(kTag, "x=%.3f m y=%.3f m yaw=%.3f rad", pose.x, pose.y, pose.h);
            }
        }

        if (xTaskDelayUntil(&last_wake, kSamplePeriod) == pdFALSE) {
            // Rebase after a bus timeout instead of issuing a burst of catch-up reads.
            last_wake = xTaskGetTickCount();
        }
    }
}
