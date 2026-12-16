#include "board_config.hpp"
#include "otos_esp_idf_bus.hpp"
#include "otos_task.hpp"
#include "ros_debug_task.hpp"
#include "track_progress.hpp"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/task.h"

namespace {
constexpr char kLogTag[] = "otos";
}

extern "C" void app_main() {
    using namespace hub_board;
    if (kOtosSdaGpio < 0 || kOtosSclGpio < 0 || kOtosSdaGpio == kOtosSclGpio) {
        ESP_LOGW(kLogTag, "Set distinct OTOS SDA and SCL GPIO numbers in menuconfig > Hub hardware");
        return;
    }

    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = static_cast<gpio_num_t>(kOtosSdaGpio);
    bus_config.scl_io_num = static_cast<gpio_num_t>(kOtosSclGpio);
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;

    i2c_master_bus_handle_t master = nullptr;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &master));

    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = otos::kI2cAddress;
    device_config.scl_speed_hz = kOtosI2cHz;

    i2c_master_dev_handle_t device = nullptr;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(master, &device_config, &device));

    static OtosEspIdfBus bus(master, device);
    static StaticQueue_t navigation_control;
    alignas(OtosUpdate) static uint8_t navigation_storage[sizeof(OtosUpdate)];
    const auto navigation_queue = xQueueCreateStatic(1, sizeof(OtosUpdate),
                                                      navigation_storage, &navigation_control);
    ESP_ERROR_CHECK(navigation_queue ? ESP_OK : ESP_ERR_NO_MEM);

#ifdef CONFIG_HUB_ROS_DEBUG
    static StaticQueue_t debug_control;
    alignas(OtosUpdate) static uint8_t debug_storage[sizeof(OtosUpdate)];
    const auto debug_queue = xQueueCreateStatic(1, sizeof(OtosUpdate), debug_storage, &debug_control);
    static OtosTaskConfig otos_config{bus, navigation_queue, debug_queue};
#else
    static OtosTaskConfig otos_config{bus, navigation_queue};
#endif
    ESP_ERROR_CHECK(xTaskCreate(runTrackProgressTask, "track_progress", 4096,
                                navigation_queue, 4, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(runOtosTask, "otos_sensor", 4096,
                                &otos_config, 5, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
#ifdef CONFIG_HUB_ROS_DEBUG
    if (!debug_queue || xTaskCreate(runRosDebugTask, "ros_debug", 8192,
                                    debug_queue, 1, nullptr) != pdPASS) {
        ESP_LOGW(kLogTag, "Could not start optional ROS debug task");
    }
#endif
}
