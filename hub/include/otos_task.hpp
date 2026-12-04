#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

#include "otos_odometry.hpp"

struct OtosUpdate {
    OtosOdometry odometry;
    bool valid;
};

struct OtosTaskConfig {
    otos::Bus& bus;
    QueueHandle_t navigation_queue;
#ifdef CONFIG_HUB_ROS_DEBUG
    QueueHandle_t debug_queue;
#endif
};

void runOtosTask(void* context);
