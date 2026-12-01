#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "otos_odometry.hpp"

struct OtosUpdate {
    OtosOdometry odometry;
    bool valid;
};

struct OtosTaskConfig {
    otos::Bus& bus;
    QueueHandle_t navigation_queue;
};

void runOtosTask(void* context);
