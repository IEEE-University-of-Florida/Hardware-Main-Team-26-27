#include "track_progress.hpp"

#include "motion_planner.hpp"
#include "sdkconfig.h"

void runTrackProgressTask(void* navigation_queue) {
    const auto queue = static_cast<QueueHandle_t>(navigation_queue);
    constexpr TickType_t kStaleTimeout = pdMS_TO_TICKS(3000 / CONFIG_HUB_OTOS_RATE_HZ);
    MotionPlanner planner;
    while (true) {
        OtosUpdate update{};
        if (xQueueReceive(queue, &update, kStaleTimeout) != pdTRUE) {
            update.valid = false;
        }
        planner.updateLocalization(update);
        // TODO: Use the valid pose and course observations to count lap crossings.
    }
}
