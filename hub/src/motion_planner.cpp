#include "motion_planner.hpp"

void MotionPlanner::updateLocalization(const OtosUpdate& update) {
    localization_ = update;
    // TODO: Use localization and race intent to produce drivetrain and downforce commands.
}
