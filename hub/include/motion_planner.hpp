#pragma once

#include "otos_task.hpp"

class MotionPlanner {
public:
    void updateLocalization(const OtosUpdate& update);
    const OtosUpdate& localization() const { return localization_; }

private:
    OtosUpdate localization_{};
};
