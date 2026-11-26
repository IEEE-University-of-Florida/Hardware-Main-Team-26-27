#pragma once

#include <array>

#include "otos_localization.hpp"

struct OtosOdometryConfig {
    // Planar entries are x, y, and yaw. These defaults are for bench use.
    std::array<float, 3> pose_variance = {{1e-3f, 1e-3f, 1e-3f}};
    std::array<float, 3> pose_drift_per_meter = {{5e-3f, 5e-3f, 5e-3f}};
    float standstill_deadband_m = 0.001f;
    float warning_variance_factor = 4.0f;
    std::array<float, 3> twist_variance = {{1e-3f, 1e-3f, 1e-3f}};
};

struct OtosOdometry {
    uint64_t monotonic_time_us;
    otos::Pose odom_pose;
    float orientation_z;
    float orientation_w;
    float body_velocity_x;
    float body_velocity_y;
    float yaw_rate;
    float body_accel_x;
    float body_accel_y;
    std::array<float, 36> pose_covariance;
    std::array<float, 36> twist_covariance;
};

class OtosOdometryConverter {
public:
    explicit OtosOdometryConverter(const OtosOdometryConfig& config = OtosOdometryConfig{});

    // Pose is in odom and twist is in base_link. Invalid samples leave output unchanged.
    bool update(const OtosSample& sample, OtosOdometry& output);
    // Reset the distance model when the sensor is deliberately re-zeroed.
    void reset();

private:
    void breakDistanceSegment();
    OtosOdometryConfig config_;
    std::array<float, 36> twist_covariance_;
    float distance_m_ = 0.0f;
    otos::Pose previous_position_{};
    bool has_previous_position_ = false;
};
