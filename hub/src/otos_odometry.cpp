#include "otos_odometry.hpp"

#include <cmath>
#include <cstddef>

namespace {
constexpr float kUnmeasuredVariance = 1e6f;

std::array<float, 36> planarCovariance(const std::array<float, 3>& variance) {
    std::array<float, 36> covariance{};
    covariance[0] = variance[0];
    covariance[7] = variance[1];
    covariance[14] = kUnmeasuredVariance;  // z
    covariance[21] = kUnmeasuredVariance;  // roll
    covariance[28] = kUnmeasuredVariance;  // pitch
    covariance[35] = variance[2];
    return covariance;
}
}

OtosOdometryConverter::OtosOdometryConverter(const OtosOdometryConfig& config)
    : config_(config), twist_covariance_(planarCovariance(config.twist_variance)) {}

bool OtosOdometryConverter::update(const OtosSample& sample, OtosOdometry& output) {
    if (!sample.valid()) {
        breakDistanceSegment();
        return false;
    }

    if (has_previous_position_) {
        const float dx = sample.position.x - previous_position_.x;
        const float dy = sample.position.y - previous_position_.y;
        const float delta_squared = dx * dx + dy * dy;
        const float deadband = config_.standstill_deadband_m;
        if (delta_squared > deadband * deadband) {
            distance_m_ += std::sqrt(delta_squared);
            previous_position_ = sample.position;
        }
    } else {
        previous_position_ = sample.position;
        has_previous_position_ = true;
    }

    auto variance = config_.pose_variance;
    const float warning_factor = sample.status.hasWarning() ? config_.warning_variance_factor : 1.0f;
    for (std::size_t axis = 0; axis < variance.size(); ++axis) {
        const float drift = config_.pose_drift_per_meter[axis] * distance_m_;
        variance[axis] = (variance[axis] + drift * drift) * warning_factor;
    }

    const float yaw = sample.position.h;
    const float cosine = std::cos(yaw);
    const float sine = std::sin(yaw);
    output.monotonic_time_us = sample.monotonic_time_us;
    output.odom_pose = sample.position;
    output.orientation_z = std::sin(yaw / 2.0f);
    output.orientation_w = std::cos(yaw / 2.0f);
    // Express the tracking-frame velocity in the robot's axes with R(-yaw).
    output.body_velocity_x = cosine * sample.velocity.x + sine * sample.velocity.y;
    output.body_velocity_y = -sine * sample.velocity.x + cosine * sample.velocity.y;
    output.yaw_rate = sample.velocity.h;
    output.body_accel_x = cosine * sample.acceleration.x + sine * sample.acceleration.y;
    output.body_accel_y = -sine * sample.acceleration.x + cosine * sample.acceleration.y;
    output.pose_covariance = planarCovariance(variance);
    output.twist_covariance = twist_covariance_;
    for (const auto axis : {0, 7, 35}) {
        output.twist_covariance[axis] *= warning_factor;
    }
    return true;
}

void OtosOdometryConverter::breakDistanceSegment() {
    has_previous_position_ = false;
}

void OtosOdometryConverter::reset() {
    distance_m_ = 0.0f;
    breakDistanceSegment();
}
