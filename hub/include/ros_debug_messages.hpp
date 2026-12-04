#pragma once

#include <algorithm>

#include "otos_odometry.hpp"

namespace ros_debug {
constexpr int64_t kNanosPerSecond = 1000000000;
constexpr int64_t kMaxSampleAgeUs = 500000;

inline int64_t sampleEpochNanos(int64_t epoch_now_ns, int64_t monotonic_now_us,
                                uint64_t sample_time_us) {
    if (monotonic_now_us < 0 || sample_time_us > static_cast<uint64_t>(monotonic_now_us)) return 0;
    const int64_t age_us = monotonic_now_us - static_cast<int64_t>(sample_time_us);
    if (age_us > kMaxSampleAgeUs || epoch_now_ns <= age_us * 1000) return 0;
    return epoch_now_ns - age_us * 1000;
}

template <typename Stamp>
void fillStamp(Stamp& stamp, int64_t epoch_ns) {
    stamp.sec = static_cast<int32_t>(epoch_ns / kNanosPerSecond);
    stamp.nanosec = static_cast<uint32_t>(epoch_ns % kNanosPerSecond);
}

template <typename Message>
void fillOdometry(Message& message, const OtosOdometry& data, int64_t epoch_ns) {
    fillStamp(message.header.stamp, epoch_ns);
    auto& pose = message.pose.pose;
    pose.position.x = data.odom_pose.x;
    pose.position.y = data.odom_pose.y;
    pose.position.z = 0.0;
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = data.orientation_z;
    pose.orientation.w = data.orientation_w;
    auto& twist = message.twist.twist;
    twist.linear.x = data.body_velocity_x;
    twist.linear.y = data.body_velocity_y;
    twist.linear.z = 0.0;
    twist.angular.x = 0.0;
    twist.angular.y = 0.0;
    twist.angular.z = data.yaw_rate;
    std::copy(data.pose_covariance.begin(), data.pose_covariance.end(), message.pose.covariance);
    std::copy(data.twist_covariance.begin(), data.twist_covariance.end(), message.twist.covariance);
}

template <typename Message>
void fillImu(Message& message, const OtosOdometry& data, int64_t epoch_ns) {
    fillStamp(message.header.stamp, epoch_ns);
    message.orientation.x = 0.0;
    message.orientation.y = 0.0;
    message.orientation.z = data.orientation_z;
    message.orientation.w = data.orientation_w;
    message.angular_velocity.x = 0.0;
    message.angular_velocity.y = 0.0;
    message.angular_velocity.z = data.yaw_rate;
    message.linear_acceleration.x = data.body_accel_x;
    message.linear_acceleration.y = data.body_accel_y;
    message.linear_acceleration.z = 0.0;

    // OTOS supplies only planar acceleration and yaw. XY acceleration variance
    // is also unknown until characterized on the robot, so use the same value.
    constexpr double kUnknownVariance = 1e6;
    std::fill_n(message.orientation_covariance, 9, 0.0);
    std::fill_n(message.angular_velocity_covariance, 9, 0.0);
    std::fill_n(message.linear_acceleration_covariance, 9, 0.0);
    for (const auto axis : {0, 4}) {
        message.orientation_covariance[axis] = kUnknownVariance;
        message.angular_velocity_covariance[axis] = kUnknownVariance;
        message.linear_acceleration_covariance[axis] = kUnknownVariance;
    }
    message.orientation_covariance[8] = data.pose_covariance[35];
    message.angular_velocity_covariance[8] = data.twist_covariance[35];
    message.linear_acceleration_covariance[8] = kUnknownVariance;
}
}
