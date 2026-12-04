#include "ros_debug_messages.hpp"

#include <cstdio>

namespace {
// The firmware instantiates the same functions with generated ROS C structs.
struct Stamp { int32_t sec; uint32_t nanosec; };
struct Header { Stamp stamp; const char* frame_id; };
struct Vector { double x, y, z; };
struct Quaternion { double x, y, z, w; };
struct Pose { Vector position; Quaternion orientation; };
struct Twist { Vector linear, angular; };
struct Odometry {
    Header header;
    const char* child_frame_id;
    struct { Pose pose; double covariance[36]; } pose;
    struct { Twist twist; double covariance[36]; } twist;
};
struct Imu {
    Header header;
    Quaternion orientation;
    Vector angular_velocity;
    Vector linear_acceleration;
    double orientation_covariance[9];
    double angular_velocity_covariance[9];
    double linear_acceleration_covariance[9];
};

int failures = 0;
#define CHECK(condition) do { if (!(condition)) { std::printf("Failed: %s\n", #condition); ++failures; } } while (false)
}

int main() {
    const int64_t stamp = ros_debug::sampleEpochNanos(1700000000000001000, 101, 99);
    CHECK(stamp == 1699999999999999000);
    CHECK(ros_debug::sampleEpochNanos(1, 101, 102) == 0);
    CHECK(ros_debug::sampleEpochNanos(1700000000000001000, 600001, 1) == 0);
    CHECK(ros_debug::sampleEpochNanos(0, 101, 99) == 0);

    OtosOdometry data{};
    data.odom_pose = {2.0f, -4.0f, 1.0f};
    data.orientation_z = 0.5f;
    data.orientation_w = 0.75f;
    data.body_velocity_x = 3.0f;
    data.body_velocity_y = -5.0f;
    data.yaw_rate = 1.25f;
    data.body_accel_x = 6.0f;
    data.body_accel_y = -7.0f;
    data.pose_covariance[35] = 0.125f;
    data.twist_covariance[35] = 0.25f;

    Odometry odom{};
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.twist.twist.angular.x = 42.0;
    const auto odom_frame = odom.header.frame_id;
    const auto child_frame = odom.child_frame_id;
    ros_debug::fillOdometry(odom, data, stamp);
    CHECK(odom.header.stamp.sec == 1699999999 && odom.header.stamp.nanosec == 999999000);
    CHECK(odom.header.frame_id == odom_frame && odom.child_frame_id == child_frame);
    CHECK(odom.pose.pose.position.x == 2.0 && odom.pose.pose.position.y == -4.0 && odom.pose.pose.position.z == 0);
    CHECK(odom.pose.pose.orientation.z == 0.5 && odom.pose.pose.orientation.w == 0.75);
    CHECK(odom.twist.twist.linear.x == 3.0 && odom.twist.twist.linear.y == -5.0);
    CHECK(odom.twist.twist.angular.x == 0 && odom.twist.twist.angular.z == 1.25);
    CHECK(odom.pose.covariance[35] == 0.125 && odom.twist.covariance[35] == 0.25);

    Imu imu{};
    imu.header.frame_id = child_frame;
    imu.orientation_covariance[1] = 42.0;
    imu.linear_acceleration.z = 42.0;
    ros_debug::fillImu(imu, data, stamp);
    CHECK(imu.header.frame_id == child_frame);
    CHECK(imu.header.stamp.sec == odom.header.stamp.sec && imu.header.stamp.nanosec == odom.header.stamp.nanosec);
    CHECK(imu.orientation.z == 0.5 && imu.orientation.w == 0.75);
    CHECK(imu.angular_velocity.x == 0 && imu.angular_velocity.y == 0 && imu.angular_velocity.z == 1.25);
    CHECK(imu.linear_acceleration.x == 6.0 && imu.linear_acceleration.y == -7.0 && imu.linear_acceleration.z == 0);
    CHECK(imu.orientation_covariance[0] == 1e6 && imu.orientation_covariance[4] == 1e6);
    CHECK(imu.orientation_covariance[1] == 0 && imu.orientation_covariance[8] == 0.125);
    CHECK(imu.angular_velocity_covariance[0] == 1e6 && imu.angular_velocity_covariance[4] == 1e6);
    CHECK(imu.angular_velocity_covariance[8] == 0.25 && imu.linear_acceleration_covariance[8] == 1e6);
    return failures == 0 ? 0 : 1;
}
