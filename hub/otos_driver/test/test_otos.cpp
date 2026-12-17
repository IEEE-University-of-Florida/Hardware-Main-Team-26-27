// test_otos.cpp - runs the driver against the simulated sensor.
// Expected values are computed by hand from the sensor's full-scale ranges
// (not by re-using the driver's constants), so a wrong constant fails here.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "otos.h"
#include "otos_localization.hpp"
#include "otos_odometry.hpp"
#include "sim_otos.h"

using namespace otos;

static int g_pass = 0, g_fail = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (cond) { g_pass++; }                                            \
        else { g_fail++; printf("FAIL line %d: %s\n", __LINE__, #cond); }  \
    } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static void testConnect() {
    { SimBus s; Otos o; CHECK(o.begin(s) == Err::Ok); }
    { SimBus s; s.present = false; Otos o; CHECK(o.begin(s) == Err::NotFound);
      CHECK(o.resetTracking() == Err::NotBegun); }  // failed begin leaves it unusable
    { SimBus s; s.regs[0] = 0x12; Otos o; CHECK(o.begin(s) == Err::BadProductId); }
    { SimBus s; s.failAfterOps = 0; Otos o; CHECK(o.begin(s) == Err::Bus); }
    { Otos o; CHECK(o.isConnected() == Err::NotBegun); }
    { SimBus s; Otos o; o.begin(s); uint8_t hw = 0, fw = 0;
      CHECK(o.getVersion(hw, fw) == Err::Ok); CHECK(hw == 0x10 && fw == 0x10); }
}

static void testSelfTest() {
    { SimBus s; Otos o; o.begin(s); CHECK(o.selfTest() == Err::Ok);
      CHECK((s.regs[0x0F] & 0x04) != 0); }
    { SimBus s; s.selfTestPasses = false; Otos o; o.begin(s);
      CHECK(o.selfTest() == Err::SelfTestFailed); }
    { SimBus s; s.selfTestNeverEnds = true; Otos o; o.begin(s);
      CHECK(o.selfTest() == Err::Timeout); }
}

static void testCalibrate() {
    { SimBus s; Otos o; o.begin(s);
      CHECK(o.calibrateImu() == Err::Ok); CHECK(s.regs[0x06] == 0);
      CHECK(s.totalDelayMs < 200); }
    { SimBus s; s.calibStuck = true; Otos o; o.begin(s);
      CHECK(o.calibrateImu(50) == Err::Timeout); }
    { SimBus s; Otos o; o.begin(s); CHECK(o.calibrateImu(0) == Err::OutOfRange); }
    { SimBus s; Otos o; o.begin(s);
      CHECK(o.calibrateImu(200, false) == Err::Ok); CHECK(s.regs[0x06] == 200);
      uint8_t left = 0; CHECK(o.imuCalibrationRemaining(left) == Err::Ok);
      CHECK(left == 100); }  // sim drops 100 per read
}

static void testDecode() {
    SimBus s; Otos o; o.begin(s);
    Pose p;

    // +-10 m, +-pi full scale
    s.setRaw16(0x20, 16384); s.setRaw16(0x22, -32768); s.setRaw16(0x24, 16384);
    CHECK(o.getPosition(p) == Err::Ok);
    NEAR(p.x, 5.0f, 1e-4f);
    NEAR(p.y, -10.0f, 1e-4f);
    NEAR(p.h, 90.0f, 1e-3f);

    // explicit little-endian bytes: 0x1234 = 4660 -> 4660 * 10 / 32768
    s.regs[0x20] = 0x34; s.regs[0x21] = 0x12;
    o.getPosition(p);
    NEAR(p.x, 1.4221191f, 1e-4f);

    // small negative: 0xFFFF = -1 raw
    s.regs[0x20] = 0xFF; s.regs[0x21] = 0xFF;
    o.getPosition(p);
    NEAR(p.x, -10.0f / 32768.0f, 1e-7f);

    // units
    s.setRaw16(0x20, 16384); s.setRaw16(0x24, 16384);
    o.setLinearUnit(LinearUnit::Inches); o.setAngularUnit(AngularUnit::Radians);
    o.getPosition(p);
    NEAR(p.x, 5.0f * 39.37f, 1e-2f);
    NEAR(p.h, 1.5707963f, 1e-4f);
    o.setLinearUnit(LinearUnit::Meters); o.setAngularUnit(AngularUnit::Degrees);

    // velocity: +-5 m/s, +-2000 deg/s; accel: +-16 g, +-pi*1000 rad/s^2
    for (uint8_t i = 0; i < 3; i++) {
        s.setRaw16(static_cast<uint8_t>(0x26 + 2 * i), 16384);
        s.setRaw16(static_cast<uint8_t>(0x2C + 2 * i), 16384);
    }
    Pose v, a, pos;
    CHECK(o.getPosVelAcc(pos, v, a) == Err::Ok);
    NEAR(v.x, 2.5f, 1e-4f);
    NEAR(v.h, 1000.0f, 1e-2f);
    NEAR(a.x, 0.5f * 16.0f * 9.80665f, 1e-3f);
    NEAR(a.h, 90000.0f, 1.0f);  // 0.5 * pi * 1000 rad/s^2 in deg/s^2
    NEAR(pos.x, 5.0f, 1e-4f);

    // single-call getters agree with the burst read
    Pose v2, a2;
    o.getVelocity(v2); o.getAcceleration(a2);
    NEAR(v2.y, v.y, 1e-6f); NEAR(a2.h, a.h, 1e-3f);
}

static void testSetPosition() {
    SimBus s; Otos o; o.begin(s);
    Pose p = {5.0f, -5.0f, 90.0f};
    CHECK(o.setPosition(p) == Err::Ok);
    CHECK(s.getRaw16(0x20) == 16384);
    CHECK(s.getRaw16(0x22) == -16384);
    CHECK(s.getRaw16(0x24) == 16384);
    Pose r; o.getPosition(r);
    NEAR(r.x, 5.0f, 1e-3f); NEAR(r.y, -5.0f, 1e-3f); NEAR(r.h, 90.0f, 1e-2f);

    Pose neg = {0.0f, 0.0f, -90.0f};
    o.setPosition(neg);
    CHECK(s.regs[0x24] == 0x00 && s.regs[0x25] == 0xC0);  // 0xC000

    Pose half = {0.0f, 0.0f, 180.0f};  // +180 wraps to -180 = -32768
    CHECK(o.setPosition(half) == Err::Ok);
    CHECK(s.getRaw16(0x24) == -32768);

    Pose wrap = {0.0f, 0.0f, 450.0f};  // 450 = 90
    o.setPosition(wrap);
    CHECK(s.getRaw16(0x24) == 16384);

    Pose far = {100.0f, 0.0f, 0.0f};  // beyond +-10 m
    CHECK(o.setPosition(far) == Err::OutOfRange);
    Pose nan = {0.0f, 0.0f, NAN};
    CHECK(o.setPosition(nan) == Err::OutOfRange);
    Pose infinite = {0.0f, 0.0f, INFINITY};
    CHECK(o.setPosition(infinite) == Err::OutOfRange);
    Pose manyRotations = {0.0f, 0.0f, 1e30f};
    CHECK(o.setPosition(manyRotations) == Err::Ok);

    // inches: 196.85 in ~ 5 m
    o.setLinearUnit(LinearUnit::Inches);
    Pose in = {196.85f, 0.0f, 0.0f};
    CHECK(o.setPosition(in) == Err::Ok);
    CHECK(abs(s.getRaw16(0x20) - 16384) <= 2);
}

static void testOffsetAndReset() {
    SimBus s; Otos o; o.begin(s);
    Pose off = {0.05f, -0.10f, 0.0f};
    CHECK(o.setOffset(off) == Err::Ok);
    Pose g; CHECK(o.getOffset(g) == Err::Ok);
    NEAR(g.x, 0.05f, 1e-3f); NEAR(g.y, -0.10f, 1e-3f);
    CHECK(s.regs[0x10] != 0 || s.regs[0x11] != 0);  // really written at 0x10

    const int16_t offRawBefore = s.getRaw16(0x10);
    s.setRaw16(0x20, 1000); s.setRaw16(0x26, 500);
    CHECK(o.resetTracking() == Err::Ok);
    CHECK(s.getRaw16(0x20) == 0 && s.getRaw16(0x26) == 0);
    CHECK(s.getRaw16(0x10) == offRawBefore);  // offset not wiped by reset
}

static void testScalars() {
    SimBus s; Otos o; o.begin(s);
    float v = 0;
    CHECK(o.setLinearScalar(0.971f) == Err::Ok);
    CHECK(s.regs[0x04] == 0xE3);  // -29
    CHECK(o.getLinearScalar(v) == Err::Ok); NEAR(v, 0.971f, 1e-5f);
    CHECK(o.setAngularScalar(1.004f) == Err::Ok);
    CHECK(s.regs[0x05] == 4);
    CHECK(o.getAngularScalar(v) == Err::Ok); NEAR(v, 1.004f, 1e-5f);
    CHECK(o.setLinearScalar(1.0f) == Err::Ok); CHECK(s.regs[0x04] == 0);
    CHECK(o.setLinearScalar(0.872f) == Err::Ok); CHECK(s.regs[0x04] == 0x80);
    CHECK(o.setLinearScalar(1.127f) == Err::Ok); CHECK(s.regs[0x04] == 127);
    CHECK(o.setLinearScalar(0.870f) == Err::OutOfRange);
    CHECK(o.setLinearScalar(1.130f) == Err::OutOfRange);
    CHECK(o.setLinearScalar(0.0f) == Err::OutOfRange);
    CHECK(o.setAngularScalar(NAN) == Err::OutOfRange);
    CHECK(o.setLinearScalar(INFINITY) == Err::OutOfRange);
    CHECK(o.setLinearScalar(1e30f) == Err::OutOfRange);
    CHECK(s.regs[0x04] == 127);  // rejected writes changed nothing
}

static void testStatus() {
    SimBus s; Otos o; o.begin(s); Status st;
    CHECK(o.getStatus(st) == Err::Ok); CHECK(!st.anyProblem());
    s.regs[0x1F] = 0x02;
    o.getStatus(st); CHECK(st.warnOpticalTracking && !st.warnTiltAngle && st.anyProblem());
    s.regs[0x1F] = 0x01 | 0x40 | 0x80;
    o.getStatus(st);
    CHECK(st.warnTiltAngle && st.errorPaa && st.errorLsm && !st.warnOpticalTracking);
}

static void testBusFailures() {
    SimBus s; Otos o; o.begin(s);
    s.failAfterOps = s.ops;  // everything from now on fails
    Pose p = {1, 2, 3}; Pose a, b, c; float f = 0; Status st; uint8_t u;
    CHECK(o.getPosition(p) == Err::Bus);
    NEAR(p.x, 1, 0); NEAR(p.h, 3, 0);  // output untouched on failure
    CHECK(o.getPosVelAcc(a, b, c) == Err::Bus);
    CHECK(o.setPosition(p) == Err::Bus);
    CHECK(o.getLinearScalar(f) == Err::Bus);
    CHECK(o.setAngularScalar(1.0f) == Err::Bus);
    CHECK(o.getStatus(st) == Err::Bus);
    CHECK(o.resetTracking() == Err::Bus);
    CHECK(o.selfTest() == Err::Bus);
    CHECK(o.calibrateImu() == Err::Bus);
    CHECK(o.getVersion(u, u) == Err::Bus);
}

static void testCalibrationHelpers() {
    // SparkFun's worked examples
    NEAR(Otos::angularScalarFromSpins(10, -15.0f), 3600.0f / 3585.0f, 1e-5f);
    NEAR(Otos::scalarFromMeasurement(100.0f, 103.0f), 0.97087f, 1e-4f);
    // clockwise spins: truth negative, sensor reports +15 leftover
    NEAR(Otos::angularScalarFromSpins(-10, 15.0f), 3600.0f / 3585.0f, 1e-5f);
    // overshoot: sensor counts too much
    CHECK(Otos::angularScalarFromSpins(10, 15.0f) < 1.0f);
    // perfect
    NEAR(Otos::angularScalarFromSpins(10, 0.0f), 1.0f, 1e-6f);
    // degenerate input does not divide by zero
    NEAR(Otos::scalarFromMeasurement(100.0f, 0.0f), 1.0f, 0);
    CHECK(isnan(Otos::angularScalarFromSpins(10, INFINITY)));
}

static void testHubLocalization() {
    SimBus bus;
    OtosLocalization localization;
    OtosSample sample{};
    CHECK(localization.read(1, sample) == Err::NotBegun);

    bus.selfTestPasses = false;
    CHECK(localization.begin(bus, OtosCalibration{}) == Err::SelfTestFailed);
    CHECK(localization.read(1, sample) == Err::NotBegun);
    bus.selfTestPasses = true;
    CHECK(localization.begin(bus, OtosCalibration{}) == Err::Ok);

    bus.setRaw16(0x20, 16384);
    bus.setRaw16(0x24, 16384);
    CHECK(localization.read(42, sample) == Err::Ok);
    CHECK(sample.valid() && sample.monotonic_time_us == 42);
    NEAR(sample.position.x, 5.0f, 1e-4f);
    NEAR(sample.position.h, 1.5707963f, 1e-4f);

    bus.regs[0x1F] = 0x02;
    CHECK(localization.read(43, sample) == Err::Ok);
    CHECK(sample.valid() && sample.status.warnOpticalTracking);

    bus.failAfterOps = bus.ops + 1;  // Burst read succeeds, status read fails.
    CHECK(localization.read(44, sample) == Err::Bus);
    CHECK(sample.monotonic_time_us == 43);
}

static void testOdometryFramesAndCovariance() {
    OtosOdometryConfig config;
    config.pose_variance = {{0.01, 0.02, 0.03}};
    config.pose_drift_per_meter = {{0.1, 0.2, 0.3}};
    config.twist_variance = {{0.04, 0.05, 0.06}};
    OtosOdometryConverter converter(config);
    OtosOdometry odometry{};
    OtosSample sample{};
    sample.monotonic_time_us = 42;
    sample.velocity = {2.0f, 0.0f, 0.5f};
    CHECK(converter.update(sample, odometry));
    CHECK(odometry.monotonic_time_us == 42);
    NEAR(odometry.orientation_z, 0.0, 1e-6);
    NEAR(odometry.orientation_w, 1.0, 1e-6);
    NEAR(odometry.body_velocity_x, 2.0, 1e-6);
    NEAR(odometry.pose_covariance[0], 0.01, 1e-6);

    sample.monotonic_time_us = 43;
    sample.position = {3.0f, 4.0f, 1.5707963f};
    sample.velocity = {0.0f, 2.0f, 0.5f};
    sample.acceleration = {1.0f, 2.0f, 0.0f};
    CHECK(converter.update(sample, odometry));
    NEAR(odometry.odom_pose.x, 3.0, 1e-6);
    NEAR(odometry.body_velocity_x, 2.0, 1e-6);
    NEAR(odometry.body_velocity_y, 0.0, 1e-6);
    NEAR(odometry.body_accel_x, 2.0, 1e-6);
    NEAR(odometry.body_accel_y, -1.0, 1e-6);
    NEAR(odometry.yaw_rate, 0.5, 1e-6);
    NEAR(odometry.orientation_z, 0.7071068, 1e-6);
    NEAR(odometry.orientation_w, 0.7071068, 1e-6);
    NEAR(odometry.pose_covariance[0], 0.26, 1e-6);
    NEAR(odometry.pose_covariance[7], 1.02, 1e-6);
    NEAR(odometry.pose_covariance[35], 2.28, 1e-6);
    CHECK(odometry.pose_covariance[14] > 1.0);
    CHECK(odometry.pose_covariance[21] > 1.0);
    CHECK(odometry.pose_covariance[28] > 1.0);
    NEAR(odometry.pose_covariance[1], 0.0, 1e-6);
    NEAR(odometry.twist_covariance[0], 0.04, 1e-6);
    NEAR(odometry.twist_covariance[7], 0.05, 1e-6);
    NEAR(odometry.twist_covariance[35], 0.06, 1e-6);
}

static void testOdometryGapsAndReset() {
    OtosOdometryConverter converter;
    OtosSample sample{};
    OtosOdometry odometry{};
    CHECK(converter.update(sample, odometry));
    sample.position.x = 2.0f;
    sample.monotonic_time_us = 1;
    CHECK(converter.update(sample, odometry));
    const double before_gap = odometry.pose_covariance[0];
    CHECK(before_gap > 1e-3);

    sample.position.x = 4.0f;
    sample.monotonic_time_us = 2;
    sample.status.raw = 0x40;
    CHECK(!converter.update(sample, odometry));
    CHECK(odometry.monotonic_time_us == 1);
    sample.status.raw = 0;
    sample.position.x = 6.0f;
    CHECK(converter.update(sample, odometry));
    CHECK(odometry.pose_covariance[0] == before_gap);

    // A bus failure has no sample to pass to the converter.
    sample.position.x = 7.0f;
    CHECK(converter.update(sample, odometry));
    CHECK(odometry.pose_covariance[0] > before_gap);

    converter.reset();
    sample.position.x = 0.0f;
    CHECK(converter.update(sample, odometry));
    NEAR(odometry.pose_covariance[0], 1e-3, 1e-7);
}

static void testStandstillDeadband() {
    OtosOdometryConverter converter;
    OtosOdometry odometry{};
    OtosSample sample{};
    CHECK(converter.update(sample, odometry));
    const auto initial = odometry.pose_covariance;
    for (int i = 0; i < 1000; ++i) {
        sample.position.x = i % 2 ? 0.0004f : -0.0004f;
        CHECK(converter.update(sample, odometry));
    }
    CHECK(odometry.pose_covariance == initial);

    OtosOdometryConfig config;
    config.standstill_deadband_m = 0.0001f;
    config.pose_drift_per_meter[0] = 1.0f;
    OtosOdometryConverter finer(config);
    CHECK(finer.update(sample, odometry));
    const auto finer_initial = odometry.pose_covariance;
    sample.position.x = -0.0004f;
    CHECK(finer.update(sample, odometry));
    CHECK(odometry.pose_covariance[0] > finer_initial[0]);
}

static void testSlowCreepCounted() {
    OtosOdometryConfig config;
    config.pose_drift_per_meter[0] = 1.0f;
    OtosOdometryConverter converter(config);
    OtosOdometry odometry{};
    OtosSample sample{};
    CHECK(converter.update(sample, odometry));
    const float initial_variance = odometry.pose_covariance[0];

    for (int step = 1; step <= 100; ++step) {
        sample.position.x = step * 0.0005f;
        CHECK(converter.update(sample, odometry));
    }

    const float distance_m = sqrtf(odometry.pose_covariance[0] - initial_variance) /
                             config.pose_drift_per_meter[0];
    NEAR(distance_m, 0.05f, 0.001f);
}

static void testBusErrorDistanceThroughLocalization() {
    SimBus bus;
    OtosLocalization localization;
    OtosOdometryConverter converter;
    OtosOdometry odometry{};
    OtosSample sample{};
    CHECK(localization.begin(bus, OtosCalibration{}) == Err::Ok);
    CHECK(localization.read(1, sample) == Err::Ok);
    CHECK(converter.update(sample, odometry));

    bus.setRaw16(0x20, 8192);
    bus.failAfterOps = bus.ops;
    CHECK(localization.read(2, sample) == Err::Bus);
    bus.failAfterOps = -1;
    bus.setRaw16(0x20, 16384);  // 5 m since the last successful sample.
    CHECK(localization.read(3, sample) == Err::Ok);
    CHECK(converter.update(sample, odometry));
    NEAR(odometry.pose_covariance[0], 0.001625f, 1e-7);

    bus.regs[0x1F] = otos::Status::kLsm;
    CHECK(localization.read(4, sample) == Err::Ok);
    CHECK(!converter.update(sample, odometry));
    bus.regs[0x1F] = 0;
    bus.setRaw16(0x20, 24576);
    CHECK(localization.read(5, sample) == Err::Ok);
    CHECK(converter.update(sample, odometry));
    NEAR(odometry.pose_covariance[0], 0.001625f, 1e-7);
}

static void testIndividualStatusBits() {
    for (unsigned bit = 0; bit < 8; ++bit) {
        SimBus bus;
        OtosLocalization localization;
        CHECK(localization.begin(bus, OtosCalibration{}) == Err::Ok);
        bus.regs[0x1F] = static_cast<uint8_t>(1u << bit);
        OtosSample sample{};
        CHECK(localization.read(1, sample) == Err::Ok);
        const bool warning = bit == 0 || bit == 1;
        const bool error = bit == 6 || bit == 7;
        CHECK(sample.status.warnTiltAngle == (bit == 0));
        CHECK(sample.status.warnOpticalTracking == (bit == 1));
        CHECK(sample.status.errorPaa == (bit == 6));
        CHECK(sample.status.errorLsm == (bit == 7));
        CHECK(sample.status.anyProblem() == (warning || error));
        CHECK(sample.valid() == !error);

        OtosOdometryConfig config;
        config.warning_variance_factor = 6.0f;
        OtosOdometryConverter converter(config);
        OtosOdometry odometry{};
        CHECK(converter.update(sample, odometry) == !error);
        if (!error) {
            NEAR(odometry.pose_covariance[0], warning ? 6e-3f : 1e-3f, 1e-7);
            NEAR(odometry.twist_covariance[35], warning ? 6e-3f : 1e-3f, 1e-7);
        }
    }
}

int main() {
    testConnect();
    testSelfTest();
    testCalibrate();
    testDecode();
    testSetPosition();
    testOffsetAndReset();
    testScalars();
    testStatus();
    testBusFailures();
    testCalibrationHelpers();
    testHubLocalization();
    testOdometryFramesAndCovariance();
    testOdometryGapsAndReset();
    testStandstillDeadband();
    testSlowCreepCounted();
    testBusErrorDistanceThroughLocalization();
    testIndividualStatusBits();
    printf("%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
