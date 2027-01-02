#include <zephyr/ztest.h>
#include "FakeIMU.h"
#include "FakeMA4.h"
#include "FakeMotor.h"
#include "subsystems/ChassisSubsystem.h"

namespace {
using Chassis = ChassisSubsystem;
constexpr auto bus = CANHandler::CANBUS_1;
constexpr float tolerance = 0.0001f;

// Use Infantry's non-sequential CAN IDs. LF is in a different command group.
struct Rig {
    FakeIMU imu;
    FakeMA4 encoder;
    FakeMotor lf{5, bus, M3508}, rf{1, bus, M3508}, lb{2, bus, M3508}, rb{4, bus, M3508};
    Chassis chassis;

    // Isolate PID, limiting and geometry tests from static friction compensation.
    explicit Rig(float feedforward = 0)
        : chassis({.left_front_can_id = 5, .right_front_can_id = 1,
                   .left_back_can_id = 2, .right_back_can_id = 4,
                   .radius = 0.22617f, .speed_pid_ff_ks = feedforward,
                   .yaw_initial_offset_ticks = 0, .imu = imu, .encoder = &encoder}) {}

    void periodic()
    {
        auto angles = imu.read();
        chassis.periodic(&angles);
    }

    void expectCommands(int leftFront, int rightFront, int leftBack, int rightBack)
    {
        FakeCAN::clearTransmissions();
        DJIMotor::sendValues();
        zexpect_equal(FakeCAN::transmissions().size(), 2);
        const auto check = [](const FakeMotor &esc, int expected, const char *name) {
            const auto cmd = esc.lastCommand();
            zexpect_true(cmd && *cmd == expected, "%s expected %d, got %d (present %d)",
                         name, expected, cmd.value_or(0), cmd.has_value());
        };
        check(lf, leftFront, "LF");
        check(rf, rightFront, "RF");
        check(lb, leftBack, "LB");
        check(rb, rightBack, "RB");
    }
};

void expectWheels(WheelSpeeds actual, WheelSpeeds expected)
{
    for (size_t i = 0; i < 4; ++i) {
        zexpect_within(actual[i], expected[i], tolerance, "Wheel %zu: expected %f, got %f",
                       i, static_cast<double>(expected[i]), static_cast<double>(actual[i]));
    }
}

void expectMotion(ChassisSpeeds actual, ChassisSpeeds expected)
{
    const auto check = [](float value, float target, const char *axis) {
        zexpect_within(value, target, tolerance, "%s: expected %f, got %f",
                       axis, static_cast<double>(target), static_cast<double>(value));
    };
    check(actual.vX, expected.vX, "vX");
    check(actual.vY, expected.vY, "vY");
    check(actual.vOmega, expected.vOmega, "vOmega");
}
} // namespace

ZTEST_SUITE(chassis, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(chassis, test_translation_and_diagonal_wheel_signs)
{
    Rig rig;
    auto &c = rig.chassis;
    expectWheels(c.chassisSpeedsToWheelSpeeds({}), {});
    expectWheels(c.chassisSpeedsToWheelSpeeds({1, 0, 0}), {1, -1, 1, -1});
    expectWheels(c.chassisSpeedsToWheelSpeeds({0, 1, 0}), {-1, -1, 1, 1});
    expectWheels(c.chassisSpeedsToWheelSpeeds({1, 1, 0}), {0, -2, 2, 0});
}

ZTEST(chassis, test_pure_rotation)
{
    Rig rig;
    // Each wheel sees both 45-degree projections of the 0.22617 m radius.
    constexpr float speed = -0.639705f;
    const auto wheels = rig.chassis.chassisSpeedsToWheelSpeeds({0, 0, 2});
    expectWheels(wheels, {speed, speed, speed, speed});
    expectMotion(rig.chassis.wheelSpeedsToChassisSpeeds(wheels), {0, 0, 2});
}

ZTEST(chassis, test_mixed_motion_round_trip)
{
    Rig rig;
    const ChassisSpeeds requested{0.75f, -0.25f, 1.5f};
    const auto wheels = rig.chassis.chassisSpeedsToWheelSpeeds(requested);
    expectMotion(rig.chassis.wheelSpeedsToChassisSpeeds(wheels), requested);
}

ZTEST(chassis, test_heading_rotation_preserves_angular_speed)
{
    Rig rig;
    expectMotion(rig.chassis.rotateChassisSpeed({1, 0, 2}, 90), {0, 1, 2});
    expectMotion(rig.chassis.rotateChassisSpeed({1, 0, 2}, -90), {0, -1, 2});
    expectMotion(rig.chassis.rotateChassisSpeed({1, 0, 2}, 360), {1, 0, 2});
}

ZTEST(chassis, test_normalization_preserves_ratios)
{
    Rig rig;
    rig.chassis.setOmniKinematicsLimits(2, 8);
    expectWheels(rig.chassis.normalizeWheelSpeeds({1, -2, 0, 0}), {1, -2, 0, 0});
    expectWheels(rig.chassis.normalizeWheelSpeeds({4, -2, 1, 0}), {2, -1, 0.5f, 0});
}

ZTEST(chassis, test_normalization_limits_negative_peak)
{
    Rig rig;
    rig.chassis.setOmniKinematicsLimits(2, 8);
    expectWheels(rig.chassis.normalizeWheelSpeeds({-4, 2, -1, 0}), {-2, 1, -0.5f, 0});
}

ZTEST(chassis, test_motor_feedback_units_and_heading)
{
    Rig rig;
    // 3591 rotor RPM / (3591/187) = 187 wheel RPM, with a 73 mm wheel radius.
    rig.lf.sendFeedback({0, 3591});
    rig.rb.sendFeedback({0, -3591});
    rig.imu.setAngles({.yaw = -73, .pitch = 8, .roll = 2});
    rig.periodic();
    zexpect_equal(rig.chassis.getHeadingDegrees(), -73);
    zexpect_within(rig.chassis.getMotorSpeed(Chassis::LEFT_FRONT, Chassis::RPM), 3591, 0.01f);
    zexpect_within(rig.chassis.getMotorSpeed(Chassis::LEFT_FRONT, Chassis::RAD_PER_SECOND),
                   19.58259f, tolerance);
    expectWheels(rig.chassis.getWheelSpeeds(), {1.42953f, 0, 0, -1.42953f});
}

ZTEST(chassis, test_periodic_recovers_x_motion_from_feedback)
{
    Rig rig;
    rig.lf.sendFeedback({0, 3591});
    rig.rf.sendFeedback({0, -3591});
    rig.lb.sendFeedback({0, 3591});
    rig.rb.sendFeedback({0, -3591});
    rig.periodic();
    expectMotion(rig.chassis.getChassisSpeeds(), {1.42953f, 0, 0});
}

ZTEST(chassis, test_direct_wheel_power_routes_and_caps_commands)
{
    Rig rig;
    rig.chassis.setWheelPower({1, -1, 0.5f, -0.25f});
    rig.expectCommands(16000, -16000, 8191, -4095);
    rig.chassis.setWheelPower({});
    rig.expectCommands(0, 0, 0, 0);
}

ZTEST(chassis, test_coast_and_brake_with_moving_wheel)
{
    Rig rig;
    rig.lf.sendFeedback({0, 1000});
    rig.chassis.setBrakeMode(Chassis::COAST);
    rig.chassis.setWheelSpeeds({});
    rig.expectCommands(0, 0, 0, 0);
    rig.chassis.setBrakeMode(Chassis::BRAKE);
    rig.chassis.setWheelSpeeds({});
    DJIMotor::sendValues();
    const auto command = rig.lf.lastCommand();
    zexpect_true(command && *command < 0);
    zexpect_true(rig.rf.lastCommand() == 0);
}

ZTEST(chassis, test_acceleration_steps_and_reversals)
{
    zexpect_equal(Chassis::limitAcceleration(500, 50, 1), 150);
    zexpect_equal(Chassis::limitAcceleration(-500, -50, -1), -150);
    zexpect_equal(Chassis::limitAcceleration(-500, 50, -1), 0);
    zexpect_equal(Chassis::limitAcceleration(80, 50, 1), 80);
}

ZTEST(chassis, test_acceleration_limit_reaches_can)
{
    Rig rig;
    rig.chassis.pid_LF.setPID(1, 0, 0);
    rig.chassis.setWheelSpeeds({500, 0, 0, 0});
    rig.expectCommands(100, 0, 0, 0);
    rig.chassis.setWheelSpeeds({500, 0, 0, 0});
    rig.expectCommands(200, 0, 0, 0);
}

ZTEST(chassis, test_yaw_oriented_command_through_encoder_and_can)
{
    Rig rig;
    // A quarter of the way between 2.943% and 97.058% duty gives 90 degrees.
    rig.encoder.capture(400000, 105887);
    // The production moving average retains a 20-sample history across instances.
    for (int i = 0; i < 20; ++i) {
        rig.encoder.encoderMovingAverage();
    }
    rig.chassis.setChassisSpeeds({0.02f, 0, 0}, Chassis::YAW_ORIENTED);
    expectMotion(rig.chassis.desiredChassisSpeeds, {0, 0.02f, 0});
    // 0.02 m/s gives about 50.24 rotor RPM. The default proportional gain is 3.38.
    rig.expectCommands(-169, -169, 169, 169);
}

ZTEST(chassis, test_robot_oriented_ignores_yaw_and_stops)
{
    Rig rig;
    rig.encoder.capture(400000, 105887);
    rig.imu.setAngles({.yaw = 90});
    rig.periodic();
    rig.chassis.setChassisSpeeds({0.02f, 0, 0}, Chassis::ROBOT_ORIENTED);
    rig.expectCommands(169, -169, 169, -169);
    rig.chassis.setChassisSpeeds({}, Chassis::ROBOT_ORIENTED);
    rig.expectCommands(0, 0, 0, 0);
}

ZTEST(chassis, test_torque_feedback_scales_all_commands)
{
    Rig rig;
    const WheelSpeeds targets{100, -100, 100, -100};
    zexpect_equal(rig.chassis.setWheelSpeeds(targets), 1.0f);
    rig.expectCommands(338, -338, 338, -338);
    for (const auto *esc : {&rig.lf, &rig.rf, &rig.lb, &rig.rb}) {
        esc->sendFeedback({.position = 0, .rpm = 0, .torque = -4000});
    }
    // Four saturated estimates at 1.22 A x 24 V plus a 10 W margin, 60 W budget.
    zexpect_within(rig.chassis.setWheelSpeeds(targets), 0.471995f, tolerance);
    rig.expectCommands(159, -159, 159, -159);
}

ZTEST(chassis, test_wheel_pid_uses_elapsed_milliseconds)
{
    Rig rig;
    rig.chassis.pid_LF.setPID(0, 1, 0);
    rig.chassis.setBrakeMode(Chassis::BRAKE);
    // Start after boot so a timestamp measured from zero also fails.
    k_sleep(K_MSEC(100));
    rig.chassis.setWheelSpeeds({});
    const auto start = Time::now();
    k_sleep(K_MSEC(100));
    const auto elapsed = std::chrono::duration_cast<Time::Milliseconds>(Time::now() - start);
    rig.chassis.setWheelSpeeds({100, 0, 0, 0});
    DJIMotor::sendValues();
    // Trapezoidal integration from 0 to 100 RPM with Ki=1 gives 0.05 counts/ms.
    const int expected = static_cast<int>(elapsed.count() / 20);
    const auto command = rig.lf.lastCommand();
    zexpect_true(command && abs(*command - expected) <= 1,
                 "Expected %d counts, got %d", expected, command.value_or(0));
}

ZTEST(chassis, test_feedforward_applies_on_first_command)
{
    Rig rig(0.065f);
    // Isolate feedforward from the feedback controller. The same nonzero
    // target should produce the same compensation on both calls.
    rig.chassis.pid_LF.setPID(0, 0, 0);
    rig.chassis.pid_RF.setPID(0, 0, 0);
    for (int step = 0; step < 2; ++step) {
        rig.chassis.setWheelSpeeds({50, -50, 0, 0});
        rig.expectCommands(1064, -1064, 0, 0);
    }
}
