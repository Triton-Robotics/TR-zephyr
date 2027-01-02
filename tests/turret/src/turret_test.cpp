#include <limits>
#include <zephyr/ztest.h>
#include "FakeIMU.h"
#include "FakeMotor.h"
#include "subsystems/TurretSubsystem.h"

namespace {
constexpr auto yawBus = CANHandler::CANBUS_1;
constexpr auto pitchBus = CANHandler::CANBUS_2;

TurretSubsystem::config configuration(float friction = 0, float gravity = 0)
{
    // Unit gains and no compensation isolate the sign, wrap and clamp logic.
    return {
        .yaw_can_device = FakeMotor::deviceFor(yawBus),
        .yawCanBus = yawBus, .yaw_id = 1, .yaw_type = GM6020,
        .pitch_can_device = FakeMotor::deviceFor(pitchBus),
        .pitchCanBus = pitchBus, .pitch_id = 1, .pitch_type = GM6020,
        .yaw_vel_PID = {1, 0, 0}, .yaw_pos_PID = {1, 0, 0},
        .pitch_vel_PID = {1, 0, 0}, .pitch_pos_PID = {1, 0, 0},
        .yaw_static_friction = friction, .yaw_kinetic_friction = 0,
        .pitch_gravity_feedforward = gravity, .pitch_static_friction = 0,
        .pitch_kinetic_friction = 0, .forward = 1, .gear_ratio = 1,
        .pitch_lower_bound = -22, .pitch_upper_bound = 25,
    };
}

struct Rig {
    FakeIMU imu;
    FakeMotor yaw{1, yawBus, GM6020}, pitch{1, pitchBus, GM6020};
    TurretSubsystem turret;

    explicit Rig(TurretSubsystem::config cfg = configuration()) : turret(cfg, imu) {}

    void step(float chassisRpm = 0)
    {
        FakeCAN::clearTransmissions();
        turret.periodic(chassisRpm);
        DJIMotor::sendValues();
    }

    void aim(float yawDegrees, float pitchDegrees)
    {
        turret.setState({.yaw_angle_degs = yawDegrees, .pitch_angle_degs = pitchDegrees,
                         .turret_mode = AIM});
        step();
    }

    void expectCommands(int yawCommand, int pitchCommand)
    {
        const auto y = yaw.lastCommand();
        const auto p = pitch.lastCommand();
        zexpect_true(y && *y == yawCommand, "Yaw expected %d, got %d (present %d)",
                     yawCommand, y.value_or(0), y.has_value());
        zexpect_true(p && *p == pitchCommand, "Pitch expected %d, got %d (present %d)",
                     pitchCommand, p.value_or(0), p.has_value());
    }
};
} // namespace

ZTEST_SUITE(turret, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(turret, test_starts_asleep_and_reports_feedback)
{
    auto cfg = configuration();
    cfg.gear_ratio = 0.5f;
    Rig rig(cfg);
    rig.imu.setAngles({.yaw = 73, .pitch = -8, .roll = 4});
    rig.yaw.sendFeedback({1234, 60});
    rig.pitch.sendFeedback({4321, -30});
    rig.step();
    const auto state = rig.turret.getState();
    zexpect_equal(state.turret_mode, SLEEP);
    zexpect_equal(state.yaw_angle_degs, 73);
    zexpect_equal(state.pitch_angle_degs, 8);
    zexpect_within(state.yaw_velo_rad_s, 3.14159f, 0.0001f);
    zexpect_within(state.pitch_velo_rad_s, -3.14159f, 0.0001f);
    zexpect_equal(rig.turret.getTicks(), 1234);
    rig.expectCommands(0, 0);
}

ZTEST(turret, test_sleep_cancels_both_commands)
{
    Rig rig;
    rig.aim(12, -7);
    rig.expectCommands(12, -7);
    rig.turret.setState({.turret_mode = SLEEP});
    rig.step(60);
    rig.expectCommands(0, 0);
}

ZTEST(turret, test_yaw_shortest_path_across_seam)
{
    Rig rig;
    rig.imu.setAngles({.yaw = 179});
    rig.aim(-179, 0);
    rig.expectCommands(2, 0);
    rig.imu.setAngles({.yaw = -179});
    rig.aim(179, 0);
    rig.expectCommands(-2, 0);
}

ZTEST(turret, test_pitch_limits_and_return_to_range)
{
    Rig rig;
    rig.aim(0, 90);
    rig.expectCommands(0, 25);
    rig.aim(0, -90);
    rig.expectCommands(0, -22);
    rig.aim(0, 5);
    rig.expectCommands(0, 5);
}

ZTEST(turret, test_reversed_pitch_mount)
{
    auto cfg = configuration();
    cfg.forward = -1;
    Rig rig(cfg);
    rig.imu.setAngles({.pitch = 5});
    rig.aim(0, 12);
    zexpect_equal(rig.turret.getState().pitch_angle_degs, 5);
    rig.expectCommands(0, -7);
}

ZTEST(turret, test_chassis_rotation_changes_only_yaw)
{
    Rig rig;
    rig.aim(0, 0);
    rig.step(60);
    rig.expectCommands(-6, 0);
    rig.step(-60);
    rig.expectCommands(6, 0);
}

ZTEST(turret, test_axis_output_caps)
{
    auto cfg = configuration();
    cfg.yaw_vel_PID.outCap = 9;
    cfg.pitch_vel_PID.outCap = 4;
    Rig rig(cfg);
    rig.aim(-90, 20);
    rig.expectCommands(-9, 4);
}

ZTEST(turret, test_invalid_imu_clears_compensation_at_rest)
{
    Rig rig(configuration(20, -100));
    rig.aim(5, 0);
    rig.expectCommands(25, -100);
    rig.imu.setAngles({.yaw = std::numeric_limits<float>::quiet_NaN()});
    rig.step();
    rig.expectCommands(0, 0);
    rig.imu.setAngles({.pitch = std::numeric_limits<float>::quiet_NaN()});
    rig.step();
    rig.expectCommands(0, 0);
    rig.imu.setAngles({});
    rig.step();
    rig.expectCommands(25, -100);
}

ZTEST(turret, test_pitch_velocity_integrates_once_per_cycle)
{
    auto cfg = configuration();
    cfg.pitch_vel_PID = {0, 10, 0};
    Rig rig(cfg);
    rig.aim(0, 0);
    const auto start = Time::now();
    k_sleep(K_MSEC(100));
    rig.aim(0, 20);
    // Average error 10 over this interval, Ki=10. Allow integer truncation.
    const auto expected = Time::SecondsF(Time::now() - start).count() * 100.0f;
    const auto command = rig.pitch.lastCommand();
    zexpect_true(command && fabsf(*command - expected) <= 1.0f,
                 "One integration expected about %d, got %d", static_cast<int>(expected),
                 command.value_or(0));
}
