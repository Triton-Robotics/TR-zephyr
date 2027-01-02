#include <zephyr/ztest.h>
#include "FakeMotor.h"
#include "subsystems/HeroShooterSubsystem.h"

namespace {
using Shooter = ShooterSubsystem;
constexpr auto bus1 = CANHandler::CANBUS_1;
constexpr auto bus2 = CANHandler::CANBUS_2;
constexpr PID::config unitGain{1, 0, 0};

void expectCommand(const FakeMotor &motor, int expected, const char *name)
{
    const auto command = motor.lastCommand();
    zexpect_true(command && *command == expected, "%s expected %d, got %d (present %d)",
                 name, expected, command.value_or(0), command.has_value());
}

struct Wheels {
    FakeMotor left{2, bus2, M3508_FLYWHEEL}, right{4, bus2, M3508_FLYWHEEL};

    void ready()
    {
        left.sendFeedback({0, -4500});
        right.sendFeedback({0, 4500});
    }
};

struct Rig : Wheels {
    FakeMotor indexer{6, bus2, M2006};
    Shooter shooter;

    explicit Rig(Shooter::ShooterType type = Shooter::BURST, bool invert = false)
        : shooter({.can_device = FakeMotor::deviceFor(bus2), .canBus = bus2, .type = type,
                   .heat_limit = 200, .flywheelL_id = 2, .flywheelR_id = 4, .indexer_id = 6,
                   .flywheelL_PID = unitGain, .flywheelR_PID = unitGain,
                   .indexer_PID_vel = unitGain, .indexer_PID_pos = unitGain, .invert = invert})
    {
        indexer.sendFeedback({0, 0});
    }

    void step(int heat = 0)
    {
        FakeCAN::clearTransmissions();
        shooter.periodic(heat, 200);
        DJIMotor::sendValues();
    }

    void startBurst()
    {
        ready();
        shooter.setState(SHOOT);
        step();
        zexpect_true(indexer.lastCommand().value_or(0) > 0, "Expected active burst precondition");
    }
};

struct HeroRig : Wheels {
    // Hero's robot config still uses a placeholder feeder ID. Use a valid free test slot.
    FakeMotor feeder{3, bus2, M2006}, indexer{1, bus1, M3508};
    HeroShooterSubsystem shooter{{
        .top_can_device = FakeMotor::deviceFor(bus2), .canBusTopFeed = bus2,
        .indexer_can_device = FakeMotor::deviceFor(bus1), .canBusIndexer = bus1,
        .heat_limit = 200, .flywheelL_id = 2, .flywheelR_id = 4, .indexer_id = 1,
        .feeder_id = 3, .flywheelL_PID = unitGain, .flywheelR_PID = unitGain,
        .feeder_PID = unitGain, .indexer_PID_vel = unitGain, .indexer_PID_pos = unitGain,
    }};

    void step(ShootState state, int heat = 0)
    {
        FakeCAN::clearTransmissions();
        shooter.setState(state);
        shooter.periodic(heat, 200);
        DJIMotor::sendValues();
    }

    void start()
    {
        ready();
        step(FLYWHEEL);
        step(SHOOT);
        zexpect_true(feeder.lastCommand().value_or(0) > 0);
        zexpect_true(indexer.lastCommand().value_or(0) > 0);
    }

    void expectStopped()
    {
        expectCommand(feeder, 0, "Hero feeder");
        expectCommand(indexer, 0, "Hero indexer");
    }
};
} // namespace

ZTEST_SUITE(shooter, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(shooter, test_initial_off_and_flywheel_standby)
{
    Rig rig;
    rig.step();
    expectCommand(rig.left, 0, "Left");
    expectCommand(rig.right, 0, "Right");
    expectCommand(rig.indexer, 0, "Indexer");
    rig.shooter.setState(FLYWHEEL);
    rig.step();
    expectCommand(rig.left, -550, "Left");
    expectCommand(rig.right, 550, "Right");
    expectCommand(rig.indexer, 0, "Indexer");
}

ZTEST(shooter, test_inverted_flywheels)
{
    Rig rig(Shooter::BURST, true);
    rig.shooter.setState(FLYWHEEL);
    rig.step();
    expectCommand(rig.left, 550, "Left");
    expectCommand(rig.right, -550, "Right");
    expectCommand(rig.indexer, 0, "Indexer");
}

ZTEST(shooter, test_burst_waits_for_both_wheels)
{
    Rig rig;
    rig.shooter.setState(SHOOT);
    rig.step();
    expectCommand(rig.indexer, 0, "No wheel feedback");
    rig.left.sendFeedback({0, -4500});
    rig.step();
    expectCommand(rig.indexer, 0, "Right wheel missing");
    rig.left.sendFeedback({0, 0});
    rig.right.sendFeedback({0, 4500});
    rig.step();
    expectCommand(rig.indexer, 0, "Left wheel stopped");
}

ZTEST(shooter, test_off_interrupts_burst)
{
    Rig rig;
    rig.startBurst();
    rig.shooter.setState(OFF);
    rig.step();
    expectCommand(rig.indexer, 0, "Indexer");
    // Zero speed on moving wheels commands braking, not necessarily zero current.
    zexpect_true(rig.left.lastCommand().value_or(0) > 0);
    zexpect_true(rig.right.lastCommand().value_or(0) < 0);
}

ZTEST(shooter, test_auto_heat_boundary_and_recovery)
{
    Rig rig(Shooter::AUTO);
    rig.ready();
    rig.shooter.setState(SHOOT);
    rig.step(169);
    zexpect_true(rig.indexer.lastCommand().value_or(0) < 0);
    rig.step(170);
    expectCommand(rig.indexer, 0, "At heat margin");
    rig.step(200);
    expectCommand(rig.indexer, 0, "At heat limit");
    rig.step(169);
    zexpect_true(rig.indexer.lastCommand().value_or(0) < 0);
}

ZTEST(shooter, test_burst_stops_when_one_wheel_stalls)
{
    Rig rig;
    rig.startBurst();
    rig.right.sendFeedback({0, 0});
    rig.step();
    expectCommand(rig.indexer, 0, "Stalled wheel");
}

ZTEST(shooter, test_stale_feedback_cannot_start_burst)
{
    Rig rig;
    rig.ready();
    k_sleep(K_MSEC(410));
    rig.indexer.sendFeedback({0, 0});
    rig.shooter.setState(SHOOT);
    rig.step();
    expectCommand(rig.indexer, 0, "Stale flywheel feedback");
}

ZTEST(shooter, test_heat_block_does_not_resume_cancelled_burst)
{
    Rig rig;
    // Establish a real target before returning to standby. A blocked request
    // must not reuse that target or depend on uninitialized target storage.
    rig.startBurst();
    rig.shooter.setState(FLYWHEEL);
    rig.step();
    expectCommand(rig.indexer, 0, "Standby");
    rig.shooter.setState(SHOOT);
    rig.step(160);
    expectCommand(rig.indexer, 0, "At burst heat margin");
}

ZTEST(shooter, test_high_torque_cancels_forward_indexing)
{
    Rig rig;
    rig.startBurst();
    rig.indexer.sendFeedback({.position = 0, .rpm = 0, .torque = 10000});
    rig.step();
    const auto cmd = rig.indexer.lastCommand();
    zexpect_true(cmd && *cmd <= 0, "Forward command during jam: %d", cmd.value_or(0));
}

ZTEST(shooter, test_burst_finishes_after_encoder_wraps)
{
    Rig rig;
    rig.startBurst();
    // Twelve encoder revolutions reach the configured three-step burst target.
    for (int tick = 2048; tick <= 12 * 8192; tick += 2048) {
        rig.indexer.sendFeedback({tick, 0});
    }
    rig.step();
    rig.step();
    expectCommand(rig.indexer, 0, "Completed burst");
    rig.indexer.sendFeedback({12 * 8192 - 1000, 0});
    rig.step();
    expectCommand(rig.indexer, 0, "Standby after completion");
}

ZTEST(shooter, test_hero_off_interrupts_both_feed_motors)
{
    HeroRig rig;
    rig.start();
    rig.step(OFF);
    rig.expectStopped();
}

ZTEST(shooter, test_hero_feed_windows_expire)
{
    HeroRig rig;
    rig.start();
    k_sleep(K_MSEC(160));
    rig.step(SHOOT);
    expectCommand(rig.indexer, 0, "Indexer after 150 ms");
    zexpect_true(rig.feeder.lastCommand().value_or(0) > 0);
    k_sleep(K_MSEC(50));
    rig.step(SHOOT);
    rig.expectStopped();
}

ZTEST(shooter, test_hero_wheel_stall_stops_both_feed_motors)
{
    HeroRig rig;
    rig.start();
    rig.right.sendFeedback({0, 0});
    rig.step(SHOOT);
    rig.expectStopped();
}

ZTEST(shooter, test_hero_heat_limit_blocks_new_cycle)
{
    HeroRig rig;
    rig.ready();
    rig.step(FLYWHEEL, 200);
    rig.step(SHOOT, 200);
    rig.expectStopped();
}
