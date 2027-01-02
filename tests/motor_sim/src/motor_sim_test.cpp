#include <zephyr/ztest.h>
#include "FakeMotor.h"
#include "FirstOrderMotor.h"
#include "MotorTelemetry.h"
#include "StepMetrics.h"
#include <cstdio>
#include <span>

namespace {
// Illustrative loaded motor, pending measurements on the chassis.
constexpr sim::FirstOrderMotor::Parameters model{.rpmPerCommand = 0.5,
                                                 .timeConstantSeconds = 0.1};
constexpr auto bus = CANHandler::CANBUS_1;

struct Wheel {
    DJIMotor motor;
    FakeMotor esc;
    sim::FirstOrderMotor rotor{model};
    sim::MotorTelemetry telemetry;
    int16_t command = 0;

    Wheel(int id, const char *filename)
        : motor(id, bus, M3508), esc(id, bus, M3508), telemetry(filename)
    {
        motor.setSpeedPID(300, 3000, 0);
        motor.setSpeedIntegralCap(INT15_T_MAX);
        motor.setSpeedOutputCap(INT15_T_MAX);
        motor.setSpeed(0);
    }

    void feedback(Time::Point now)
    {
        // CAN1 runs at 1 Mbit/s, so each bit time is one microsecond.
        const auto timestamp = static_cast<uint16_t>(now.time_since_epoch().count());
        esc.sendFeedback({ticks(), static_cast<int16_t>(std::lround(rotor.rpm())), timestamp});
    }

    int ticks() const { return static_cast<int>(std::lround(rotor.turns() * TICKS_REVOLUTION)); }
};

// The test owns the wheels. Capture every command before advancing any plant.
class MotorLoop {
public:
    explicit MotorLoop(std::span<Wheel> wheels) : wheels(wheels)
    {
        for (auto &wheel : wheels) {
            wheel.feedback(origin);
        }
        DJIMotor::sendValues(); // Prime all PID clocks at zero error.
    }

    double step()
    {
        FakeCAN::clearTransmissions();
        const auto start = Time::now();
        DJIMotor::sendValues();
        for (auto &wheel : wheels) {
            const auto command = wheel.esc.lastCommand();
            zassert_true(command.has_value(), "Missing M3508 command this cycle");
            wheel.command = *command;
        }

        k_sleep(K_MSEC(5));
        const auto end = Time::now();
        using Seconds = std::chrono::duration<double>;
        const double elapsed = Seconds(end - start).count();
        for (auto &wheel : wheels) {
            wheel.rotor.advance(wheel.command, elapsed);
            wheel.feedback(end);
            if (wheel.telemetry.recording()) {
                auto &motor = wheel.motor;
                wheel.telemetry.record({
                    .startSeconds = Seconds(start - origin).count(),
                    .endSeconds = Seconds(end - origin).count(),
                    .enabled = motor.getMode() == DJIMotor::SPD,
                    .targetRadS = motor.getData(VALUE),
                    .actualRadS = motor.getData(VELOCITY),
                    .rotorRpm = motor >> VELOCITY_RAW,
                    .command = wheel.command,
                    .encoderTicks = motor >> MULTITURNANGLE,
                });
            }
        }
        return elapsed;
    }

    void finish()
    {
        for (auto &wheel : wheels) {
            zassert_true(wheel.telemetry.finish(), "CSV export failed, check MOTOR_SIM_CSV_DIR");
        }
    }

private:
    std::span<Wheel> wheels;
    const Time::Point origin = Time::now();
};
} // namespace

ZTEST_SUITE(m3508_sim, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(m3508_sim, test_first_order_response_and_coast)
{
    sim::FirstOrderMotor rotor(model);
    rotor.advance(1200, 0.1);
    // At one time constant, speed is 600*(1-1/e) RPM and travel is 1/e turns.
    zassert_within(rotor.rpm(), 379.272335, 1e-6);
    zassert_within(rotor.turns(), 0.36787944, 1e-7);
    rotor.advance(0, 0.1);
    zassert_within(rotor.rpm(), 139.526495, 1e-6);
    zassert_within(rotor.turns(), 0.76745584, 1e-7);
}

ZTEST(m3508_sim, test_speed_tracking_and_reversal)
{
    Wheel wheel(1, "tracking.csv");
    MotorLoop loop({&wheel, 1});
    int16_t previous = 0;
    for (float target : {15.0f, -15.0f, 0.0f}) {
        sim::StepMetrics metrics(wheel.motor.getData(VELOCITY), target, 0.05, INT15_T_MAX);
        wheel.motor.setSpeed(target);
        for (int i = 0; i < 300; ++i) {
            const double elapsed = loop.step();
            const auto command = wheel.command;
            metrics.add(elapsed, wheel.motor.getData(VELOCITY), command);
            if (i == 0) {
                // Integral action can keep the command negative when braking from reverse.
                zexpect_true(target < 0 ? command < previous : command > previous);
            }
            previous = command;
            if (i >= 280) {
                zexpect_within(wheel.motor.getData(VELOCITY), target, 0.05f);
            }
        }
        zassert_true(metrics.riseSeconds.has_value(), "Did not reach 90%%");
        zassert_true(metrics.settlingSeconds.has_value(), "Ended outside settling band");
        std::printf("M3508 target=%g rad/s rise=%.3f s settle=%.3f s overshoot=%.3f%% "
                    "bias=%.6f rad/s peak=%d saturated=%.3f s IAE=%.4f rad\n",
                    static_cast<double>(target), *metrics.riseSeconds, *metrics.settlingSeconds,
                    metrics.overshootPercent, *metrics.steadyErrorRadS(), metrics.peakCommand,
                    metrics.saturatedSeconds, metrics.integratedAbsErrorRad);

        // Regression bounds for this illustrative PI loop and plant only.
        zexpect_true(*metrics.riseSeconds < 0.4);
        zexpect_true(*metrics.settlingSeconds < 1.0);
        zexpect_true(metrics.overshootPercent < 1.0);
        zexpect_true(std::abs(*metrics.steadyErrorRadS()) < 0.02);
        zexpect_true(metrics.integratedAbsErrorRad < (target < 0 ? 4.5 : 2.3));
        zexpect_equal(metrics.saturatedSeconds, 0.0);
        zexpect_equal(wheel.motor >> MULTITURNANGLE, wheel.ticks());
        zexpect_true(wheel.motor.isConnected());
    }
    loop.finish();
}

ZTEST(m3508_sim, test_saturation_and_disable)
{
    Wheel wheel(1, "saturation.csv");
    MotorLoop loop({&wheel, 1});
    wheel.motor.setSpeed(100);
    sim::StepMetrics pulse(0, 100, 0.05, INT15_T_MAX);
    const double elapsed = loop.step();
    const auto saturated = wheel.command;
    pulse.add(elapsed, wheel.motor.getData(VELOCITY), saturated);
    std::printf("M3508 pulse peak=%d saturated=%.3f s IAE=%.4f rad\n",
                pulse.peakCommand, pulse.saturatedSeconds, pulse.integratedAbsErrorRad);
    zexpect_true(pulse.saturatedSeconds > 0);
    zexpect_equal(saturated, INT15_T_MAX);
    const auto speed = wheel.rotor.rpm();
    zexpect_true(speed > 0);
    wheel.motor.setMotorOutput(0, DJIMotor::OFF);
    for (int i = 0; i < 100; ++i) {
        loop.step();
        zexpect_equal(wheel.command, 0);
    }
    zexpect_true(wheel.rotor.rpm() > 0 && wheel.rotor.rpm() < speed * 0.01);
    loop.finish();
}

ZTEST(m3508_sim, test_step_metrics)
{
    // Negative step to zero, irregular intervals and a temporary exit from the band.
    sim::StepMetrics metrics(10, 0, 0.5, 100);
    metrics.add(0.1, 9, -100);
    zexpect_false(metrics.riseSeconds.has_value());
    zexpect_false(metrics.steadyErrorRadS().has_value());
    metrics.add(0.2, 0, -80);
    metrics.add(0.1, -1, 100);
    zexpect_false(metrics.settlingSeconds.has_value());
    metrics.add(0.1, -0.5, 20);
    metrics.add(0.3, 0, 0);
    zexpect_within(metrics.riseSeconds.value_or(-1), 0.2, 1e-9);
    zexpect_within(metrics.settlingSeconds.value_or(-1), 0.5, 1e-9);
    zexpect_within(metrics.steadyErrorRadS().value_or(-1), 0.125, 1e-9);
    zexpect_within(metrics.overshootPercent, 10.0, 1e-9);
    zexpect_within(metrics.integratedAbsErrorRad, 1.05, 1e-9);
    zexpect_equal(metrics.peakCommand, 100);
    zexpect_within(metrics.saturatedSeconds, 0.2, 1e-9);
}

ZTEST(m3508_sim, test_four_wheel_tracking)
{
    // Infantry LF, RF, LB, RB on CAN1. LF alone uses the second command group.
    Wheel wheels[] = {{5, "lf.csv"}, {1, "rf.csv"}, {2, "lb.csv"}, {4, "rb.csv"}};
    MotorLoop loop(wheels);
    // Output rad/s. Start asymmetric to expose swapped channels.
    constexpr float targets[][4] = {
        {6, -12, 15, -9},
        {12, -12, 12, -12},   // Forward
        {-12, -12, 12, 12},   // Strafe
        {-10, -10, -10, -10}, // Spin
        {0, 0, 0, 0},         // Active stop
    };
    for (const auto &segment : targets) {
        for (size_t i = 0; i < ARRAY_SIZE(wheels); ++i) {
            wheels[i].motor.setSpeed(segment[i]);
        }
        for (int sample = 0; sample < 300; ++sample) {
            loop.step();
            zassert_equal(FakeCAN::transmissions().size(), 2);
            for (size_t i = 0; i < ARRAY_SIZE(wheels); ++i) {
                auto &wheel = wheels[i];
                zassert_equal(wheel.motor >> MULTITURNANGLE, wheel.ticks(), "wheel %zu", i);
                zassert_equal(wheel.motor >> VELOCITY_RAW, std::lround(wheel.rotor.rpm()));
                if (sample >= 280) {
                    zexpect_within(wheel.motor.getData(VELOCITY), segment[i], 0.05f,
                                   "wheel %zu", i);
                }
            }
        }
    }

    // Saturate RF while its two frame neighbors and LF continue tracking.
    wheels[1].motor.setSpeed(-100);
    wheels[0].motor.setSpeed(8);
    wheels[2].motor.setSpeed(-6);
    wheels[3].motor.setSpeed(12);
    loop.step();
    zassert_equal(wheels[1].command, -INT15_T_MAX);
    wheels[1].motor.setMotorOutput(0, DJIMotor::OFF);
    for (int sample = 0; sample < 300; ++sample) {
        loop.step();
        zassert_equal(wheels[1].command, 0);
    }
    zexpect_within(wheels[0].motor.getData(VELOCITY), 8.0f, 0.05f);
    zexpect_within(wheels[1].motor.getData(VELOCITY), 0.0f, 0.05f);
    zexpect_within(wheels[2].motor.getData(VELOCITY), -6.0f, 0.05f);
    zexpect_within(wheels[3].motor.getData(VELOCITY), 12.0f, 0.05f);
    loop.finish();
}
