#include <zephyr/ztest.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

#include "FakeIMU.h"
#include "FakeMA4.h"
#include "FakeMotor.h"
#include "subsystems/ChassisSubsystem.h"

namespace {
using Chassis = ChassisSubsystem;
using Commands = std::array<int16_t, 4>;
constexpr auto bus = CANHandler::CANBUS_1;

struct Input {
    ChassisSpeeds request{}; // Robot-relative m/s, m/s, rad/s
    IMU::EulerAngles angles{}; // Degrees
    double position[4]{}; // Unwrapped wheel radians, LF RF LB RB
    double speed[4]{}; // Wheel rad/s
};

struct Controller {
    FakeIMU imu;
    FakeMA4 encoder;
    FakeMotor esc[4]{{5, bus, M3508}, {1, bus, M3508}, {2, bus, M3508}, {4, bus, M3508}};
    Chassis chassis{{.left_front_can_id = 5, .right_front_can_id = 1,
                     .left_back_can_id = 2, .right_back_can_id = 4,
                     .radius = 0.22617f, .speed_pid_ff_ks = 0,
                     .yaw_initial_offset_ticks = 0, .imu = imu, .encoder = &encoder}};
    Commands commands{};

    Controller()
    {
        chassis.setBrakeMode(Chassis::BRAKE);
        encoder.capture(400000, 11772); // Fixed zero turret offset.
    }

    void update(const Input &input)
    {
        // CAN1 timestamps count microseconds at 1 Mbit/s.
        const auto timestamp = static_cast<uint16_t>(Time::now().time_since_epoch().count());
        constexpr double turnsPerRad = static_cast<double>(M3508_GEAR_RATIO) / (2 * std::numbers::pi);
        for (size_t i = 0; i < commands.size(); ++i) {
            const auto ticks = std::lround(input.position[i] * turnsPerRad * TICKS_REVOLUTION);
            const auto rpm = std::lround(input.speed[i] * turnsPerRad * 60);
            zassert_between_inclusive(rpm, INT16_MIN, INT16_MAX);
            // Ideal ESC current feedback is the preceding signed command.
            esc[i].sendFeedback({static_cast<int>(ticks), static_cast<int16_t>(rpm),
                                 timestamp, commands[i]});
        }
        imu.setAngles(input.angles);
        auto angles = imu.read();
        chassis.periodic(&angles);
        chassis.setChassisSpeeds(input.request, Chassis::ROBOT_ORIENTED);
        FakeCAN::clearTransmissions();
        DJIMotor::sendValues();
        zassert_equal(FakeCAN::transmissions().size(), 2);
        for (size_t i = 0; i < commands.size(); ++i) {
            const auto command = esc[i].lastCommand();
            zassert_true(command.has_value());
            commands[i] = *command;
        }
    }
};

// Only the explicitly launched native simulator waits for host input.
void serve(Controller &controller)
{
    char line[1024];
    while (std::fgets(line, sizeof(line), stdin)) {
        Input in{};
        const int fields = std::sscanf(line, "%f %f %f %f %f %f %lf %lf %lf %lf %lf %lf %lf %lf",
            &in.request.vX, &in.request.vY, &in.request.vOmega,
            &in.angles.yaw, &in.angles.pitch, &in.angles.roll,
            &in.position[0], &in.position[1], &in.position[2], &in.position[3],
            &in.speed[0], &in.speed[1], &in.speed[2], &in.speed[3]);
        zassert_equal(fields, 14, "Invalid MuJoCo input");
        const auto start = Time::now();
        controller.update(in);
        k_sleep(K_MSEC(5));
        const auto elapsed = Time::now() - start;
        const auto &cmd = controller.commands;
        std::printf("TR_CAN %lld %d %d %d %d %d\n", static_cast<long long>(elapsed.count()),
                    cmd[0], cmd[1], cmd[2], cmd[3], controller.chassis.getHeadingDegrees());
        std::fflush(stdout);
    }
}
} // namespace

ZTEST_SUITE(chassis_sim, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(chassis_sim, test_controller_feedback)
{
    Controller controller;
    if (std::getenv("TR_MUJOCO_BRIDGE")) {
        serve(controller);
        return;
    }
    Input in{};
    in.request.vX = 0.2f;
    controller.update(in);
    const auto first = controller.commands;
    zassert_true(first[0] > 0 && first[1] < 0 && first[2] > 0 && first[3] < 0);
    k_sleep(K_MSEC(5));
    in.angles.yaw = -37;
    in.speed[0] = 1.0;
    in.position[0] = 0.003;
    controller.update(in);
    zassert_equal(controller.chassis.getHeadingDegrees(), -37);
    zassert_equal(controller.chassis.getMotor(Chassis::LEFT_FRONT) >> MULTITURNANGLE, 75);
    zassert_true(controller.commands[0] < first[0]);
    for (size_t i = 1; i < first.size(); ++i) {
        zassert_equal(controller.commands[i], first[i]);
    }
}
