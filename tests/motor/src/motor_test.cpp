#include <initializer_list>
#include <zephyr/drivers/can/can_fake.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>
#include "util/motor/DJIMotor.h"

DEFINE_FFF_GLOBALS;

namespace {
constexpr auto bus1 = CANHandler::CANBUS_1;
constexpr auto bus2 = CANHandler::CANBUS_2;
const device *const devices[] = {DEVICE_DT_GET(DT_NODELABEL(can1)), DEVICE_DT_GET(DT_NODELABEL(can2))};

struct Receiver {
    can_rx_callback_t callback;
    void *context;
};
Receiver receivers[2];

struct Transmission {
    const device *dev;
    can_frame frame;
};
std::vector<Transmission> sent;

int installFilter(const device *dev, can_rx_callback_t callback, void *context, const can_filter *)
{
    receivers[dev == devices[bus1] ? bus1 : bus2] = {callback, context};
    return 0;
}

int capture(const device *dev, const can_frame *frame, k_timeout_t, can_tx_callback_t done, void *ctx)
{
    sent.push_back({dev, *frame});
    done(dev, 0, ctx);
    return 0;
}

void *setup()
{
    fake_can_add_rx_filter_fake.custom_fake = installFilter;
    DJIMotor::setCanHandlers();
    for (auto bus : {bus1, bus2}) {
        auto *handler = DJIMotor::getCanHandler(bus);
        zassert_not_null(handler);
        zassert_not_null(receivers[bus].callback);
    }
    return nullptr;
}

void before(void *)
{
    // Zephyr resets the fake driver before each test, after suite setup.
    fake_can_send_fake.custom_fake = capture;
    sent.clear();
}

void inject(CANHandler::CANBus bus, can_frame frame)
{
    const auto &rx = receivers[bus];
    rx.callback(devices[bus], &frame, rx.context);
    DJIMotor::getCanHandler(bus)->readAllCan();
}

struct EncoderSample {
    int position; // Continuous rotor ticks, before wrapping for the wire.
    int16_t rpm;
};

void checkEncoder(std::initializer_list<EncoderSample> samples)
{
    // Use the indexer's motor type. Measure travel from the first sample so
    // the test doesn't prescribe an absolute position at power-up.
    DJIMotor indexer(1, bus1, M2006);
    const int start = samples.begin()->position;
    int origin = 0;
    int previous = 0;
    int step = 0;
    for (const auto &sample : samples) {
        const int angle = static_cast<uint16_t>(sample.position) & 0x1fff;
        can_frame frame{.id = 0x201, .dlc = 8};
        sys_put_be16(static_cast<uint16_t>(angle), frame.data);
        sys_put_be16(static_cast<uint16_t>(sample.rpm), frame.data + 2);
        inject(bus1, frame);

        const int current = indexer >> MULTITURNANGLE;
        if (step == 0) {
            origin = current;
        }
        // Nonfatal expectations keep the trace running and allow normal destruction.
        zexpect_equal(indexer >> ANGLE, angle, "Raw angle mismatch at sample %d", step);
        zexpect_equal(current - origin, sample.position - start,
                      "Step %d, %d -> %d at %d RPM: expected travel %d ticks, got %d",
                      step, previous, angle, sample.rpm, sample.position - start, current - origin);
        previous = angle;
        ++step;
    }
}

void expectFrame(CANHandler::CANBus bus, uint32_t id, const uint8_t (&bytes)[8])
{
    for (const auto &tx : sent) {
        if (tx.dev == devices[bus] && tx.frame.id == id) {
            zassert_equal(tx.frame.dlc, 8);
            zassert_mem_equal(tx.frame.data, bytes, 8);
            return;
        }
    }
    zassert_unreachable("Missing command frame %x on bus %d", id, bus);
}
} // namespace

ZTEST_SUITE(dji, nullptr, setup, before, nullptr, nullptr);

ZTEST(dji, test_encoder_stationary_and_no_wrap)
{
    checkEncoder({{4200, 0}, {4200, 0}, {4210, 7}, {4200, -7}, {4200, 0}});
}

ZTEST(dji, test_encoder_forward_single_tick)
{
    checkEncoder({{8190, 1}, {8191, 1}, {8192, 1}, {8193, 1}});
}

ZTEST(dji, test_encoder_reverse_single_tick)
{
    checkEncoder({{1, -1}, {0, -1}, {-1, -1}, {-2, -1}});
}

ZTEST(dji, test_encoder_reversal_across_zero)
{
    // No sample lands on 0 or 8191. Check both legs, not just the return position.
    checkEncoder({{3, 0}, {-5, -6}, {-5, 0}, {3, 6}});
}

ZTEST(dji, test_encoder_large_step_without_wrap)
{
    // A gap in feedback can span both low-speed thresholds within one turn.
    checkEncoder({{2700, 0}, {5500, 205}, {2700, -205}});
}

ZTEST(dji, test_encoder_two_forward_turns)
{
    checkEncoder({{0, 0}, {2048, 1500}, {4096, 1500}, {6144, 1500}, {8192, 1500},
                  {10240, 1500}, {12288, 1500}, {14336, 1500}, {16384, 1500}});
}

ZTEST(dji, test_encoder_two_reverse_turns)
{
    checkEncoder({{0, 0}, {-2048, -1500}, {-4096, -1500}, {-6144, -1500}, {-8192, -1500},
                  {-10240, -1500}, {-12288, -1500}, {-14336, -1500}, {-16384, -1500}});
}

ZTEST(dji, test_disconnected_until_first_feedback)
{
    DJIMotor wheel(1, bus1, M3508);
    zassert_false(wheel.isConnected());
    inject(bus1, {.id = 0x201, .dlc = 8});
    zassert_true(wheel.isConnected());
}

ZTEST(dji, test_rejected_motors_leave_original_registered)
{
    DJIMotor wheel(5, bus1, M3508);
    {
        DJIMotor duplicate(1, bus1, GM6020);
        DJIMotor low(0, bus1), high(9, bus2), invalid(1, CANHandler::NOBUS);
        DJIMotor placeholder;
        zassert_equal(duplicate.getMode(), DJIMotor::ERR);
        zassert_equal(low.getMode(), DJIMotor::ERR);
        zassert_equal(high.getMode(), DJIMotor::ERR);
        zassert_equal(invalid.getMode(), DJIMotor::ERR);
        zassert_equal(DJIMotor::motorCount, 1);
    }
    wheel.setPower(123);
    DJIMotor::sendValues();
    zassert_equal(sent.size(), 1);
    expectFrame(bus1, 0x1ff, {0, 123, 0, 0, 0, 0, 0, 0});
}

ZTEST(dji, test_grouped_commands_and_bus_isolation)
{
    DJIMotor a(1, bus1, M3508), b(2, bus1, M2006), c(4, bus1, M3508);
    DJIMotor yaw(1, bus1, GM6020), pitch(6, bus1, GM6020), other(1, bus2, M3508);
    a.setPower(1000);
    b.setPower(-500);
    c.setPower(2000);
    yaw.setPower(256);
    pitch.setPower(-1);
    other.setPower(42);
    DJIMotor::sendValues();
    zassert_equal(sent.size(), 4);
    expectFrame(bus1, 0x200, {3, 0xe8, 0xfe, 0x0c, 0, 0, 7, 0xd0});
    expectFrame(bus1, 0x1ff, {1, 0, 0, 0, 0, 0, 0, 0});
    expectFrame(bus1, 0x2ff, {0, 0, 0xff, 0xff, 0, 0, 0, 0});
    expectFrame(bus2, 0x200, {0, 42, 0, 0, 0, 0, 0, 0});
}

ZTEST(dji, test_limits_disable_and_unregister)
{
    {
        DJIMotor motor(1, bus1, M3508);
        motor.setPower(20000);
        DJIMotor::sendValues();
        expectFrame(bus1, 0x200, {0x3f, 0xff, 0, 0, 0, 0, 0, 0});
        sent.clear();
        motor.setMotorOutput(123, DJIMotor::OFF);
        DJIMotor::sendValues();
        expectFrame(bus1, 0x200, {});
    }
    sent.clear();
    DJIMotor::sendValues();
    zassert_true(sent.empty());
}

ZTEST(dji, test_signed_feedback_and_gear_ratio)
{
    DJIMotor wheel(1, bus1, M3508), other(1, bus2, M3508), yaw(1, bus2, GM6020);
    can_frame frame{.id = 0x201, .dlc = 8, .data = {0x10, 0, 0xff, 0x9c, 0xfe, 0x0c, 50, 0}};
    inject(bus1, frame);
    zassert_equal(wheel.getData(ANGLE), 4096);
    zassert_equal(wheel.getData(TORQUE), -500);
    zassert_equal(wheel.getData(TEMPERATURE), 50);
    zassert_within(wheel.getData(VELOCITY), -0.54533f, 0.0001f);
    zassert_equal(other.getData(ANGLE), 0);
    frame.id = 0x205;
    inject(bus2, frame);
    zassert_within(yaw.getData(VELOCITY), -10.47198f, 0.0001f);
}

ZTEST(dji, test_timeout_invalid_frames_and_reconnection)
{
    DJIMotor motor(1, bus1, M3508);
    can_frame frame{.id = 0x201, .dlc = 7, .data = {0, 42}};
    inject(bus1, frame);
    zassert_true(motor.isConnected());
    k_sleep(K_MSEC(410));
    zassert_false(motor.isConnected());
    frame.data[1] = 99;
    frame.dlc = 6;
    inject(bus1, frame);
    frame.dlc = 8;
    for (uint32_t id : {0x200, 0x202, 0x20d}) {
        frame.id = id;
        inject(bus1, frame);
    }
    zassert_equal(motor.getData(ANGLE), 42);
    zassert_false(motor.isConnected());
    frame.id = 0x201;
    inject(bus1, frame);
    zassert_true(motor.isConnected());
    zassert_equal(motor.getData(ANGLE), 99);
}

ZTEST(dji, test_speed_and_absolute_position_control)
{
    DJIMotor yaw(1, bus1, GM6020);
    yaw.setSpeedPID(2, 0, 0);
    yaw.setSpeed(10);
    DJIMotor::sendValues();
    zassert_equal(yaw.getData(POWEROUT), 20);
    inject(bus1, {.id = 0x205, .dlc = 8, .data = {0x1f, 0xff}});
    yaw.setPositionPID(3, 0, 0);
    yaw.setPosition(1);
    DJIMotor::sendValues();
    zassert_equal(yaw.getData(POWEROUT), 12);
}

ZTEST(dji, test_pid_uses_elapsed_milliseconds)
{
    DJIMotor motor(1, bus1, M3508);
    motor.setSpeedPID(0, 1, 0);
    motor.setSpeed(0);
    DJIMotor::sendValues();
    motor.setSpeed(2000);
    const auto start = Time::now();
    k_sleep(K_MSEC(100));
    const auto elapsed = std::chrono::duration_cast<Time::Milliseconds>(Time::now() - start);
    DJIMotor::sendValues();
    // Trapezoidal integration from 0 to 2000 yields one unit per millisecond.
    zassert_within(motor.getData(POWEROUT), elapsed.count(), 1);
}
