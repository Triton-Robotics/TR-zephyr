#include "FakeMotor.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

const device *FakeMotor::deviceFor(CANHandler::CANBus bus)
{
    zassert_true(bus == CANHandler::CANBUS_1 || bus == CANHandler::CANBUS_2);
    return bus == CANHandler::CANBUS_1 ? DEVICE_DT_GET(DT_NODELABEL(can1))
                                       : DEVICE_DT_GET(DT_NODELABEL(can2));
}

void FakeMotor::before(void *fixture)
{
    FakeCAN::before(fixture);
    DJIMotor::setCanHandlers();
    for (auto bus : {CANHandler::CANBUS_1, CANHandler::CANBUS_2}) {
        zassert_not_null(DJIMotor::getCanHandler(bus));
    }
}

FakeMotor::FakeMotor(int id, CANHandler::CANBus bus, motorType type)
    : bus(bus), slot(id - 1 + (type == GM6020 ? 4 : 0))
{
    zassert_between_inclusive(id, 1, 8);
}

void FakeMotor::inject(CANHandler::CANBus bus, can_frame frame)
{
    FakeCAN::enqueue(deviceFor(bus), frame);
    DJIMotor::getCanHandler(bus)->readAllCan();
}

can_frame FakeMotor::feedbackFrame(Sample sample) const
{
    can_frame frame{.id = static_cast<uint32_t>(0x201 + slot), .dlc = 8,
                    .timestamp = sample.timestamp};
    sys_put_be16(static_cast<uint16_t>(sample.position) & 0x1fff, frame.data);
    sys_put_be16(static_cast<uint16_t>(sample.rpm), frame.data + 2);
    sys_put_be16(static_cast<uint16_t>(sample.torque), frame.data + 4);
    frame.data[6] = sample.temperature;
    return frame;
}

void FakeMotor::sendFeedback(Sample sample) const
{
    inject(bus, feedbackFrame(sample));
}

std::optional<int16_t> FakeMotor::lastCommand() const
{
    constexpr uint32_t ids[] = {0x200, 0x1ff, 0x2ff};
    const auto &sent = FakeCAN::transmissions();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->dev == deviceFor(bus) && it->frame.id == ids[slot / 4] && it->frame.dlc == 8) {
            return static_cast<int16_t>(sys_get_be16(it->frame.data + 2 * (slot % 4)));
        }
    }
    return std::nullopt;
}
