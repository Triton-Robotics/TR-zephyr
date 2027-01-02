#include "DJIMotor.h"
#include <zephyr/sys/byteorder.h>

namespace {
constexpr uint16_t commandIds[] = {0x200, 0x1ff, 0x2ff};
constexpr uint32_t firstFeedback = 0x201;
constexpr int groupSize = 4;
constexpr int slots = ARRAY_SIZE(commandIds) * groupSize;
constexpr uint32_t lastFeedback = firstFeedback + slots - 1;

struct MotorBus {
    std::optional<CANHandler> handler;
    uint32_t bitrate = 0;
    DJIMotor *motors[slots]{};
};
constinit MotorBus buses[CAN_HANDLER_NUMBER];

bool validBus(CANHandler::CANBus bus)
{
    return bus == CANHandler::CANBUS_1 || bus == CANHandler::CANBUS_2;
}
} // namespace

bool DJIMotor::registerMotor(short id, CANHandler::CANBus bus)
{
    if (!validBus(bus) || id < 1 || id > 8) {
        printf("[ERROR] Invalid motor ID %d or CAN bus %d\n", id, bus);
        return false;
    }
    // GM6020 IDs 1–4 share slots with standard IDs 5–8.
    const int slot = id - 1 + (type == GM6020 ? groupSize : 0);
    auto &entry = buses[bus].motors[slot];
    if (entry) {
        printf("[ERROR] Duplicate motor slot on CAN%d, ID %d\n", bus + 1, id);
        return false;
    }
    entry = this;
    canBus = bus;
    canID_0 = static_cast<short>(slot);
    motorID_0 = id - 1;
    ++motorCount;
    return true;
}

void DJIMotor::unregisterMotor()
{
    if (validBus(canBus) && buses[canBus].motors[canID_0] == this) {
        buses[canBus].motors[canID_0] = nullptr;
        --motorCount;
    }
}

void DJIMotor::setCanHandlers(const device *first, const device *second)
{
    const device *devices[] = {
        first ? first : DEVICE_DT_GET(DT_NODELABEL(can1)),
        second ? second : DEVICE_DT_GET(DT_NODELABEL(can2)),
    };
    for (auto bus : {CANHandler::CANBUS_1, CANHandler::CANBUS_2}) {
        auto &handler = buses[bus].handler;
        if (handler) {
            continue;
        }
        handler.emplace(devices[bus]);
        const int result = handler->init();
        if (result < 0) {
            printf("[ERROR] CAN%d init failed: %d\n", bus + 1, result);
            handler.reset();
            continue;
        }
        buses[bus].bitrate = static_cast<const can_driver_config *>(devices[bus]->config)->bitrate;
        handler->registerCallback(firstFeedback, lastFeedback,
                                  bus == CANHandler::CANBUS_1 ? getCanOneFeedback : getCanTwoFeedback);
    }
}

CANHandler *DJIMotor::getCanHandler(CANHandler::CANBus bus)
{
    return validBus(bus) && buses[bus].handler ? &*buses[bus].handler : nullptr;
}

void DJIMotor::sendValues(bool debug)
{
    const auto now = Time::now();
    for (auto bus : {CANHandler::CANBUS_1, CANHandler::CANBUS_2}) {
        auto *handler = getCanHandler(bus);
        for (size_t group = 0; group < ARRAY_SIZE(commandIds); ++group) {
            uint8_t bytes[8]{};
            bool populated = false;
            for (size_t i = 0; i < groupSize; ++i) {
                auto *motor = buses[bus].motors[group * groupSize + i];
                if (!motor) {
                    continue;
                }
                motor->setOutput(now);
                sys_put_be16(static_cast<uint16_t>(motor->powerOut), bytes + 2 * i);
                populated = true;
                if (debug) {
                    printf("CAN%d 0x%x slot %zu: %d\n", bus + 1, commandIds[group], i, motor->powerOut);
                }
            }
            if (!populated) {
                continue;
            }
            if (!handler) {
                printf("[ERROR] CAN%d not initialized\n", bus + 1);
            } else if (!handler->rawSend(commandIds[group], bytes) && debug) {
                printf("[ERROR] CAN%d send failed for 0x%x\n", bus + 1, commandIds[group]);
            }
        }
    }
}

void DJIMotor::getCanOneFeedback(const can_frame *frame)
{
    getCanFeedback(CANHandler::CANBUS_1, *frame);
}

void DJIMotor::getCanTwoFeedback(const can_frame *frame)
{
    getCanFeedback(CANHandler::CANBUS_2, *frame);
}

void DJIMotor::getCanFeedback(CANHandler::CANBus bus, const can_frame &frame)
{
    if (frame.id < firstFeedback || frame.id > lastFeedback || frame.dlc < 7) {
        return;
    }
    auto *motor = buses[bus].motors[frame.id - firstFeedback];
    if (!motor) {
        if (initializedWarning) {
            printf("[WARNING] Unregistered motor 0x%x on CAN%d\n", frame.id, bus + 1);
        }
        return;
    }
    const auto angle = sys_get_be16(frame.data);
    if (angle >= TICKS_REVOLUTION) {
        return;
    }
    const auto rpm = static_cast<int16_t>(sys_get_be16(frame.data + 2));
    const auto now = Time::now();
    Time::SecondsF elapsed{};
#ifdef CONFIG_CAN_RX_TIMESTAMP
    // bxCAN timestamps count bit times. Unsigned subtraction handles a counter
    // rollover, but after a whole timer period we cannot infer elapsed turns.
    const auto bitrate = static_cast<float>(buses[bus].bitrate);
    if (motor->timeOfLastFeedback && bitrate > 0 &&
        now - *motor->timeOfLastFeedback < Time::SecondsF{65536.0f / bitrate}) {
        const auto bits = static_cast<uint16_t>(frame.timestamp - motor->lastRxTimestamp);
        elapsed = Time::SecondsF{bits / bitrate};
    }
    motor->lastRxTimestamp = frame.timestamp;
#endif
    // Use the previous raw angle and RPM before replacing the feedback sample.
    motor->updateMultiTurn(angle, rpm, elapsed);
    motor->motorData[ANGLE] = static_cast<int16_t>(angle);
    motor->motorData[VELOCITY] = rpm;
    motor->motorData[TORQUE] = static_cast<int16_t>(sys_get_be16(frame.data + 4));
    motor->motorData[TEMPERATURE] = frame.data[6];
    motor->timeOfLastFeedback = now;
    if (motor->motorData[TEMPERATURE] > 80) {
        printf("[WARNING] CAN%d motor %d (%s) at %d C\n", bus + 1, motor->motorID_0 + 1,
               motor->name.c_str(), motor->motorData[TEMPERATURE]);
    }
}
