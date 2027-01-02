#pragma once

#include <optional>
#include "FakeCAN.h"
#include "util/motor/DJIMotor.h"

// Scripted DJI ESC on the other end of the production CANHandler.
class FakeMotor {
public:
    struct Sample {
        int position; // Continuous rotor ticks, wrapped to 13 bits on the wire.
        int16_t rpm;
        uint16_t timestamp = 0; // CAN bit times, modulo 65536.
        int16_t torque = 0;
        uint8_t temperature = 0;
    };

    FakeMotor(int id, CANHandler::CANBus bus, motorType type);
    static void before(void *);
    static const device *deviceFor(CANHandler::CANBus bus);
    static void inject(CANHandler::CANBus bus, can_frame frame);

    can_frame feedbackFrame(Sample sample) const;
    void sendFeedback(Sample sample) const;
    std::optional<int16_t> lastCommand() const;

private:
    CANHandler::CANBus bus;
    int slot;
};
