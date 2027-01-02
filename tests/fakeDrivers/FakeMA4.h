#pragma once

#include "util/peripherals/encoder/MA4.h"

// Supply captures directly to the production decoder without starting PWM hardware.
class FakeMA4 final : public MA4 {
public:
    FakeMA4() : MA4(nullptr) {}

    void capture(uint32_t period, uint32_t pulse, int status = 0)
    {
        on_capture(period, pulse, status);
    }
};
