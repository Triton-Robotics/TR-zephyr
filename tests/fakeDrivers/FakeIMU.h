#pragma once

#include "util/peripherals/imu/IMU.h"

class FakeIMU final : public IMU {
public:
    void setAngles(EulerAngles sample) { angles = sample; }
    EulerAngles read() override { return angles; }
    EulerAngles getImuAngles() override { return angles; }

private:
    EulerAngles angles{};
};
