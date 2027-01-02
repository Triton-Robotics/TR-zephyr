# Shared simulated drivers

These helpers run inside a Zephyr Ztest application on `native_sim/native/64`.
The production code receives scripted sensor samples through its normal interfaces.

## Using the drivers in another suite

For a new application under `tests/`, start with the motor suite's `prj.conf`
and `app.overlay`. Include the following after `project()` in CMake.

```cmake
include(../fakeDrivers/drivers.cmake)
add_fake_motors()
```

For CAN-only tests, omit `add_fake_motors()` and use `FakeCAN::before` as the
Ztest before hook. The helper supplies the FFF globals once per application.

```cpp
#include <zephyr/ztest.h>
#include "FakeMotor.h"
#include "FakeIMU.h"

ZTEST_SUITE(wheels, nullptr, nullptr, FakeMotor::before, nullptr, nullptr);

ZTEST(wheels, test_wheel_feedback)
{
    constexpr auto bus = CANHandler::CANBUS_1;
    DJIMotor wheel(1, bus, M3508);
    FakeMotor esc(1, bus, M3508);
    esc.sendFeedback({.position = 8191, .rpm = -100, .timestamp = 1000});
    zexpect_equal(wheel >> VELOCITY_RAW, -100);

    wheel.setPower(-500);
    DJIMotor::sendValues();
    zexpect_true(esc.lastCommand() == -500);
}
```

If a subsystem already owns the production motor, create only the matching
`FakeMotor`. The fake represents the ESC and never registers another motor.

- `sendFeedback()` queues and processes a sample immediately. For a burst,
  call `FakeCAN::enqueue(FakeMotor::deviceFor(bus), esc.feedbackFrame(sample))`
  for each frame, then call `DJIMotor::getCanHandler(bus)->readAllCan()` once.
- `position` is continuous rotor ticks. RPM and torque are signed raw values.
  Timestamps count CAN bit times and wrap at 65536. The shared overlay uses
  1 Mbit/s on CAN1 and 500 kbit/s on CAN2. A frame timestamp does not advance
  Zephyr uptime. Use `k_sleep()` for kernel timeouts.
- `lastCommand()` reads the latest captured group frame on this bus. An empty
  optional means no such frame was sent since the last clear. A zero command
  is a valid value. Each test starts with an empty transmission history.
- `FakeIMU imu;` accepts `imu.setAngles({.yaw = 90, .pitch = 0, .roll = 0});`.
  Pass it as an `IMU &` or pass a local copy of `imu.read()` to a periodic
  function. Angles keep the units supplied by the test.

The fakes model scripted feedback and synchronous transmission completion.
They do not calculate movement from motor commands or emulate the IMU registers.
