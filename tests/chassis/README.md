# Chassis simulation

Run from the repository root in WSL with the Zephyr environment active.

```sh
west twister -T tests/chassis -p native_sim/native/64 -O build/twister-chassis --inline-logs
```

To isolate a case after building, run the native test executable with its Ztest name.

```sh
build/twister-chassis/native_sim_native_64/host_gnu/tests/chassis/tr.subsystems.chassis/zephyr/zephyr.exe -test=chassis::test_acceleration_limit_reaches_can
```

## Fixture

Each test constructs a fresh chassis. Its four production M3508 drivers use
Infantry's CAN1 IDs in LF, RF, LB, RB order (5, 1, 2, 4). This exercises
two command groups. The fixture uses the 0.22617 m chassis radius, a zero yaw
reference and zero feedforward unless a test supplies a gain. The feedforward
test uses Infantry's 0.065 gain.

The [shared drivers](../fakeDrivers/README.md) provide CAN, ESC and IMU data.
`FakeMA4::capture(period, pulse)` injects PWM cycles into the production MA4
decoder. Do not call hardware initialization on that fake. Before asserting
a specific yaw, fill the decoder's shared 20-reading average with that angle.

## What the assertions mean

- Kinematics use m/s and rad/s. A command converted to wheel speeds and back
  should preserve both translation axes and angular velocity.
- Normalization limits the largest absolute wheel speed and scales every
  wheel by the same factor.
- Wheel targets use rotor RPM. The acceleration test assumes the existing
  100 RPM per-call limit applies before the PID calculates transmitted power.
- The PID timing case measures the actual simulated interval and uses
  integral-only control. The feedforward case uses zero PID gains to check
  compensation on the first nonzero request.
- Power scaling checks the current estimator and configured budget. It
  does not establish actual electrical consumption or physical wheel motion.
