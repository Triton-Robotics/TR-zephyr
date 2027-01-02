# Shooter simulation

Run from the repository root with the WSL Zephyr environment active.

```sh
west twister -T tests/shooter -p native_sim/native/64 -O build/twister-shooter --inline-logs
```

The suite uses the real shared and Hero shooter implementations with scripted
ESC feedback and unit proportional gains. Each step captures a fresh set of
CAN commands. The tests distinguish braking a moving flywheel from commanding
zero output on a stationary feed motor.

The shared fixture uses Infantry's motor IDs. Hero uses a test-only feeder
ID of 3 because the robot config has a placeholder ID of 0. The Hero tests
exercise the subsystem independently of that unresolved hardware assignment.

The regression checks assume the following behavior for review.

- A stalled flywheel cancels active feed on both implementations.
- Expired flywheel measurements cannot authorize a new burst.
- A heat-blocked request cannot resume a previous target or start a new
  Hero cycle.
- High indexer torque during a burst cancels forward indexing.

The high-torque test exercises the automatic response inside `BURST`.
It does not enter the separate manual `JAM` state. The shared constructor
does not explicitly initialize `jammed` or `backfeedPosition`. The heat
test deliberately establishes a previous target before requesting another
burst, so its result does not depend on an uninitialized target.

The rollover case scripts rotor positions directly. The Hero timing tests
advance the Zephyr simulated clock. Neither fixture models physical motion.
