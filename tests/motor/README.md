# DJI motor simulation

Run from the repository root in WSL with the Zephyr environment active.

```sh
west twister -T tests/motor -p native_sim/native/64 -O build/twister-motor
```

The [shared fake drivers](../fakeDrivers/README.md) supply two independent CAN devices.
The tests use the production
motor registry, PID, CAN handlers and Zephyr message queues. The fake driver
captures complete transmissions and injects feedback through the receive
callbacks installed by the handlers. Zephyr resets the fake functions between
tests, so the suite reinstalls the transmit hook before each test.

Construct motors locally in each test so that destruction frees their slots.
The feedback frames are scripted. Motor dynamics, bus contention and STM32
interrupt timing require separate validation.

## Encoder rollover

The `test_encoder_*` cases replay feedback on ID `0x201`. Write each sample
as `{continuous rotor ticks, signed RPM, optional CAN timestamp}`. The helper sends the
low 13 bits of the position and checks both the raw angle and travel since
the first sample. For example, `3 → -5 → 3` appears on the wire as
`3 → 8187 → 3`. Expected travel is `0 → -8 → 0` ticks.

The first sample sets the origin for `MULTITURNANGLE`. Calling `zeroTicks()`
sets both `ANGLE` and `MULTITURNANGLE` to zero at the current position. Use
`ANGLE_RAW` for the physical encoder position and `VELOCITY_RAW` for rotor RPM.

The fake CAN timestamp counts bit times modulo 65536. One tick lasts 1 µs
on CAN1 and 2 µs on CAN2. Timed traces include irregular sampling, timer
wrap, and 53 turns at 1500 RPM in each direction. The simulated frames can
be processed together even when their reception timestamps differ.

For a usable interval, the motor selects the displacement consistent with
the encoder that is closest to the travel predicted from average rotor RPM.
If the prediction is off by more than half a turn, a whole turn can be lost
or added. Equal timestamps and long gaps use the shortest displacement,
with average RPM breaking a half-turn tie. At 1 Mbit/s the counter repeats
every 65.536 ms. After a gap that long, whole turns cannot be reliably
reconstructed from these samples.

To reproduce one case from the repository root:

```sh
west build -b native_sim/native/64 -d build/motor-native tests/motor
build/motor-native/zephyr/zephyr.exe -test=dji::test_encoder_reversal_across_zero
```
