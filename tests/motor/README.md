# DJI motor simulation

Run from the repository root in WSL with the Zephyr environment active.

```sh
west twister -T tests/motor -p native_sim/native/64 -O build/twister-motor
```

The overlay supplies two independent CAN devices. The tests use the production
motor registry, PID, CAN handlers and Zephyr message queues. The fake driver
captures complete transmissions and injects feedback through the receive
callbacks installed by the handlers. Zephyr resets the fake functions between
tests, so the suite reinstalls the transmit hook before each test.

Construct motors locally in each test so that destruction frees their slots.
The feedback frames are scripted. Motor dynamics, bus contention and STM32
interrupt timing require separate validation.

## Encoder rollover

The `test_encoder_*` cases replay M2006 feedback on CAN1, ID `0x201`. Write
each sample as `{continuous rotor ticks, signed RPM}`. The helper sends the
low 13 bits of the position and checks both the raw angle and travel since
the first sample. For example, `3 → -5 → 3` appears on the wire as
`3 → 8187 → 3`. Expected travel is `0 → -8 → 0` ticks.

These traces check every sample, including the outbound leg of a reversal.
The 2700 → 5500 → 2700 case crosses the implementation's thresholds without
crossing zero. The two-turn cases check for drift over successive wraps.
All steps are shorter than half a revolution. Frames are delivered back to
back, so these cases do not establish how to recover motion after longer
feedback gaps or how to resolve an exactly half-turn step.

To reproduce one case from the repository root:

```sh
west build -b native_sim/native/64 -d build/motor-native tests/motor
build/motor-native/zephyr/zephyr.exe -test=dji::test_encoder_reversal_across_zero
```
