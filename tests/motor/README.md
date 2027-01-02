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
