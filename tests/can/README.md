# CANHandler simulation

From the repository root in WSL with the Zephyr workspace set up, run

```sh
west twister -T tests/can -p native_sim/native/64 -O build/twister-can
```

Use `-T tests` instead of `-T tests/can` to run all tests

Both suites exercise the production `CANHandler`.

- **can_fake** uses the fake device in `app.overlay` to inspect transmitted
  bytes, force driver errors, check filter cleanup and inject queued feedback.
  A successful fake send must signal completion because `rawSend` uses
  Zephyr's blocking CAN API.
- **can_sim** uses the board's built-in loopback controller to exercise exact
  and range callback routing. It also checks that `Time::now()` follows
  simulated kernel sleep within tick resolution.

These tests cover frame handling. They do not simulate STM32 bus timing,
physical transceivers or DJI motor behavior.
