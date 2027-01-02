# Turret simulation

Run from the repository root with the WSL Zephyr environment active.

```sh
west twister -T tests/turret -p native_sim/native/64 -O build/twister-turret --inline-logs
```

The fixture runs the production turret and both motor controllers. Two fake
GM6020s share ID 1 on different buses. The IMU supplies angles in degrees.
Each step clears the transmit history, calls `periodic()`, then calls
`DJIMotor::sendValues()`. An absent command fails even when zero is expected.

The default fixture uses unit proportional gains and zero compensation.
This makes the signs and limits easy to check independently of robot tuning.
The tests cover sleep, sensor reporting, yaw wrap, mounting direction,
pitch bounds, output limits and the chassis RPM input.

Two additional expectations for review are that invalid IMU data clears
the previous compensation at rest, and that the pitch velocity integral
advances once per cycle. The latter test measures actual simulated sleep.
The test build suppresses the unused-variable warning only for the production
turret source because it computes an unused pitch output.

These are scripted input and CAN output checks. They do not measure physical
stability, tracking error or mechanical clearance.
