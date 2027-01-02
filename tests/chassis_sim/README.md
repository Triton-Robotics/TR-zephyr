# Closed-loop MuJoCo chassis simulation

Run from the TR-zephyr root on Ubuntu or WSL. Use the existing Zephyr
environment and install `mujoco` into it once. Rebuild with Twister after
editing C++ code. Editing [moves.csv](../motor_sim/mujoco_demo/moves.csv)
only requires restarting the viewer.

```sh
source .venv/bin/activate
python -m pip install mujoco
west twister -T tests/chassis_sim -p native_sim/native/64 -O build/twister-chassis-sim
python -B tests/motor_sim/mujoco_demo/run.py --firmware
```

The viewer requires a graphical desktop and OpenGL. For headless checks
and an example with a custom [movement pattern](../motor_sim/README.md#program-a-movement-pattern),
run

```sh
python -B tests/motor_sim/mujoco_demo/check_demo.py --firmware
python -B tests/motor_sim/mujoco_demo/run.py --firmware --headless \
    --moves tests/motor_sim/mujoco_demo/square.csv
```

For video output on Linux with EGL, install `imageio-ffmpeg` once and run

```sh
mkdir -p build/mujoco
MUJOCO_GL=egl python -B tests/motor_sim/mujoco_demo/run.py --firmware \
    --video build/mujoco/chassis.mp4
```

The runner finds the executable in the Twister directory above. To use
another build, pass `--firmware path/to/zephyr.exe`. Without `--firmware`
the viewer uses the original Python speed controller. The separate
`--traces` option replays previously recorded commands open loop.

## Control cycle

Twister runs a deterministic feedback test without Python or MuJoCo.
Only the [Python bridge](../motor_sim/mujoco_demo/firmware.py) sets
`TR_MUJOCO_BRIDGE` for its child process to exchange lines over local pipes.

1. At each cycle boundary Python sends robot-relative forward and left
   speed (m/s), yaw rate (rad/s), orientation (yaw, pitch, roll in degrees),
   four unwrapped axle angles (rad) and four axle speeds (rad/s).
   Wheel order is LF, RF, LB, RB with CAN1 IDs 5, 1, 2, 4.
2. [The native controller](src/controller.cpp) converts wheel feedback
   to M3508 rotor ticks and signed RPM. FakeMotor injects wrapped encoder
   samples through the real CAN receive path. FakeIMU supplies attitude
   to ChassisSubsystem::periodic. The bridge checks the integer heading
   returned by the chassis each cycle. Robot-oriented driving uses wheel
   feedback for speed correction and does not steer from IMU yaw.
3. ChassisSubsystem::setChassisSpeeds runs production kinematics, wheel
   PIDs and power scaling. DJIMotor::sendValues transmits two CAN frames.
   The response contains the measured interval in microseconds, four
   signed commands captured by FakeMotor and chassis heading in degrees.
4. MuJoCo holds those torques over the measured interval (6 ms observed
   for a 5 ms sleep), stepping at 1 ms. Movement changes take effect at
   the next controller update. The final interval ends at the requested
   simulation duration rounded to a physics step.

The test fixture uses the chassis test radius of 0.22617 m, zero static
feedforward, active braking and fixed zero turret offset. It assumes
ideal ESC current feedback equal to the previous command and maps
±16383 to ±2 N m. These are illustrative settings. This runs the chassis
subsystem and its drivers in a test harness. Robot application scheduling,
electrical dynamics, sensor noise and hardware timing remain unmodeled.
