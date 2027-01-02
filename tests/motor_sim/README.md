# M3508 simulation – single motor and four wheels

Run from the repository root in Ubuntu with the Zephyr environment active.

```sh
west twister -T tests/motor_sim -p native_sim/native/64 -O build/twister-motor-sim
```

The speed test requests +15, -15 and 0 rad/s at the gearbox output.
Each cycle clears the previous transmission, calls production
`DJIMotor::sendValues()` and reads motor 1's signed command from CAN1
through `FakeMotor`. The model holds that command over the actual simulated
sleep interval (5 ms requested). The fake ESC returns rounded rotor RPM,
wrapped encoder ticks and a 16-bit CAN timestamp. The production receive
path converts RPM to output rad/s and reconstructs continuous travel.

The independent C++ model in `src/FirstOrderMotor.h` solves
`tau * d(rpm)/dt + rpm = K * command` and integrates rotor turns exactly
for each constant command. Only the simulated ESC rounds the state.
The example K of 0.5 rotor RPM per command unit and tau of 0.1 s are
illustrative. The PI gains are test settings. Do not use these values
as hardware tuning guidance. The model omits load changes, backlash,
electrical dynamics, heating and CAN delays.

The analytic test checks speed and distance after a step and coast.
The closed loop must stay within 0.05 rad/s over the last 20 samples
of each 300-sample segment. A separate test checks saturation and
zero command with residual motion after disabling the controller.

## Optional CSV and plots

This native_sim configuration uses host libc (`CONFIG_EXTERNAL_LIBC=y`).
Set `MOTOR_SIM_CSV_DIR` for one invocation to stream CSV directly from
the simulator. Use an existing absolute directory because Twister can
change the working directory. Each run replaces the six files, so give
concurrent runs separate directories. Unset or empty disables export.
A failed open, write or close fails the corresponding test.

```sh
source .venv/bin/activate
mkdir -p build/motor-sim
MOTOR_SIM_CSV_DIR="$PWD/build/motor-sim" west twister -T tests/motor_sim \
    -p native_sim/native/64 -O build/twister-motor-sim-csv
python tests/motor_sim/check_csv.py build/motor-sim

# Only plotting needs matplotlib. Install once in the active environment.
python -m pip install matplotlib
MPLBACKEND=Agg python tests/motor_sim/plot.py build/motor-sim build/motor-sim/*.csv
```

The plotter writes a PNG beside each input, including on headless hosts.
`tracking.csv` contains 300 intervals each of forward step, reversal and
active stop. `saturation.csv` starts with one saturated interval at a
100 rad/s request followed by 100 disabled intervals of coasting.
The analytic model and metrics unit tests produce no traces.

| Column | Meaning |
| --- | --- |
| `start_s`, `end_s` | Simulated seconds since loop creation. Use their difference for actual elapsed time. |
| `enabled` | 1 for speed control, 0 for disabled |
| `target_rad_s` | Requested gearbox output speed during the interval, recorded as zero when disabled |
| `command` | Signed raw CAN command held over the interval |
| `actual_rad_s` | Output speed from production feedback at interval end |
| `rotor_rpm` | Signed integer rotor RPM received from the fake ESC |
| `encoder_ticks` | Continuous production rotor position relative to the first sample, 8192 ticks per turn |
| `error_rad_s` | Target minus end-of-interval actual speed. During coast this is a reference difference only. |

The plotter draws held inputs as steps and samples feedback at `end_s`.
For future identification, fit K and tau from measured command and rotor
RPM under a fixed load, then validate on a separate trace. Fitting target
speed to measured speed would include the controller dynamics.

## Stage 3A.4 performance metrics

The default Twister run evaluates each speed step in constant memory, even
with CSV disabled. From the repository root, display the results with

```sh
find build/twister-motor-sim -name handler.log -exec grep -h 'M3508 ' {} +
```

`src/StepMetrics.h` uses the measured speed just before each nonzero step
as its starting point. For reversal and stopping, progress is the signed
change in measured speed divided by the signed change from that starting
speed to the target. This also works for a zero target. Times use the
actual simulated interval and the first qualifying feedback sample,
without interpolation.

| Metric | Definition | Tracking regression limit |
| --- | --- | --- |
| Rise | Time between first reaching 10% and 90% progress | < 0.4 s |
| Settle | First sample of the final continuous stretch within ±0.05 rad/s, relative to step start | < 1 s |
| Overshoot | Peak progress above 100%, as a percentage of step size | < 1% |
| Bias | Time-weighted mean of target minus actual over that final stretch | Magnitude < 0.02 rad/s |
| Peak | Maximum absolute raw CAN command | Below 16383 |
| Saturated | Time at either command limit | 0 s |
| IAE | Sum of absolute end-sample velocity error times interval duration | < 2.3 rad for forward and stop, < 4.5 rad for reversal |

These are provisional regression limits based on the illustrative plant
and PI gains. The existing last-20-samples check also enforces sustained
tracking. The 100 rad/s pulse lasts only one interval, so its report
includes only peak, saturation duration and IAE. Disabled coasting is
excluded from controller metrics.

## Stage 3B.1 four independent wheel motors

The same Twister command also runs `test_four_wheel_tracking`. Each wheel
has a test-local production DJIMotor with the Stage 3A PI settings, a
FakeMotor and a separate first-order model. These are wheel speed requests
in output rad/s. The patterns follow the chassis sign conventions. This
stage bypasses ChassisSubsystem's separate RPM controller. Mechanical
coupling, chassis pose, slip and IMU feedback are future work.

| Pattern | LF (ID 5) | RF (ID 1) | LB (ID 2) | RB (ID 4) |
| --- | ---: | ---: | ---: | ---: |
| Independent | 6 | -12 | 15 | -9 |
| Forward | 12 | -12 | 12 | -12 |
| Strafe | -12 | -12 | 12 | 12 |
| Spin | -10 | -10 | -10 | -10 |
| Active stop | 0 | 0 | 0 | 0 |
| Isolation | 8 | -100 then off | -6 | 12 |

Each of the first five patterns lasts 300 intervals. The final pattern
saturates RF for one interval then disables it for 300 intervals.
All four commands are captured from the two CAN1 frames before one shared
sleep. The models advance by the same elapsed time and return feedback
with the same end timestamp. The test stack is 16 KiB to accommodate
four local motor and stream objects.

The CSV command above also produces `lf.csv`, `rf.csv`, `lb.csv` and
`rb.csv`. The checker verifies synchronized intervals and each wheel's
schedule. Pass the directory alone to generate just the overview with
one row per wheel and separate vertical scales for each panel.

```sh
MPLBACKEND=Agg python tests/motor_sim/plot.py build/motor-sim
# Open build/motor-sim/wheels.png
```

## MuJoCo with the production chassis controller

For live closed-loop control with `ChassisSubsystem`, build the
[native_sim chassis bridge](../chassis_sim/README.md) and pass `--firmware`.
It accepts the same movement files and viewer, headless and video output
options shown below. Without that flag the standalone demo uses Python.

## Optional MuJoCo X-frame demo

Run the standalone Python demo from the repository root. It uses no
Zephyr build or hardware. The interactive viewer needs a graphical desktop
and OpenGL. The orange mark on the center plate points forward.

```sh
source .venv/bin/activate
python -m pip install mujoco
python tests/motor_sim/mujoco_demo/run.py
```

### Program a movement pattern

Edit [moves.csv](mujoco_demo/moves.csv) and rerun the viewer. Each row holds
one robot-relative velocity for the specified duration. The demo drives
forward, strafes left, returns diagonally, spins, follows an arc and brakes.
To keep the default, copy the file and select your copy with `--moves`.
Try the [square](mujoco_demo/square.csv) with

```sh
python tests/motor_sim/mujoco_demo/run.py --moves tests/motor_sim/mujoco_demo/square.csv
```

For example, this sequence strafes right for one second, then moves forward
while turning counterclockwise for two seconds, then brakes.

```csv
seconds,forward_m_s,left_m_s,yaw_rad_s
1,0,-0.5,0
2,0.4,0,0.8
0.6,0,0,0
```

Use positive durations in seconds, preferably multiples of the 1 ms physics
step. Positive speeds mean forward and left in m/s and counterclockwise
rotation in rad/s viewed from above. Combine columns for diagonal or
curved paths. Add a final zero command to allow time to stop. These are
velocity requests, so acceleration, slip and braking affect the distance.

### Omni-wheel model

All four axles point outward along the diagonal beams. Each 73 mm radius
wheel has one torque motor and 16 passive rollers with tangent hinges.
The wheel centers form a 320 mm square. The Python controller projects
the requested body velocity onto each rolling direction, then applies
proportional wheel speed feedback. The wheel signs match ChassisSubsystem.
MuJoCo integrates the frame and floor contacts. Geometry, contact
compliance, mass and torque limits are illustrative.

For a physics check without a display, or to replay the four CSV files
from the Twister run above, use

```sh
python -B tests/motor_sim/mujoco_demo/check_demo.py
python tests/motor_sim/mujoco_demo/run.py --headless --traces build/motor-sim
```

Replay holds each signed command over its recorded interval and maps
±16383 to ±2 N m at the wheel. The motor order is LF, RF, LB, RB.
Use either `--traces` or `--moves` per run. This is open-loop playback. The original PID
saw the first-order plant, and receives no MuJoCo state during playback.

To record a video on Linux with EGL, run the following. Add
`--traces build/motor-sim` to record replay instead.

```sh
python -m pip install imageio-ffmpeg
mkdir -p build/mujoco
MUJOCO_GL=egl python tests/motor_sim/mujoco_demo/run.py --video build/mujoco/xframe.mp4
```
