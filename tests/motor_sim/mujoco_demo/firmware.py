"""Lockstep native_sim chassis controller for the MuJoCo X-frame."""

import os
from pathlib import Path
import select
import subprocess

import mujoco
import numpy as np


def find_controller():
    build = Path(__file__).resolve().parents[3] / "build/twister-chassis-sim"
    matches = list(build.glob("*/host_gnu/tests/chassis_sim/tr.sim.chassis/zephyr/zephyr.exe"))
    if len(matches) != 1:
        raise FileNotFoundError("Build tests/chassis_sim first or pass --firmware PATH")
    return matches[0]


def angles_deg(quat):
    # MuJoCo free-joint quaternion (w, x, y, z), ZYX Euler angles.
    w, x, y, z = quat
    return np.degrees([
        np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)),
        np.arcsin(np.clip(2 * (w*y - z*x), -1, 1)),
        np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
    ])


def exchange(process, request, angles, positions, speeds):
    # One line per control cycle. Skip the normal Ztest console output.
    values = np.concatenate((request, angles, positions, speeds))
    process.stdin.write((" ".join(map(str, values)) + "\n").encode())
    process.stdin.flush()
    while True:
        if not select.select([process.stdout], [], [], 5)[0]:
            raise TimeoutError("No native_sim controller response within five seconds")
        line = process.stdout.readline()
        if not line:
            raise RuntimeError("native_sim exited without a CAN response")
        if line.startswith(b"TR_CAN "):
            elapsed_us, lf, rf, lb, rb, heading = map(int, line.split()[1:])
            return elapsed_us, np.array([lf, rf, lb, rb]), heading
        if b"FAIL" in line or b"Assertion" in line:
            raise RuntimeError(line.decode().strip())


def simulate_firmware(model, data, moves, executable):
    ends = moves[:, 0].cumsum()
    joints = model.actuator_trnid[:, 0]
    positions = model.jnt_qposadr[joints]
    speeds = model.jnt_dofadr[joints]
    dt = model.opt.timestep
    total_steps = round(ends[-1] / dt)
    step = 0
    # Unbuffered pipes let select observe every reply even with Ztest banners.
    with subprocess.Popen([executable], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          bufsize=0, env={**os.environ, "TR_MUJOCO_BRIDGE": "1"}) as process:
        try:
            while step < total_steps:
                index = np.searchsorted(ends, step * dt + 1e-12, side="right")
                angles = angles_deg(data.qpos[3:7])
                elapsed_us, commands, heading = exchange(
                    process, moves[index, 1:], angles, data.qpos[positions], data.qvel[speeds])
                if heading != int(np.float32(angles[0])):
                    raise RuntimeError("Chassis heading disagrees with MuJoCo yaw")
                count = round(elapsed_us / (dt * 1e6))
                if count < 1 or not np.isclose(count * dt * 1e6, elapsed_us):
                    raise ValueError("Zephyr interval must span whole MuJoCo timesteps")
                # Same illustrative torque mapping as recorded CAN replay.
                data.ctrl[:] = commands * (2.0 / 16383)
                for _ in range(min(count, total_steps - step)):
                    mujoco.mj_step(model, data)
                    step += 1
                    yield data.time
            output, _ = process.communicate(timeout=5)
            if process.returncode or b"PROJECT EXECUTION SUCCESSFUL" not in output:
                raise RuntimeError(output.decode())
        finally:
            if process.poll() is None:
                process.kill()
