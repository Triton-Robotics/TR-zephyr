"""Drive the X-frame in MuJoCo, optionally replaying the four Stage 3B.1 CAN traces."""

import argparse
import csv
from contextlib import closing
from pathlib import Path

import mujoco
import numpy as np


DEFAULT_MOVES = Path(__file__).with_name("moves.csv")


def load_moves(path):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    columns = ("seconds", "forward_m_s", "left_m_s", "yaw_rad_s")
    moves = np.array([[float(row[key]) for key in columns] for row in rows])
    if not rows or not np.isfinite(moves).all() or np.any(moves[:, 0] <= 0):
        raise ValueError("Provide finite moves with positive durations")
    return moves


def wheel_targets(moves):
    # Project body-frame velocity at each wheel onto its rolling direction.
    # Outward axles give LF/RF/LB/RB the same signs as ChassisSubsystem.
    forward, left, yaw = moves[:, 1:].T
    translation = np.column_stack((forward - left, -forward - left,
                                   forward + left, -forward + left)) / np.sqrt(2)
    radius = np.hypot(0.16, 0.16)  # frame center to wheel center, m
    return (translation - radius * yaw[:, None]) / 0.073


def load_commands(directory):
    intervals = None
    commands = []
    for name in ("lf", "rf", "lb", "rb"):
        with (directory / f"{name}.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        times = [(float(row["start_s"]), float(row["end_s"])) for row in rows]
        if not times or (intervals is not None and times != intervals):
            raise ValueError("Expected four nonempty, synchronized motor traces")
        intervals = times
        commands.append([int(row["command"]) for row in rows])
    previous = 0
    for start, end in intervals:
        if start != previous or not start < end:
            raise ValueError("Expected contiguous intervals starting at zero")
        previous = end
    # Illustrative linear map from signed CAN units to wheel torque (N m).
    return np.array(intervals)[:, 1], np.array(commands).T * (2.0 / 16383)


def simulate(model, data, traces=None, moves=None):
    if traces:
        ends, commands = load_commands(traces)
    else:
        if moves is None:
            moves = load_moves(DEFAULT_MOVES)
        ends = moves[:, 0].cumsum()
        commands = wheel_targets(moves)
    # Passive rollers add DOFs between driven axles in the state vector.
    axles = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    dt = model.opt.timestep
    for step in range(round(ends[-1] / dt)):
        index = np.searchsorted(ends, step * dt + 1e-12, side="right")
        if traces:
            data.ctrl[:] = commands[index]
        else:
            # Speed feedback in rad/s. MJCF limits each torque to ±2 N m.
            data.ctrl[:] = 0.4 * (commands[index] - data.qvel[axles])
        mujoco.mj_step(model, data)
        yield data.time


def camera_setup(camera):
    camera.distance = 1.15
    camera.azimuth = 130
    camera.elevation = -38


def render(model, data, steps, path):
    import imageio_ffmpeg

    camera = mujoco.MjvCamera()
    camera_setup(camera)
    writer = imageio_ffmpeg.write_frames(str(path), (960, 540), fps=25, macro_block_size=1)
    writer.send(None)
    try:
        with mujoco.Renderer(model, height=540, width=960) as renderer:
            next_frame = 1
            for time in steps:
                if time + 1e-12 < next_frame / 25:
                    continue
                camera.lookat[:] = data.qpos[:3]
                renderer.update_scene(data, camera=camera)
                writer.send(renderer.render())
                next_frame += 1
    finally:
        writer.close()


def play(model, data, steps):
    import time
    import mujoco.viewer

    with mujoco.viewer.launch_passive(model, data) as viewer:
        camera_setup(viewer.cam)
        start = time.monotonic()
        next_frame = 1
        for elapsed in steps:
            if elapsed < next_frame / 60:
                continue
            if not viewer.is_running():
                break
            with viewer.lock():
                viewer.cam.lookat[:] = data.qpos[:3]
            viewer.sync()
            time.sleep(max(0, start + elapsed - time.monotonic()))
            next_frame += 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--moves", type=Path, help="movement CSV (default moves.csv)")
    source.add_argument("--traces", type=Path, help="directory with lf/rf/lb/rb.csv")
    parser.add_argument("--firmware", nargs="?", const=True, type=Path, metavar="PATH",
                        help="run ChassisSubsystem in native_sim (optional zephyr.exe path)")
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--video", type=Path, help="write an MP4 instead of opening the viewer")
    output.add_argument("--headless", action="store_true", help="run physics only")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("xframe.xml")))
    data = mujoco.MjData(model)
    if args.firmware:
        from firmware import find_controller, simulate_firmware

        if args.traces:
            parser.error("--firmware drives live CAN commands and cannot use --traces")
        executable = find_controller() if args.firmware is True else args.firmware
        print(f"Running ChassisSubsystem from {executable}")
        steps = simulate_firmware(model, data, load_moves(args.moves or DEFAULT_MOVES), executable)
    else:
        moves = load_moves(args.moves) if args.moves else None
        steps = simulate(model, data, args.traces, moves)
    with closing(steps):
        if args.video:
            render(model, data, steps, args.video)
        elif args.headless:
            for _ in steps:
                pass
        else:
            play(model, data, steps)
    print(f"t={data.time:.3f} s, frame position (m) {data.qpos[:3]}")
