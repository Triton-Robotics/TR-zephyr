"""Headless physics checks for the standalone X-frame demo."""

import argparse
from contextlib import closing
from pathlib import Path

import mujoco
import numpy as np

from run import load_moves, simulate


def check_feedback(model, executable):
    from firmware import simulate_firmware

    # At identical requests and zero previous current, only LF is already moving.
    moves = np.array([[0.012, 0.2, 0, 0]])
    data = mujoco.MjData(model)
    data.qvel[model.jnt_dofadr[model.joint("lf_axle").id]] = 1
    with closing(simulate_firmware(model, data, moves, executable)) as steps:
        next(steps)
        lf, rf, lb, rb = data.ctrl
        assert 0 < lf < lb and rf == rb == -lb
        for _ in steps:
            pass


def check(firmware=False):
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("xframe.xml")))
    if firmware:
        from firmware import find_controller, simulate_firmware

        executable = find_controller()
        check_feedback(model, executable)

    def run(data, moves):
        if firmware:
            return simulate_firmware(model, data, moves, executable)
        return simulate(model, data, moves=moves)

    axles = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    assert model.nu == 4 and len(set(axles)) == 4
    # Start each motion from rest and verify wheel direction and chassis travel.
    cases = [
        ((0.5, 0, 0), (1, -1, 1, -1)),
        ((0, 0.5, 0), (-1, -1, 1, 1)),
        ((0.3, 0.3, 0), (0, -1, 1, 0)),
        ((0, 0, 1), (-1, -1, -1, -1)),
    ]
    for (forward, left, yaw), signs in cases:
        data = mujoco.MjData(model)
        moves = np.array([[1, forward, left, yaw], [0.6, 0, 0, 0]])
        for step, _ in enumerate(run(data, moves), start=1):
            assert 0.06 < data.qpos[2] < 0.09
            if step == round(0.8 / model.opt.timestep):
                assert np.all(np.sign(np.round(data.qvel[axles], 1)) == signs)
        np.testing.assert_allclose(data.qpos[:2], [forward, left], atol=0.07)
        heading = 2 * np.arctan2(data.qpos[6], data.qpos[3])
        assert abs(heading - yaw) < 0.15
        # Passive rollers may keep spinning after the chassis stops.
        assert np.max(np.abs(data.qvel[:6])) < 0.05

    square = load_moves(Path(__file__).with_name("square.csv"))
    data = mujoco.MjData(model)
    for _ in run(data, square):
        pass
    assert np.isclose(data.time, square[:, 0].sum())
    assert np.linalg.norm(data.qpos[:2]) < 0.1
    print("Forward, strafe, diagonal, yaw, braking and square checks passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", action="store_true", help="test the native_sim controller")
    check(parser.parse_args().firmware)
