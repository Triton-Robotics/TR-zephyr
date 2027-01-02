"""Check the exported M3508 traces against the two closed-loop scenarios."""

import argparse
import csv
import math
from pathlib import Path


def check_trace(path, targets):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(targets), (path, len(rows))
    end = 0.0
    travel = 0
    for line, (row, target) in enumerate(zip(rows, targets), 2):
        location = (path, line)
        start = float(row["start_s"])
        assert start == end, location
        end = float(row["end_s"])
        assert end > start, location
        assert float(row["target_rad_s"]) == target, location
        actual = float(row["actual_rad_s"])
        rpm = int(row["rotor_rpm"])
        expected = rpm * math.tau / 60 / (3591 / 187)
        assert math.isclose(actual, expected, abs_tol=1e-5), location
        assert math.isclose(float(row["error_rad_s"]), target - actual, abs_tol=1e-5), location

        # At this sampling rate even peak speed moves less than one rotor turn.
        ticks = int(row["encoder_ticks"])
        assert abs(ticks - travel) < 8192, location
        travel = ticks
    return rows


def check(directory):
    tracking = check_trace(directory / "tracking.csv", [15] * 300 + [-15] * 300 + [0] * 300)
    assert all(row["enabled"] == "1" for row in tracking)
    assert int(tracking[0]["command"]) > 0 > int(tracking[300]["command"])
    assert int(tracking[299]["encoder_ticks"]) > 8192
    assert int(tracking[599]["encoder_ticks"]) < int(tracking[299]["encoder_ticks"])

    saturation = check_trace(directory / "saturation.csv", [100] + [0] * 100)
    assert saturation[0]["enabled"] == "1" and int(saturation[0]["command"]) == 16383
    assert all(row["enabled"] == "0" and int(row["command"]) == 0 for row in saturation[1:])
    assert int(saturation[0]["rotor_rpm"]) > int(saturation[1]["rotor_rpm"]) > 0


def check_wheels(directory):
    # Each column follows one CAN ID through all six wheel patterns.
    schedules = {
        "lf": (6, 12, -12, -10, 0, 8),
        "rf": (-12, -12, -12, -10, 0, 0),
        "lb": (15, 12, 12, -10, 0, -6),
        "rb": (-9, -12, 12, -10, 0, 12),
    }
    reference = None
    for wheel, schedule in schedules.items():
        targets = [speed for speed in schedule for _ in range(300)]
        targets.insert(1500, -100 if wheel == "rf" else schedule[-1])
        rows = check_trace(directory / f"{wheel}.csv", targets)
        times = [(row["start_s"], row["end_s"]) for row in rows]
        if reference is None:
            reference = times
        assert times == reference, wheel
        for index, row in enumerate(rows):
            disabled = wheel == "rf" and index > 1500
            assert int(row["enabled"]) == int(not disabled), (wheel, index)
            if disabled:
                assert int(row["command"]) == 0
        if wheel == "rf":
            assert int(rows[1500]["command"]) == -16383


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    directory = parser.parse_args().directory
    check(directory)
    check_wheels(directory)
    print("Single-motor and four-wheel traces passed.")
