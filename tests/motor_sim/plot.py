"""Plot one or more motor_sim CSV traces as adjacent PNG files."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def read_trace(path):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"{path} has no samples")

    return rows


def plot(path):
    rows = read_trace(path)

    def values(column):
        return [float(row[column]) for row in rows]

    # Commands and targets are held over each interval. Feedback arrives at its end.
    end = values("end_s")
    edges = [float(rows[0]["start_s"]), *end]
    fig, axes = plt.subplots(4, 1, figsize=(10, 8), sharex=True, layout="constrained")
    speed, error, command, position = axes
    fig.suptitle(f"M3508  /  {path.stem}")
    speed.stairs(values("target_rad_s"), edges, baseline=None, label="Target", color="tab:orange")
    speed.plot(end, values("actual_rad_s"), label="Actual")
    speed.set_ylabel("Output (rad/s)")
    speed.legend(loc="upper right")
    error.plot(end, values("error_rad_s"), color="tab:red")
    error.set_ylabel("Error (rad/s)")
    command.stairs(values("command"), edges, baseline=None, color="tab:purple")
    command.set_ylabel("CAN command\n(raw units)")
    position.plot(end, values("encoder_ticks"), color="tab:green")
    position.set_ylabel("Rotor (ticks)")
    position.set_xlabel("Simulation time (s)")
    for axis in axes:
        axis.set_xlim(edges[0], edges[-1])
        axis.grid(alpha=0.25)
    output = path.with_suffix(".png")
    fig.savefig(output, dpi=150)
    plt.close(fig)
    print(output)


def plot_wheels(directory):
    fig, axes = plt.subplots(4, 2, figsize=(13, 8), sharex=True, layout="constrained")
    fig.suptitle("Infantry wheel commands and M3508 response")
    axes[0, 0].set_title("Output speed (rad/s)", loc="left")
    axes[0, 1].set_title("Signed CAN command (raw units)")
    for (speed, command), wheel in zip(axes, ("lf", "rf", "lb", "rb")):
        rows = read_trace(directory / f"{wheel}.csv")
        end = [float(row["end_s"]) for row in rows]
        edges = [float(rows[0]["start_s"]), *end]
        target = [float(row["target_rad_s"]) for row in rows]
        speed.stairs(target, edges, baseline=None, color="tab:orange", label="Target")
        speed.plot(end, [float(row["actual_rad_s"]) for row in rows], label="Actual")
        speed.set_ylabel(wheel.upper())
        command.stairs([int(row["command"]) for row in rows], edges,
                       baseline=None, color="tab:purple")
        for axis in (speed, command):
            axis.grid(alpha=0.25)
            axis.margins(x=0)
    axes[0, 0].legend(ncols=2, loc="upper right", bbox_to_anchor=(1, 1.3), frameon=False)
    fig.supxlabel("Simulation time (s)")
    output = directory / "wheels.png"
    fig.savefig(output, dpi=150)
    plt.close(fig)
    print(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path,
                        help="CSV file for one motor or directory for the four-wheel overview")
    for trace in parser.parse_args().traces:
        if trace.is_dir():
            plot_wheels(trace)
        else:
            plot(trace)
