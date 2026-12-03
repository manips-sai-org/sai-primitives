#!/usr/bin/env python3
"""Plot trajectory following data from 25-panda_position_circle_tracking."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


DEFAULT_CSV = Path(__file__).with_name("trajectory_following.csv")
POSITION_AXES = ("x", "y", "z")
REQUIRED_COLUMNS = (
    "time",
    "goal_x",
    "goal_y",
    "goal_z",
    "current_x",
    "current_y",
    "current_z",
    "error_x",
    "error_y",
    "error_z",
    "error_norm",
    "posture_error",
)


def load_log(csv_path: Path) -> dict[str, list[float]]:
    data = {column: [] for column in REQUIRED_COLUMNS}

    with csv_path.open(newline="") as csv_file:
        reader = csv.DictReader(csv_file, skipinitialspace=True)
        fieldnames = reader.fieldnames or []
        missing_columns = [
            column for column in REQUIRED_COLUMNS if column not in fieldnames
        ]
        if missing_columns:
            joined_columns = ", ".join(missing_columns)
            raise ValueError(f"Missing required column(s): {joined_columns}")

        for row in reader:
            for column in REQUIRED_COLUMNS:
                data[column].append(float(row[column]))

    if not data["time"]:
        raise ValueError(f"No samples found in {csv_path}")

    start_time = data["time"][0]
    data["time"] = [time - start_time for time in data["time"]]
    return data


def import_pyplot():
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "matplotlib is required to plot trajectory following data. "
            "Install it with: python3 -m pip install matplotlib"
        ) from exc
    return plt


def plot_trajectory_following(data: dict[str, list[float]], plt):
    time = data["time"]

    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle("Panda Position Circle Tracking", fontsize=14)

    path_ax = axes[0][0]
    path_ax.plot(data["goal_x"], data["goal_y"], label="goal", linewidth=2.0)
    path_ax.plot(
        data["current_x"],
        data["current_y"],
        label="current",
        linewidth=1.8,
        linestyle="--",
    )
    path_ax.scatter([data["goal_x"][0]], [data["goal_y"][0]], s=35, label="start")
    path_ax.set_title("XY Path")
    path_ax.set_xlabel("x (m)")
    path_ax.set_ylabel("y (m)")
    path_ax.axis("equal")
    path_ax.grid(True, alpha=0.3)
    path_ax.legend()

    component_ax = axes[0][1]
    colors = {"x": "#1f77b4", "y": "#2ca02c", "z": "#d62728"}
    for axis in POSITION_AXES:
        component_ax.plot(
            time,
            data[f"goal_{axis}"],
            color=colors[axis],
            linewidth=2.0,
            label=f"goal {axis}",
        )
        component_ax.plot(
            time,
            data[f"current_{axis}"],
            color=colors[axis],
            linewidth=1.5,
            linestyle="--",
            label=f"current {axis}",
        )
    component_ax.set_title("Position Components")
    component_ax.set_xlabel("time (s)")
    component_ax.set_ylabel("position (m)")
    component_ax.grid(True, alpha=0.3)
    component_ax.legend(ncol=2, fontsize=8)

    error_ax = axes[1][0]
    for axis in POSITION_AXES:
        error_ax.plot(
            time,
            data[f"error_{axis}"],
            linewidth=1.5,
            label=f"{axis} error",
        )
    error_ax.plot(
        time,
        data["error_norm"],
        color="black",
        linewidth=2.0,
        label="error norm",
    )
    error_ax.set_title("Position Tracking Error")
    error_ax.set_xlabel("time (s)")
    error_ax.set_ylabel("error (m)")
    error_ax.grid(True, alpha=0.3)
    error_ax.legend()

    posture_ax = axes[1][1]
    posture_ax.plot(time, data["posture_error"], color="#9467bd", linewidth=2.0)
    posture_ax.set_title("Nullspace Posture Error")
    posture_ax.set_xlabel("time (s)")
    posture_ax.set_ylabel("joint error norm (rad)")
    posture_ax.grid(True, alpha=0.3)

    fig.tight_layout()
    return fig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Plot desired and measured position tracking from the Panda circle "
            "tracking example."
        )
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=DEFAULT_CSV,
        help=f"Trajectory CSV to plot. Defaults to {DEFAULT_CSV}.",
    )
    parser.add_argument(
        "--save",
        type=Path,
        help="Optional image path for saving the figure, for example tracking.png.",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Save without opening an interactive matplotlib window.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    data = load_log(args.csv)
    plt = import_pyplot()
    fig = plot_trajectory_following(data, plt)

    if args.save is not None:
        fig.savefig(args.save, dpi=180, bbox_inches="tight")

    if not args.no_show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    main()
