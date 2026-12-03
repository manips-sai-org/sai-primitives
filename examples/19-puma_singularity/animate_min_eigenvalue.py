#!/usr/bin/env python3
"""Animate the two smallest singularity eigenvalues from puma_singularity_mujoco.csv."""

from __future__ import annotations

import argparse
import bisect
import csv
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, FuncAnimation
from matplotlib.widgets import Button, Slider


DEFAULT_CSV = Path(__file__).with_name("puma_singularity_mujoco.csv")
DEFAULT_THRESHOLD = 5e-2
EIGENVALUE_PREFIX = "evalues__"


def load_smallest_eigenvalues(csv_path: Path) -> tuple[list[float], list[list[float]]]:
    times: list[float] = []
    smallest_eigenvalues = [[], []]

    with csv_path.open(newline="") as csv_file:
        reader = csv.DictReader(csv_file, skipinitialspace=True)
        fieldnames = reader.fieldnames or []
        eigenvalue_columns = [
            fieldname
            for fieldname in fieldnames
            if fieldname.strip().startswith(EIGENVALUE_PREFIX)
        ]
        eigenvalue_columns.sort(key=lambda name: int(name.split("__", 1)[1]))

        missing_columns = [column for column in ["time"] if column not in fieldnames]
        if missing_columns:
            joined_columns = ", ".join(missing_columns)
            raise ValueError(f"Missing required column(s): {joined_columns}")
        if not eigenvalue_columns:
            raise ValueError(f"No {EIGENVALUE_PREFIX}* columns found in {csv_path}")
        if len(eigenvalue_columns) < 2:
            raise ValueError(
                f"At least two {EIGENVALUE_PREFIX}* columns are required in {csv_path}"
            )

        for row in reader:
            eigenvalues = sorted(float(row[column]) for column in eigenvalue_columns)
            times.append(float(row["time"]))
            smallest_eigenvalues[0].append(eigenvalues[0])
            smallest_eigenvalues[1].append(eigenvalues[1])

    if not times:
        raise ValueError(f"No samples found in {csv_path}")

    start_time = times[0]
    times = [time - start_time for time in times]
    return times, smallest_eigenvalues


def threshold_spans(
    times: list[float],
    values: list[float],
    threshold: float,
) -> list[tuple[float, float]]:
    spans: list[tuple[float, float]] = []
    run_start: int | None = None

    for index, value in enumerate(values):
        if value < threshold and run_start is None:
            run_start = index
        elif value >= threshold and run_start is not None:
            spans.append(span_bounds(times, run_start, index - 1))
            run_start = None

    if run_start is not None:
        spans.append(span_bounds(times, run_start, len(values) - 1))

    return spans


def span_bounds(
    times: list[float],
    start_index: int,
    end_index: int,
) -> tuple[float, float]:
    start_time = times[start_index]
    end_time = times[end_index]

    if start_index > 0:
        start_time = 0.5 * (times[start_index - 1] + times[start_index])
    if end_index < len(times) - 1:
        end_time = 0.5 * (times[end_index] + times[end_index + 1])

    return start_time, end_time


def index_at_or_after_time(times: list[float], start_time: float) -> int:
    index = bisect.bisect_left(times, start_time)
    if index >= len(times):
        raise ValueError(
            f"--start-time must be less than or equal to {times[-1]:.6g} seconds"
        )
    return index


def realtime_fps(times: list[float], start_index: int) -> int:
    deltas = [
        times[index + 1] - times[index]
        for index in range(start_index, len(times) - 1)
        if times[index + 1] > times[index]
    ]
    if not deltas:
        raise ValueError("Cannot infer realtime FPS from fewer than two time samples")

    return max(1, round(1.0 / median(deltas)))


def make_animation(
    times: list[float],
    eigenvalue_series: list[list[float]],
    initial_window: float,
    interval_ms: int,
    start_index: int,
    threshold: float,
    recording: bool,
) -> FuncAnimation:
    min_eigenvalues = eigenvalue_series[0]
    animation_start_time = times[start_index]
    duration = times[-1]
    y_min = min(min(min(series) for series in eigenvalue_series), threshold)
    y_max = max(max(max(series) for series in eigenvalue_series), threshold)
    y_padding = max((y_max - y_min) * 0.08, 1e-3)
    max_window = max(duration, initial_window)

    fig, ax = plt.subplots(figsize=(11, 6))
    plt.subplots_adjust(bottom=0.12 if recording else 0.2)

    for span_start, span_end in threshold_spans(times, min_eigenvalues, threshold):
        ax.axvspan(
            span_start,
            span_end,
            color="#ff6b6b",
            alpha=0.18,
            linewidth=0,
            zorder=0,
        )

    ax.axhline(
        threshold,
        color="#d62728",
        linestyle="--",
        linewidth=1,
        alpha=0.65,
        label=f"threshold = {threshold:g}",
    )
    (line_1,) = ax.plot(
        [],
        [],
        color="#1f77b4",
        linewidth=2,
        label="smallest eigenvalue",
    )
    (line_2,) = ax.plot(
        [],
        [],
        color="#2ca02c",
        linewidth=2,
        label="2nd smallest eigenvalue",
    )
    (point_1,) = ax.plot([], [], marker="o", color="#1f77b4", markersize=7)
    (point_2,) = ax.plot([], [], marker="o", color="#2ca02c", markersize=7)

    ax.set_title("PUMA Smallest Two Eigenvalues Over Time")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Magnitude" if recording else "Eigenvalue")
    ax.set_ylim(y_min - y_padding, y_max * 0 + 0.3 + y_padding)
    ax.set_xlim(
        animation_start_time,
        animation_start_time + min(initial_window, max_window),
    )
    ax.grid(True, alpha=0.3)
    if not recording:
        ax.legend(loc="upper right")

    if recording:
        window_slider = None
    else:
        slider_ax = fig.add_axes((0.15, 0.08, 0.6, 0.035))
        window_slider = Slider(
            slider_ax,
            "Window (s)",
            valmin=0.5,
            valmax=max_window,
            valinit=min(initial_window, max_window),
            valstep=0.1,
        )

        button_ax = fig.add_axes((0.8, 0.065, 0.12, 0.06))
        pause_button = Button(button_ax, "Pause")
        state = {"paused": False}

        def set_paused(event=None) -> None:
            state["paused"] = not state["paused"]
            if state["paused"]:
                animation.event_source.stop()
                pause_button.label.set_text("Resume")
            else:
                animation.event_source.start()
                pause_button.label.set_text("Pause")

        pause_button.on_clicked(set_paused)

    def update(frame: int):
        current_time = times[frame]
        window = initial_window if recording else window_slider.val
        window_start = max(animation_start_time, current_time - window)
        window_start_index = frame
        while window_start_index > 0 and times[window_start_index - 1] >= window_start:
            window_start_index -= 1

        visible_times = times[window_start_index : frame + 1]
        visible_eigenvalues_1 = eigenvalue_series[0][window_start_index : frame + 1]
        visible_eigenvalues_2 = eigenvalue_series[1][window_start_index : frame + 1]
        line_1.set_data(visible_times, visible_eigenvalues_1)
        line_2.set_data(visible_times, visible_eigenvalues_2)
        point_1.set_data([current_time], [eigenvalue_series[0][frame]])
        point_2.set_data([current_time], [eigenvalue_series[1][frame]])
        ax.set_xlim(window_start, max(window_start + window, current_time + 1e-6))
        return line_1, line_2, point_1, point_2

    animation = FuncAnimation(
        fig,
        update,
        frames=range(start_index, len(times)),
        interval=interval_ms,
        blit=False,
        repeat=not recording,
    )
    return animation


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Animate the two smallest eigenvalues from the PUMA MuJoCo log CSV."
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=DEFAULT_CSV,
        help=f"CSV file to plot. Defaults to {DEFAULT_CSV}.",
    )
    parser.add_argument(
        "--window",
        type=float,
        default=5.0,
        help="Initial sliding time window in seconds.",
    )
    parser.add_argument(
        "--interval-ms",
        type=int,
        default=20,
        help="Animation frame interval in milliseconds.",
    )
    parser.add_argument(
        "--start-index",
        type=int,
        default=None,
        help="Zero-based sample index where the animation starts. Overrides --start-time.",
    )
    parser.add_argument(
        "--start-time",
        type=float,
        default=0.0,
        help="Time in seconds where the animation starts.",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=DEFAULT_THRESHOLD,
        help="Highlight time windows where the smallest eigenvalue is below this value.",
    )
    parser.add_argument(
        "--record-mp4",
        type=Path,
        default=None,
        help="Record the animation to this MP4 path in realtime instead of showing it.",
    )
    parser.add_argument(
        "--record-dpi",
        type=int,
        default=150,
        help="DPI used when saving with --record-mp4.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.window <= 0:
        raise ValueError("--window must be greater than zero")
    if args.interval_ms <= 0:
        raise ValueError("--interval-ms must be greater than zero")
    if args.record_dpi <= 0:
        raise ValueError("--record-dpi must be greater than zero")

    times, eigenvalue_series = load_smallest_eigenvalues(args.csv)
    if args.start_index is None:
        if args.start_time < times[0]:
            raise ValueError(f"--start-time must be at least {times[0]:.6g} seconds")
        start_index = index_at_or_after_time(times, args.start_time)
    else:
        if args.start_index < 0 or args.start_index >= len(times):
            raise ValueError(
                f"--start-index must be between 0 and {len(times) - 1}, inclusive"
            )
        start_index = args.start_index

    animation = make_animation(
        times,
        eigenvalue_series,
        args.window,
        args.interval_ms,
        start_index,
        args.threshold,
        recording=args.record_mp4 is not None,
    )
    if args.record_mp4 is None:
        plt.show()
    else:
        args.record_mp4.parent.mkdir(parents=True, exist_ok=True)
        if not FFMpegWriter.isAvailable():
            raise RuntimeError("ffmpeg is required to record an MP4 with matplotlib")

        fps = realtime_fps(times, start_index)
        writer = FFMpegWriter(fps=fps)
        print(f"Recording {args.record_mp4} at {fps} fps")
        animation.save(args.record_mp4, writer=writer, dpi=args.record_dpi)
        plt.close()


if __name__ == "__main__":
    main()
