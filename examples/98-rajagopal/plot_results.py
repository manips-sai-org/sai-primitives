"""Make standalone figures from the saved tuning measurements (Matplotlib)."""
import csv
import json
import os
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE / "build/mplconfig")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def rows(name):
    with (HERE / name).open() as source:
        return list(csv.DictReader(source))


def main():
    report = json.loads((HERE / "validation_summary.json").read_text())
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(3, 4, figsize=(15, 9), constrained_layout=True)
    for column, (scenario, bound) in enumerate(zip(("knee", "elbow", "shoulder", "torso"), (.02, .04, .04, .01))):
        data = rows(f"trajectory_{scenario}.csv")
        x = {key: np.array([float(row[key]) for row in data]) for key in data[0]}
        t = x["time"]
        ax = axes[0, column]
        ax.semilogy(t, np.maximum(x["lambda"], 1e-10), color="#245580", lw=1.5)
        ax.axhline(bound, color="#555555", ls="--", lw=1, label="Neighborhood bound")
        for kind, color in ((1, "#e49524"), (2, "#8766ae")):
            ax.fill_between(t, 0, 1, where=x[f"type{kind}"] > 0,
                            color=color, alpha=.23, transform=ax.get_xaxis_transform(), label=f"Type {kind}")
        ax.set_title(scenario.capitalize())
        ax.set_ylabel("Smallest retained eigenvalue")
        ax.grid(alpha=.2)
        if column == 0:
            ax.legend(fontsize=8, loc="lower left")
        ax = axes[1, column]
        if scenario == "torso":
            ax.plot(t, np.degrees(x["orientation_error"]), color="#245580")
            ax.set_ylabel("Orientation error [deg]")
        else:
            ax.plot(t, 1000*x["position_error"], color="#245580")
            ax.set_ylabel("Position error [mm]")
        ax.grid(alpha=.2)
        ax = axes[2, column]
        ax.plot(t, x["max_speed"], color="#245580")
        ax.set_ylabel("Max joint speed [m/s or rad/s]")
        ax.set_xlabel("Time [s]")
        ax.grid(alpha=.2)
    fig.suptitle("Rajagopal moving-pelvis hierarchy — two neighborhood entry and exit cycles", fontsize=15)
    fig.savefig(HERE / "neighborhood_behavior.svg")
    fig.savefig(HERE / "neighborhood_behavior.png", dpi=150)
    plt.close(fig)

    data = rows("classification_validation.csv")
    families = ("knee_r", "knee_l", "elbow_r", "elbow_l", "shoulder_r", "shoulder_l", "torso")
    fig, ax = plt.subplots(figsize=(11, 5), constrained_layout=True)
    for i, family in enumerate(families):
        group = [row for row in data if row["family"] == family]
        values = np.array([float(row["curvature"]) for row in group])
        correct = np.array([row["expected"] == row["actual"] for row in group])
        jitter = np.linspace(-.18, .18, len(group))
        ax.scatter(i+jitter[correct], np.maximum(values[correct], 1e-12), s=7,
                   alpha=.35, color="#245580", rasterized=True)
        ax.scatter(i+jitter[~correct], np.maximum(values[~correct], 1e-12), s=28,
                   marker="x", color="#bb382c", label="Label mismatch" if i == 2 else None)
        threshold = .1 if family == "torso" else .035 if family.startswith("shoulder") else .014 if family.startswith("elbow") else .02
        ax.plot([i-.3, i+.3], [threshold, threshold], color="#222222", lw=2)
    ax.set_yscale("log")
    ax.set_ylim(1e-12, 1)
    ax.set_xticks(range(len(families)), [f.replace("_", " ") for f in families])
    ax.set_ylabel("Admissible directional curvature |uᵀ H[v,v]|")
    ax.grid(axis="y", alpha=.2)
    c = report["classification"]
    ax.set_title(f"Expected-family label agreement: {100*c['accuracy']:.2f}% of {c['checked']:,} samples\n"
                 "Black bars: curvature tolerances; red crosses: retained classification exceptions")
    ax.legend()
    fig.savefig(HERE / "classification.svg")
    fig.savefig(HERE / "classification.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
