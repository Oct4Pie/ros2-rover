#!/usr/bin/env python3
"""Render the README figure from the headless acceptance run."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import matplotlib

matplotlib.use("Agg")

from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import MultipleLocator


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report = json.loads(args.report.read_text(encoding="utf-8"))
    world = (
        Path(__file__).resolve().parents[1] / "src/rover_bringup/worlds/workshop.sdf"
    )
    bench = ElementTree.parse(world).find(".//model[@name='workbench']")
    if bench is None:
        raise ValueError("Workshop world has no workbench")
    bench_x, bench_y, *_ = map(float, bench.findtext("pose", "").split())
    width, height, _ = map(
        float, bench.findtext(".//collision/geometry/box/size", "").split()
    )

    bg, panel, ink = "#101b2a", "#152538", "#eef5fa"
    muted, grid, cyan, amber = "#a8bccb", "#324659", "#54dbc6", "#f5c07c"
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "text.color": ink,
            "axes.labelcolor": muted,
            "xtick.color": muted,
            "ytick.color": muted,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": grid,
        }
    )
    fig = plt.figure(figsize=(12, 6.0), facecolor=bg)
    ax = fig.add_axes([0.085, 0.15, 0.49, 0.63], facecolor=panel)
    fig.text(0.065, 0.91, "Autonomous workshop patrol", size=27, weight="bold")
    fig.text(
        0.066,
        0.845,
        "ROS 2 Jazzy  /  Gazebo Harmonic  /  headless ARM64",
        color=muted,
        size=12,
    )

    _, x, y = zip(*report["ground_truth_txy"], strict=True)
    ax.add_patch(
        Rectangle(
            (bench_x - width / 2, bench_y - height / 2),
            width,
            height,
            facecolor=grid,
            edgecolor=muted,
            linewidth=0.8,
        )
    )
    ax.text(bench_x, bench_y, "Workbench", color=ink, ha="center", va="center", size=8)
    ax.plot(x, y, color=cyan, linewidth=2.3, label="Gazebo ground truth")
    ax.scatter(x[0], y[0], s=20, color=cyan, zorder=4)
    ax.annotate(
        "Start",
        (x[0], y[0]),
        xytext=(0, -15),
        textcoords="offset points",
        color=muted,
        size=8,
        ha="center",
    )
    for index, waypoint in enumerate(report["waypoints"], 1):
        gx, gy, _ = waypoint["goal"]
        px, py = waypoint["actual_xy_m"]
        ax.plot([gx, px], [gy, py], color=amber, linestyle=":", linewidth=1.1)
        ax.scatter(
            gx, gy, color=panel, edgecolors=amber, linewidths=1.8, s=50, zorder=4
        )
        ax.annotate(
            str(index),
            (gx, gy),
            xytext=(8, 5),
            textcoords="offset points",
            color=amber,
            weight="bold",
            size=10,
        )
    ax.set(
        xlabel="World x (m)",
        ylabel="World y (m)",
        xlim=(-0.28, 1.83),
        ylim=(-0.28, 1.91),
    )
    ax.set_aspect("equal")
    ax.xaxis.set_major_locator(MultipleLocator(0.5))
    ax.yaxis.set_major_locator(MultipleLocator(0.5))
    ax.grid(color=grid, linewidth=0.55)
    ax.set_axisbelow(True)

    side = fig.add_axes([0.60, 0.19, 0.33, 0.59], facecolor=bg)
    side.set_axis_off()
    side.text(0, 0.94, "WAYPOINT POSITION ERROR", color=muted, size=10, weight="bold")
    for index, waypoint in enumerate(report["waypoints"], 1):
        line = 0.90 - index * 0.095
        side.text(
            0, line, f"{index}   {waypoint['position_m']:.3f} m", color=amber, size=13
        )
    side.text(
        0, 0.51, f"{report['simulated_seconds']:.2f} s simulated", color=muted, size=10
    )
    side.plot([0, 1], [0.42, 0.42], color=grid, linewidth=1)
    side.text(0, 0.33, "POSITION RMSE VS. GAZEBO", color=muted, size=10, weight="bold")
    names = {
        "wheel": "Raw wheels",
        "custom_ekf": "Custom EKF",
        "robot_localization": "robot_localization",
    }
    for index, (key, name) in enumerate(names.items(), 1):
        line = 0.33 - index * 0.105
        color = cyan if key == "custom_ekf" else ink
        side.text(0, line, name, size=12, color=color)
        side.text(
            0.97,
            line,
            f"{report['estimation'][key]['rmse_m']:.3f} m",
            ha="right",
            size=12,
            color=color,
        )
    side.set(xlim=(0, 1), ylim=(0, 1))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=130, facecolor=bg)


if __name__ == "__main__":
    main()
