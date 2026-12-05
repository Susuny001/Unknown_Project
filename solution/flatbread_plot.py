"""Draw collection trajectories from simulator logs."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from matplotlib.lines import Line2D
from matplotlib.patches import Circle

from flatbread_simulator import ARENA_RADIUS
from question2_plot import INK, MUTED, plt, style_axes


def draw_case(ax, record):
    scenario, result = record["scenario"], record["result"]
    finish = result["collection_time_s"] if result["complete"] else result["time_until_strategy_stops_s"]
    route = [(0., 0.)]
    listening = set()
    collected = []
    for action in result["actions"]:
        if action["elapsed_s"] > finish:
            break
        point = tuple(action["position_m"])
        if action["action"] == "move":
            route.append(point)
        elif action["action"] == "listen":
            listening.add(point)
        elif action["action"] == "eat" and action["result"]:
            collected.append(point)

    ax.add_patch(Circle((0, 0), ARENA_RADIUS, fc="#eef4f2", ec="#a6bcbb", lw=1.3, zorder=0))
    ax.plot(*zip(*route), color="#17766b", lw=1.35, alpha=0.85, zorder=2)
    if listening:
        ax.scatter(*zip(*sorted(listening)), s=22, fc="#d8efec", ec="#17766b", lw=0.8, zorder=3)
    if collected:
        ax.scatter(*zip(*collected), s=39, fc="#efad55", ec="white", lw=0.85, zorder=4)
    directions = [(bread["position"], math.radians(bread["direction_deg"]))
                  for bread in scenario["flatbreads"] if bread["direction_deg"] is not None]
    if directions:
        dx = [215 * math.cos(theta) for _, theta in directions]
        dy = [215 * math.sin(theta) for _, theta in directions]
        x, y = zip(*(point for point, _ in directions))
        ax.quiver(x, y, dx, dy, color="#a15831", angles="xy", scale_units="xy", scale=1, width=0.0038, zorder=3)
    ax.scatter(0, 0, s=46, marker="D", fc=INK, ec="white", lw=0.8, zorder=5)
    missing = [bread["position"] for bread in scenario["flatbreads"]
               if bread["channel"] in result["uneaten_channels"]]
    if missing:
        ax.scatter(*zip(*missing), s=55, marker="x", color="#b43651", zorder=6)
    limit = max(ARENA_RADIUS, max(abs(coordinate) for point in route for coordinate in point)) + 150
    ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)", xlim=(-limit, limit), ylim=(-limit, limit))
    ax.set_title(f"第 {scenario['question']} 问 · 种子 {scenario['seed']}", loc="left", fontsize=13, fontweight="bold")
    ax.text(0, -0.19, f"已取食 {result['eaten']}/{result['total']}  ·  {result['seconds_per_flatbread']:.1f} 秒/个",
            transform=ax.transAxes, color=MUTED, fontsize=10)
    style_axes(ax)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs=2)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    records = [json.loads(path.read_text(encoding="utf-8")) for path in args.logs]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 6.0))
    fig.subplots_adjust(left=0.09, right=0.97, wspace=0.24, top=0.80, bottom=0.22)
    fig.text(0.088, 0.93, "第三、四问取食轨迹", color=INK, fontsize=22, fontweight="bold")
    fig.text(0.09, 0.868, "轨迹画到最后一口。浅色圆域为烧饼投放范围。", color=MUTED, fontsize=10.5)
    for ax, record in zip(axes, records):
        draw_case(ax, record)
    legend = [
        Line2D([], [], color="#17766b", lw=1.4, label="行走路线"),
        Line2D([], [], ls="none", marker="o", mfc="#d8efec", mec="#17766b", label="测向点"),
        Line2D([], [], ls="none", marker="o", mfc="#efad55", mec="white", label="已取食"),
        Line2D([], [], ls="none", marker="D", color=INK, label="出发点"),
    ]
    if any(bread["direction_deg"] is not None for record in records for bread in record["scenario"]["flatbreads"]):
        legend.append(Line2D([], [], ls="none", marker=">", color="#a15831", label="定向朝向"))
    if any(record["result"]["uneaten_channels"] for record in records):
        legend.append(Line2D([], [], ls="none", marker="x", color="#b43651", label="未取食"))
    fig.legend(handles=legend, loc="lower center", ncol=len(legend), frameon=False, bbox_to_anchor=(0.5, 0.03))
    fig.savefig(args.output, dpi=220)


if __name__ == "__main__":
    main()
