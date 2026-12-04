"""Draw the certified good region for a second Q3 bearing.

The first survey is fixed at the origin with its bearing along +y.  For every
candidate second-station position q, ``guaranteed_bearing_radius`` returns a
conservative upper bound on the circumradius after the second bearing.  A
point is in the good region when that bound is below R = 160 m.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from flatbread_q3 import guaranteed_bearing_radius
from flatbread_search import Track
from flatbread_simulator import ARENA_RADIUS, Reading
from question2_plot import INK, MUTED, plt, style_axes

HERE = Path(__file__).resolve().parent
LIMIT = 160.0
FIRST_BEARING_DEG = 90.0
LEVELS = (0.0, 20.0, 40.0, 80.0, 160.0, 300.0, 600.0, 900.0)
COLORS = ("#0d4f49", "#1d7a6d", "#3f9b8c", "#8ec9bd", "#dfe4e3", "#eef1f0", "#f9fafa")


def first_track() -> Track:
    track = Track(omnidirectional=True)
    track.add((0.0, 0.0), Reading("bearing", FIRST_BEARING_DEG))
    return track


def bound_grid(track: Track, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    values = np.full((len(ys), len(xs)), np.nan)
    for row, y in enumerate(ys):
        for column, x in enumerate(xs):
            if x * x + y * y > ARENA_RADIUS**2:
                continue
            bound = guaranteed_bearing_radius(track, (float(x), float(y)))
            if bound is not None and math.isfinite(bound):
                values[row, column] = bound
    return values


def draw_arena(ax) -> None:
    ax.add_patch(plt.Circle((0.0, 0.0), ARENA_RADIUS, fc="#f6f8f7", ec="#a6bcbb", lw=1.1, zorder=0))
    ax.set_aspect("equal")
    style_axes(ax)


def draw_first_wedge(ax, track: Track, **kwargs) -> None:
    polygon = np.asarray(track.polygon)
    ax.fill(polygon[:, 0], polygon[:, 1], fc="#f6dca5", ec="#bd7f28", lw=1.0, zorder=4, **kwargs)


def main() -> None:
    track = first_track()
    full_xs = np.arange(-ARENA_RADIUS, ARENA_RADIUS + 1.0, 20.0)
    full_ys = full_xs
    full = bound_grid(track, full_xs, full_ys)

    zoom_xs = np.arange(-750.0, 750.0 + 1.0, 5.0)
    zoom_ys = np.arange(350.0, 1050.0 + 1.0, 5.0)
    zoom = bound_grid(track, zoom_xs, zoom_ys)

    figure = plt.figure(figsize=(12.8, 6.3))
    grid = figure.add_gridspec(1, 2, width_ratios=(1.0, 1.35), wspace=0.16)
    ax_full = figure.add_subplot(grid[0, 0])
    ax_zoom = figure.add_subplot(grid[0, 1])

    figure.text(0.055, 0.935, "第三问二测点好区", color=INK, fontsize=23, fontweight="bold")
    figure.text(
        0.057, 0.872,
        "首测点固定在原点，首测示向 +y，方位误差 ±1°；颜色为二测后外接圆半径的保证上界，"
        "绿色两瓣（红线外侧）为保守保证上界 < 160 m 的好区。",
        color=MUTED, fontsize=10.5,
    )

    # Full arena: show where the two small good lobes sit.
    draw_arena(ax_full)
    good = np.ma.masked_invalid(np.where(np.isfinite(full), (full < LIMIT).astype(float), np.nan))
    ax_full.contourf(full_xs, full_ys, good, levels=(0.5, 1.5), colors=("#2f8f7f",), zorder=1)
    ax_full.contour(full_xs, full_ys, good, levels=(0.5,), colors=("#0b4f4a",), linewidths=1.0, zorder=2)
    draw_first_wedge(ax_full, track, alpha=0.95)
    ax_full.add_patch(plt.Rectangle((-750, 350), 1500, 700, fill=False, ec="#b33b35",
                                    lw=1.5, ls=(0, (5, 4)), zorder=6))
    ax_full.annotate("好区（两瓣）", xy=(450, 750), xytext=(780, 1180),
                     color="#b33b35", fontsize=10, fontweight="bold",
                     arrowprops={"arrowstyle": "->", "color": "#b33b35", "lw": 1.1}, zorder=7)
    ax_full.annotate("首测楔形", xy=(0, 1050), xytext=(-720, 1460), color="#8a4a1e", fontsize=10,
                     arrowprops={"arrowstyle": "->", "color": "#8a4a1e", "lw": 1.0}, zorder=7)
    ax_full.scatter(0, 0, s=58, marker="D", fc=INK, ec="white", lw=0.9, zorder=8)
    ax_full.annotate("首测点", (0, 0), xytext=(8, -16), textcoords="offset points", fontsize=9.5, zorder=8)
    ax_full.set(xlim=(-ARENA_RADIUS - 50, ARENA_RADIUS + 50),
                ylim=(-ARENA_RADIUS - 50, ARENA_RADIUS + 50),
                xlabel="$x$ (m)", ylabel="$y$ (m)")
    ax_full.set_title("全场位置", loc="left", fontsize=13, fontweight="bold", pad=10)

    # Zoom: certified bound and the two good lobes.
    draw_arena(ax_zoom)
    mesh = ax_zoom.contourf(zoom_xs, zoom_ys, np.ma.masked_invalid(zoom),
                            levels=LEVELS, colors=COLORS, zorder=1, extend="max")
    lines = ax_zoom.contour(zoom_xs, zoom_ys, np.ma.masked_invalid(zoom),
                            levels=(20, 40, 80), colors=("#0b4f4a", "#2d6e62", "#64a394"),
                            linewidths=(0.7, 0.8, 0.9), zorder=3)
    ax_zoom.clabel(lines, levels=(20, 40, 80), fmt="%d", fontsize=8.5, inline=True)
    draw_first_wedge(ax_zoom, track, alpha=0.85)
    for x in (-450.0, 450.0):
        ax_zoom.scatter(x, 750, s=62, fc="#ffffff", ec=INK, lw=1.5, zorder=7)
        ax_zoom.plot((x, 0), (750, 750), color=INK, lw=1.1, ls=(0, (3, 3)), zorder=6)
    ax_zoom.scatter(0, 750, s=34, fc="#f6dca5", ec="#bd7f28", lw=1.1, zorder=7)
    ax_zoom.annotate("$q$", (450, 750), xytext=(9, 6), textcoords="offset points", fontsize=12, zorder=8)
    ax_zoom.annotate("$q$", (-450, 750), xytext=(-20, 6), textcoords="offset points", fontsize=12, zorder=8)
    ax_zoom.annotate("示例目标", (0, 750), xytext=(-12, 12), textcoords="offset points",
                     fontsize=9, color=MUTED, ha="right", zorder=8)
    good_zoom = np.ma.masked_invalid(np.where(np.isfinite(zoom), (zoom < LIMIT).astype(float), np.nan))
    ax_zoom.contourf(zoom_xs, zoom_ys, good_zoom, levels=(0.5, 1.5), colors=("#2f8f7f",), alpha=0.30, zorder=2)
    ax_zoom.contour(zoom_xs, zoom_ys, good_zoom, levels=(0.5,), colors=("#0b4f4a",), linewidths=1.2, zorder=4)
    ax_zoom.contour(zoom_xs, zoom_ys, np.ma.masked_invalid(zoom), levels=(160,),
                    colors=("#b33b35",), linewidths=2.4, zorder=9)
    ax_zoom.text(0.02, 0.97, "160 m 等值线", transform=ax_zoom.transAxes, va="top",
                 color="#b33b35", fontsize=10, fontweight="bold", zorder=8)
    ax_zoom.text(0.02, 0.90, "好区 = 红线外侧的两瓣", transform=ax_zoom.transAxes, va="top",
                 color=MUTED, fontsize=9.5, zorder=8)
    ax_zoom.set(xlim=(-750, 750), ylim=(350, 1050), xlabel="$x$ (m)", ylabel="$y$ (m)")
    ax_zoom.set_title("好区放大", loc="left", fontsize=13, fontweight="bold", pad=10)
    colorbar = figure.colorbar(mesh, ax=ax_zoom, orientation="vertical", pad=0.018, fraction=0.045)
    colorbar.set_label("二测后外接圆半径上界 (m)", color=MUTED, fontsize=9.5)
    colorbar.ax.tick_params(labelsize=8.5, length=0)

    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [
        Patch(fc="#3f9b8c", label="好区（上界 < 160 m）"),
        Patch(fc="#dfe4e3", label="非好区（上界 ≥ 160 m）"),
        Line2D([], [], color="#b33b35", lw=2.0, label="160 m 等值线"),
        Patch(fc="#f6dca5", ec="#bd7f28", label="首测楔形（±1°）"),
        Line2D([], [], color=INK, lw=1.1, ls=(0, (3, 3)), label="示例二测方向"),
    ]
    figure.legend(handles=handles, loc="lower center", ncol=5, frameon=False,
                  bbox_to_anchor=(0.5, 0.015), fontsize=9)

    figure.subplots_adjust(left=0.055, right=0.965, top=0.80, bottom=0.17)
    output = HERE / "question3-good-region.png"
    figure.savefig(output, dpi=220)
    print(output)


if __name__ == "__main__":
    main()
