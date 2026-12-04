"""Integrate the time of a guaranteed optical search following two bearings."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ANGLE = np.deg2rad(1)
TANGENT = np.tan(ANGLE)
RANGE = 1500.0
MIN_RANGE = 1000.0
NEAR = 5.0
SPEED = 5.0
OPTICAL = 20.0


def quadrature(order):
    """Product rule for the first-reading posterior and second-bearing error."""
    angle, angle_weights = np.polynomial.legendre.leggauss(order)
    radial, radial_weights = np.polynomial.legendre.leggauss(2 * order)
    ranges, weights = [], []
    for low, high in ((NEAR, MIN_RANGE), (MIN_RANGE, RANGE)):
        radius = low + (radial + 1) * (high - low) / 2
        survival = (RANGE - np.maximum(radius, MIN_RANGE)) / (RANGE - MIN_RANGE)
        ranges.append(radius)
        weights.append(radial_weights * (high - low) / 2 * radius * survival)
    radius = np.concatenate(ranges)[:, None, None]
    direction = (angle * ANGLE)[None, :, None]
    error = (angle * ANGLE)[None, None, :]
    weights = np.concatenate(weights)[:, None, None] * angle_weights[None, :, None] * angle_weights[None, None, :]
    x, y, error = np.broadcast_arrays(radius * np.sin(direction), radius * np.cos(direction), error)
    return x.ravel(), y.ravel(), error.ravel(), weights.ravel() / weights.sum()


def reception_guarantee(x, y):
    projection = y * np.cos(ANGLE) - abs(x) * np.sin(ANGLE)
    norm_squared = x**2 + y**2
    near_squared = norm_squared + NEAR**2 - 2 * NEAR * projection
    far_squared = norm_squared + MIN_RANGE**2 - 2 * MIN_RANGE * projection
    return (y >= 0) & (np.maximum(near_squared, far_squared) <= MIN_RANGE**2)


def search_times(x, y, px, py, errors):
    """Elapsed seconds for each scenario after arrival at the second stop."""
    # The station is to the right. Slopes increase counterclockwise in the
    # coordinates (q_x - p_x, p_y - q_y) used here.
    angle = np.arctan2(py - y, x - px) + errors
    if np.any(abs(angle) + ANGLE >= np.pi / 2):
        raise ValueError("station is outside the bearing slope chart")
    low, high = np.tan(angle - ANGLE), np.tan(angle + ANGLE)
    bottom = np.maximum(NEAR * np.cos(ANGLE), (y + x * low) / (1 + abs(low) * TANGENT))
    denominator = 1 - abs(high) * TANGENT
    top = np.minimum(RANGE, np.divide(y + x * high, denominator,
                                      out=np.full_like(high, RANGE), where=denominator > 0))
    half_width = top * TANGENT
    height = np.maximum(0, top - bottom)

    # Each rectangle cell is fully inside the optical disk at its center.
    # The clearance also absorbs floating-point rounding at a cell corner.
    coverage_radius = OPTICAL - 0.001
    columns = np.maximum(1, np.ceil(2 * half_width / (np.sqrt(2) * coverage_radius))).astype(int)
    dx = 2 * half_width / columns
    max_cell_height = 2 * np.sqrt(coverage_radius**2 - (dx / 2)**2)
    rows = np.maximum(1, np.ceil(height / max_cell_height)).astype(int)
    dy = height / rows
    bottom_first = abs(y - bottom) <= abs(y - top)

    pending = np.ones(len(px), dtype=bool)
    last_x, last_y = np.full_like(px, x), np.full_like(py, y)
    elapsed = np.full_like(px, 5.0)
    for row in range(int(rows.max())):
        if not pending.any():
            break
        cy = np.where(bottom_first, bottom + (row + 0.5) * dy, top - (row + 0.5) * dy)
        for column in range(int(columns.max())):
            active = pending & (row < rows) & (column < columns)
            if not active.any():
                continue
            oriented_column = column if row % 2 else columns[active] - 1 - column
            cx = -half_width[active] + (oriented_column + 0.5) * dx[active]
            target_y = cy[active]
            elapsed[active] += np.hypot(cx - last_x[active], target_y - last_y[active]) / SPEED + 3
            last_x[active], last_y[active] = cx, target_y
            contact_distance = np.hypot(px[active] - cx, py[active] - target_y)
            found = contact_distance <= OPTICAL
            found_indices = np.flatnonzero(active)[found]
            elapsed[found_indices] += contact_distance[found] / SPEED + 2
            pending[found_indices] = False
    if pending.any():
        raise ArithmeticError("optical cells failed to cover a feasible posterior")
    return elapsed


def expected_time(x, y, samples):
    x = abs(x)
    if x < 100 or not reception_guarantee(x, y):
        raise ValueError("need |x| >= 100 m and a station in the guaranteed reception region")
    px, py, errors, weights = samples
    first_leg = np.hypot(x, y) / SPEED
    return float(first_leg + np.sum(weights * search_times(x, y, px, py, errors)))


def build_map(step, order):
    samples = quadrature(order)
    xs = np.arange(100.0, 901.0, step)
    ys = np.arange(0.0, 1001.0, step)
    grid = np.full((len(ys), len(xs)), np.nan)
    for row, y in enumerate(ys):
        for column in np.flatnonzero(reception_guarantee(xs, y)):
            grid[row, column] = expected_time(xs[column], y, samples)
    best_y, best_x = np.unravel_index(np.nanargmin(grid), grid.shape)
    best = (float(xs[best_x]), float(ys[best_y]))
    first_leg = np.where(np.isfinite(grid), np.hypot(xs[None, :], ys[:, None]) / SPEED, np.nan)
    checks = [best, (530.0, 815.0), (550.0, 835.0), (400.0, 400.0)]
    refined = quadrature(2 * order)
    diagnostics = [{"station_m": [x, y], "grid_order_seconds": expected_time(x, y, samples),
                    "double_order_seconds": expected_time(x, y, refined)} for x, y in dict.fromkeys(checks)]
    report = {
        "quadrature_order": order,
        "stations_evaluated_right_half": int(np.count_nonzero(np.isfinite(grid))),
        "x_m": xs.tolist(),
        "y_m": ys.tolist(),
        "expected_seconds": [[float(t) if np.isfinite(t) else None for t in row] for row in grid],
        "first_to_second_seconds": [[float(t) if np.isfinite(t) else None for t in row] for row in first_leg],
        "best_grid_station_m": list(best),
        "best_grid_expected_seconds": float(grid[best_y, best_x]),
        "best_grid_first_to_second_seconds": float(first_leg[best_y, best_x]),
        "best_grid_after_arrival_seconds": float(grid[best_y, best_x] - first_leg[best_y, best_x]),
        "quadrature_comparison": diagnostics,
    }
    return report, grid


def draw_map(report, grid, output):
    from question2_plot import COLORS, INK, MUTED, draw_sector, plt, style_axes

    xs, ys = np.array(report["x_m"]), np.array(report["y_m"])
    step = xs[1] - xs[0]
    x_edges = np.r_[xs - step / 2, xs[-1] + step / 2]
    y_edges = np.r_[ys - step / 2, ys[-1] + step / 2]
    grid_full = np.ma.masked_invalid(np.c_[grid[:, ::-1], np.full(len(ys), np.nan), grid])
    fig, ax = plt.subplots(figsize=(9.3, 7.0))
    fig.subplots_adjust(left=0.095, right=0.87, top=0.83, bottom=0.12)
    fig.text(0.093, 0.94, "第二测点与预期取食时间", fontsize=23, fontweight="bold")
    fig.text(0.094, 0.885, "完整首测可行域 · 位置先验按面积均匀 · 时间从首测读数结束起算",
             color=MUTED, fontsize=10.5)
    surface = ax.pcolormesh(np.r_[-x_edges[::-1], x_edges], y_edges, grid_full,
                            shading="flat", cmap="viridis_r")
    line_x, line_y = np.meshgrid(np.linspace(-1010, 1010, 601), np.linspace(0, 1010, 401))
    ax.contour(line_x, line_y, reception_guarantee(line_x, line_y).astype(float), levels=[0.5],
               colors=[MUTED], linestyles="dashed", linewidths=0.9)
    draw_sector(ax, RANGE)
    x, y = report["best_grid_station_m"]
    ax.scatter([-x, x], [y, y], color="#f5f8fa", edgecolor=INK, marker="D", s=57, lw=1.1, zorder=6)
    label = (f"格点最短  {report['best_grid_expected_seconds']:.1f} s\n"
             f"首测 → 次测  {report['best_grid_first_to_second_seconds']:.1f} s\n"
             f"到达 → 取食  {report['best_grid_after_arrival_seconds']:.1f} s")
    ax.annotate(label, (x, y), xytext=(28, -57), textcoords="offset points", color=INK, fontsize=9.6,
                bbox={"facecolor": "white", "edgecolor": COLORS[1], "pad": 4},
                arrowprops={"arrowstyle": "-", "color": MUTED})
    ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)", xlim=(-1040, 1040), ylim=(-40, 1070))
    style_axes(ax)
    legend = fig.colorbar(surface, ax=ax, pad=0.035, fraction=0.055, shrink=0.85)
    legend.set_label("条件期望时间 (s)")
    fig.text(0.094, 0.048, "总时间包含从首测点走到第二测点。积分覆盖 5–1500 m 的首测距离。",
             color=MUTED, fontsize=9.3)
    fig.savefig(output, dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=float, default=25.0, help="Map grid interval in metres.")
    parser.add_argument("--order", type=int, default=24, help="Gauss-Legendre order of the angle integrals.")
    parser.add_argument("--output-dir", type=Path, default=HERE)
    arguments = parser.parse_args()
    if not 0 < arguments.step <= 100 or arguments.order < 2:
        parser.error("need 0 < step <= 100 and order >= 2")
    report, grid = build_map(arguments.step, arguments.order)
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    (arguments.output_dir / "question2-expected-time.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8",
    )
    draw_map(report, grid, arguments.output_dir / "question2-expected-time.png")
    grid_fields = ("x_m", "y_m", "expected_seconds", "first_to_second_seconds")
    print(json.dumps({key: value for key, value in report.items() if key not in grid_fields}, indent=2))


if __name__ == "__main__":
    main()
