"""Render the explicit candidate regions and the analytic two-point witness."""

import json
from decimal import ROUND_CEILING, Decimal
from fractions import Fraction
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Rectangle

HERE = Path(__file__).resolve().parent
EPSILON = np.deg2rad(1)
SINE, COSINE, TANGENT = np.sin(EPSILON), np.cos(EPSILON), np.tan(EPSILON)
APERTURE_TANGENT = np.tan(2 * EPSILON)
INK, MUTED = "#182e38", "#54727d"
SOURCE, SOURCE_EDGE = "#f6dca5", "#bd7f28"
COLORS = ("#238278", "#68bbb0", "#a8d9d4", "#d7ebe9")

font_names = {font.name for font in font_manager.fontManager.ttflist}
chinese_font = next((
    name for name in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Microsoft YaHei", "PingFang SC", "SimHei")
    if name in font_names
), None)
if chinese_font is None:
    raise RuntimeError("Install a CJK font such as Noto Sans CJK to render the Chinese labels.")
plt.rcParams.update({
    "font.family": [chinese_font, "DejaVu Sans"],
    "axes.unicode_minus": False,
    "text.color": INK,
    "axes.labelcolor": INK,
    "axes.edgecolor": "#b7cad0",
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "grid.color": "#e2ebee",
    "axes.axisbelow": True,
    "savefig.facecolor": "white",
})


def draw_sector(ax, length: int):
    phi = np.linspace(-EPSILON, EPSILON, 361)
    arc_x, arc_y = np.sin(phi), np.cos(phi)
    x = np.r_[length * arc_x, 5 * arc_x[::-1]]
    y = np.r_[length * arc_y, 5 * arc_y[::-1]]
    ax.fill(x, y, color=SOURCE, ec=SOURCE_EDGE, lw=1.15, zorder=3)


def style_axes(ax):
    ax.grid(lw=0.65)
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(length=0, labelsize=9)
    ax.set_aspect("equal")


def candidate_regions(cases):
    figure, axes = plt.subplots(1, 3, figsize=(12.3, 5.9), sharex=True, sharey=True)
    figure.subplots_adjust(left=0.068, bottom=0.23, right=0.98, top=0.80, wspace=0.13)
    figure.text(0.066, 0.94, "第二测点候选域", fontsize=23, fontweight="bold")
    figure.text(
        0.068, 0.875, "首测点在原点，示向沿 +y，单次方位误差 ±1°。色带按解析半径上界分级。",
        fontsize=11, color=MUTED,
    )
    x, y = np.meshgrid(np.linspace(-1050, 1050, 1001), np.linspace(0, 1520, 801))
    lateral = np.abs(x)
    projection = y * COSINE - lateral * SINE
    near_distance = x**2 + y**2 + 25 - 10 * projection
    captions = {
        "near": "已知首测距离 ≤ 500 m",
        "core": "已知首测距离 ≤ 1000 m",
        "full": "完整首测可行域",
    }
    for ax, case in zip(axes, cases):
        length = case["prior_max_range_m"]
        end = min(length, 1000)
        endpoint_distance = x**2 + y**2 + end**2 - 2 * end * projection
        reception = np.maximum(near_distance, endpoint_distance) <= 1000**2
        ax.contourf(x, y, reception.astype(float), levels=[0.5, 1.5], colors=["#edf1f4"], zorder=0)

        width = length * SINE
        has_lateral_clearance = lateral > width + 5
        vertical_span = np.maximum(np.abs(y - 5 * COSINE), np.abs(length - y))
        slope = np.divide(vertical_span, lateral - width,
                          out=np.zeros_like(vertical_span), where=has_lateral_clearance)
        slope_span = np.where(
            slope <= TANGENT,
            2 * slope,
            (1 + slope**2) * APERTURE_TANGENT / (1 + slope * APERTURE_TANGENT),
        )
        height = (lateral + width) * slope_span + 2 * width * slope
        bound = np.hypot(width, height / 2)
        eligible = np.ma.masked_where(~(reception & has_lateral_clearance), bound)
        ax.contourf(x, y, eligible, levels=[0, 20, 40, 80, 160], colors=COLORS, zorder=1)
        ax.contour(x, y, reception.astype(float), levels=[0.5], colors=[MUTED],
                   linewidths=0.85, linestyles="dashed", zorder=2)
        draw_sector(ax, length)
        qx, qy = case["second_station_m"]
        ax.scatter(qx, qy, s=56, color=INK, edgecolor="white", linewidth=1.3, zorder=5)
        ax.annotate("$q$", (qx, qy), xytext=(8, 5), textcoords="offset points",
                    fontsize=11, zorder=6)
        style_axes(ax)
        ax.set_title(captions[case["case"]], loc="left", fontsize=13, fontweight="bold", pad=11)
        ax.set(xlim=(-1050, 1050), ylim=(-25, 1520), xlabel="$x$ (m)",
               xticks=[-1000, -500, 0, 500, 1000], yticks=[0, 500, 1000, 1500])
        upper = Decimal(case["worst_radius_upper_m"]).quantize(
            Decimal("0.000001"), rounding=ROUND_CEILING
        )
        ax.text(0.0, -0.26, f"示例  ({qx}, {qy}) m     最坏半径 ≤ {upper} m",
                transform=ax.transAxes, fontsize=9, color=MUTED, ha="left")
    axes[0].set_ylabel("$y$ (m)")
    keys = [
        *(Patch(facecolor=color, label=label) for color, label in zip(
            COLORS, ("≤ 20 m", "20–40 m", "40–80 m", "80–160 m")
        )),
        Patch(facecolor="#edf1f4", edgecolor=MUTED, linestyle="--", label="保证接收"),
        Patch(facecolor=SOURCE, edgecolor=SOURCE_EDGE, label="首测可行域"),
        Line2D([], [], ls="", marker="o", color=INK, label="数值验证测点"),
    ]
    figure.legend(handles=keys, ncol=7, loc="lower center", bbox_to_anchor=(0.5, 0.025),
                  frameon=False, fontsize=9.6, columnspacing=1.2, handlelength=1.35)
    figure.savefig(HERE / "question2-candidate-regions.png", dpi=220)
    plt.close(figure)


def point_pair_witness(case):
    length = case["prior_max_range_m"]
    qx, qy = case["second_station_m"]
    a = np.array([-length * SINE, length * COSINE])
    high = (a[1] - qy) / (qx - a[0])
    low = (high - APERTURE_TANGENT) / (1 + high * APERTURE_TANGENT)
    by = (qy + qx * low) / (1 + low * TANGENT)
    b = np.array([TANGENT * by, by])

    figure, (overview, detail) = plt.subplots(1, 2, figsize=(10.5, 6.65))
    figure.subplots_adjust(left=0.085, bottom=0.12, right=0.96, top=0.81, wspace=0.36)
    figure.text(0.081, 0.94, "同一读数容纳的边界点对", fontsize=23, fontweight="bold")
    figure.text(0.083, 0.88, f"完整首测可行域，第二测点 q = ({qx}, {qy}) m。",
                fontsize=11, color=MUTED)

    x = np.linspace(-100, qx, 500)
    for ax in (overview, detail):
        draw_sector(ax, length)
        ax.fill_between(x, qy + low * (qx - x), qy + high * (qx - x),
                        color="#7bbdb5", alpha=0.24, zorder=4)
        for slope in (low, high):
            ax.plot(x, qy + slope * (qx - x), color="#247f77", lw=1.3, zorder=5)
        ax.plot([a[0], b[0]], [a[1], b[1]], color=INK, lw=1.6, zorder=6)
        ax.scatter([a[0], b[0]], [a[1], b[1]], s=33, color=INK, ec="white", lw=0.7, zorder=7)
        style_axes(ax)
        ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)")
    overview.scatter(qx, qy, s=50, color=INK, ec="white", lw=0.9, zorder=7)
    overview.annotate("$q$", (qx, qy), xytext=(8, -3), textcoords="offset points", fontsize=12)
    overview.set(xlim=(-120, 670), ylim=(-40, 1580), title="两次观测的几何关系")

    midpoint = (a + b) / 2
    radius = np.linalg.norm(a - b) / 2
    detail.add_patch(Circle(midpoint, radius, fill=False, ls=(0, (3, 3)), lw=1.0, ec=MUTED))
    detail.annotate("$A$", a, xytext=(-12, 6), textcoords="offset points", fontsize=12)
    detail.annotate("$B$", b, xytext=(6, -11), textcoords="offset points", fontsize=12)
    detail.set(xlim=(-78, 78), ylim=(1370, 1530), title="边界点对与直径圆")
    detail.text(0.5, -0.24, f"半径至少为 $\\|A-B\\|/2$，数值约 {radius:.6f} m",
                transform=detail.transAxes, ha="center", fontsize=10, color=MUTED)
    figure.savefig(HERE / "question2-point-pair-witness.png", dpi=220)
    plt.close(figure)


def certified_station_box(case, report):
    length = case["prior_max_range_m"]
    box = report["second_station_box_m"]
    x0, x1 = (float(Fraction(value)) for value in box["x"])
    y0, y1 = (float(Fraction(value)) for value in box["y"])
    figure, (overview, detail) = plt.subplots(1, 2, figsize=(10.7, 6.0),
                                              gridspec_kw={"width_ratios": [1.4, 1]})
    figure.subplots_adjust(left=0.08, right=0.97, top=0.79, bottom=0.18, wspace=0.28)
    figure.text(0.078, 0.94, "连续第二测点的数值证书", fontsize=23, fontweight="bold")
    threshold = report["radius_threshold_m"]
    figure.text(0.079, 0.875, f"青色矩形内的每个测点都保证接收，并通过最坏定位半径 {threshold} m 的检验。",
                color=MUTED, fontsize=11)

    x, y = np.meshgrid(np.linspace(-1050, 1050, 601), np.linspace(0, 1050, 441))
    projection = y * COSINE - np.abs(x) * SINE
    near = x**2 + y**2 + 25 - 10 * projection
    far = x**2 + y**2 + 1000**2 - 2000 * projection
    receive = np.maximum(near, far) <= 1000**2
    overview.contourf(x, y, receive.astype(float), levels=[0.5, 1.5], colors=["#edf1f4"])
    overview.contour(x, y, receive.astype(float), levels=[0.5], colors=[MUTED],
                     linewidths=0.85, linestyles="dashed")
    draw_sector(overview, length)
    for left, label, shift in ((-x1, "镜像区域", (-56, 11)), (x0, "见右图", (11, 11))):
        overview.add_patch(Rectangle((left, y0), x1 - x0, y1 - y0,
                                     fc=COLORS[0], ec=INK, lw=1.2, zorder=4))
        overview.annotate(label, (left + (x1 - x0) / 2, y1), xytext=shift,
                          textcoords="offset points", fontsize=9, color=INK,
                          arrowprops={"arrowstyle": "-", "color": MUTED, "lw": 0.8})
    overview.set(xlim=(-1080, 1080), ylim=(-45, 1540), title="首测域与接收保证",
                 xticks=[-1000, -500, 0, 500, 1000], yticks=[0, 500, 1000, 1500])
    overview.legend(handles=[Patch(facecolor=SOURCE, edgecolor=SOURCE_EDGE, label="首测可行域"),
                             Patch(facecolor="#edf1f4", edgecolor=MUTED, label="保证接收")],
                    loc="lower center", bbox_to_anchor=(0.5, -0.30), frameon=False, ncol=2)

    detail.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#c1e4de", ec=COLORS[0], lw=1.65))
    area = (x1 - x0) * (y1 - y0)
    detail.text((x0 + x1) / 2, (y0 + y1) / 2, rf"${area:g}\,\mathrm{{m}}^2$",
                ha="center", va="center", fontsize=13)
    sx, sy = case["second_station_m"]
    detail.scatter(sx, sy, color=INK, s=40, ec="white", lw=0.8, zorder=4)
    detail.annotate("微米级点证书", (sx, sy), xytext=(-12, 11), textcoords="offset points",
                    ha="right", color=MUTED, fontsize=9)
    bound = Decimal(report["worst_radius_upper_m"]).quantize(Decimal("0.000001"), rounding=ROUND_CEILING)
    detail.text(0.5, -0.24, f"矩形内最坏定位半径 ≤ {bound} m",
                transform=detail.transAxes, ha="center", color=MUTED, fontsize=10)
    detail.set(xlim=(511, 561), ylim=(795, 845), title="右侧认证区域（放大）",
               xticks=[520, 530, 540, 550, 560], yticks=[805, 815, 825, 835, 845])
    for ax in (overview, detail):
        style_axes(ax)
        ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)")
    figure.savefig(HERE / "question2-station-boxes.png", dpi=220)
    plt.close(figure)


if __name__ == "__main__":
    results = json.loads((HERE / "question2-certificates.json").read_text(encoding="utf-8"))
    box_result = json.loads((HERE / "question2-station-box-certificate.json").read_text(encoding="utf-8"))
    full_case = next(case for case in results if case["case"] == "full")
    candidate_regions(results)
    point_pair_witness(full_case)
    certified_station_box(full_case, box_result)
