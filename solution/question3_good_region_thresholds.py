"""Compare the certified Q3 second-survey good region for R = 20..320 m."""

from __future__ import annotations

import numpy as np

from question2_plot import INK, MUTED, plt, style_axes
from question3_good_region import bound_grid, draw_first_wedge, first_track

THRESHOLDS = (20.0, 40.0, 80.0, 160.0, 320.0)
GOOD = "#2f8f7f"
GOOD_EDGE = "#0b4f4a"


def main() -> None:
    track = first_track()
    xs = np.arange(-700.0, 700.0 + 1.0, 5.0)
    ys = np.arange(450.0, 1050.0 + 1.0, 5.0)
    bounds = bound_grid(track, xs, ys)
    cell_area_ha = 5.0 * 5.0 / 10_000.0
    finite = np.isfinite(bounds)

    figure, axes = plt.subplots(1, len(THRESHOLDS), figsize=(17.6, 4.9), sharex=True, sharey=True)
    figure.subplots_adjust(left=0.045, right=0.992, top=0.77, bottom=0.24, wspace=0.07)
    figure.text(0.045, 0.93, "第三问二测好区随门槛 $R$ 的变化", color=INK, fontsize=22, fontweight="bold")
    figure.text(
        0.047, 0.855,
        "首测在原点、示向 +y，方位误差 ±1°；色块为二测后保证上界 $<R$ 的站位。"
        "$R$ 增大时好区单调扩大，外缘受 1000 m 接收条件限制，基本停在 $|x|$ ≈ 630 m。",
        color=MUTED, fontsize=10.5,
    )

    for ax, threshold in zip(axes, THRESHOLDS):
        ax.set_facecolor("#f6f8f7")
        good = finite & (bounds < threshold)
        area_ha = good.sum() * cell_area_ha
        if good.any():
            mask = np.ma.masked_invalid(np.where(finite, good.astype(float), np.nan))
            ax.contourf(xs, ys, mask, levels=(0.5, 1.5), colors=(GOOD,), zorder=2)
            ax.contour(xs, ys, mask, levels=(0.5,), colors=(GOOD_EDGE,), linewidths=1.2, zorder=3)
        draw_first_wedge(ax, track, alpha=0.9)
        style_axes(ax)
        ax.set(xlim=(-700, 700), ylim=(450, 1050))
        ax.set_title(f"$R$ = {threshold:.0f} m", loc="left", fontsize=13.5, fontweight="bold", pad=9)
        if good.any():
            ax.text(0.0, -0.20, f"好区面积 ≈ {area_ha:.1f} 公顷", transform=ax.transAxes,
                    color=MUTED, fontsize=9.5, ha="left")
        else:
            ax.text(0.63, 0.60, "无好区", transform=ax.transAxes, ha="center", va="center",
                    color="#b33b35", fontsize=12, fontweight="bold", zorder=8,
                    bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.88, "pad": 2})
            ax.text(0.63, 0.50, "全域最小上界 ≈ 66 m", transform=ax.transAxes, ha="center",
                    va="center", color=MUTED, fontsize=9.5, zorder=8,
                    bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.88, "pad": 2})
            ax.text(0.0, -0.20, "好区面积 0", transform=ax.transAxes,
                    color=MUTED, fontsize=9.5, ha="left")

    axes[0].set_ylabel("$y$ (m)")
    for ax in axes:
        ax.set_xlabel("$x$ (m)")
        ax.set_xticks((-600, -300, 0, 300, 600))
        ax.set_yticks((500, 700, 900))

    handles = [
        plt.Rectangle((0, 0), 1, 1, fc=GOOD, ec=GOOD_EDGE, lw=1.2, label="好区（保证上界 < $R$）"),
        plt.Rectangle((0, 0), 1, 1, fc="#f6dca5", ec="#bd7f28", lw=1.0, label="首测楔形（±1°）"),
    ]
    figure.legend(handles=handles, loc="lower center", ncol=2, frameon=False,
                  bbox_to_anchor=(0.5, 0.02), fontsize=10)
    figure.text(0.047, 0.145, "网格 5 m，面积按格点近似；20 m、40 m 门槛下全域没有满足保证上界的二测站。",
                color=MUTED, fontsize=9)
    output = "question3-good-region-thresholds.png"
    figure.savefig(output, dpi=220)
    print(output)
    for threshold in THRESHOLDS:
        print(f"R={threshold:.0f}: {int((finite & (bounds < threshold)).sum())} cells, "
              f"{((finite & (bounds < threshold)).sum() * cell_area_ha):.1f} ha")


if __name__ == "__main__":
    main()
