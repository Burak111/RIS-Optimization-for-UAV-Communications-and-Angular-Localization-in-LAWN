"""Combined boxplots of the UAV tracking errors (Figs. 10 and 11 of the paper).

Run simulations/fig08_11_uav_tracking.m first; it writes
results/uav_tracking_errors.mat. Then:

    python simulations/plot_boxplots_combined.py

Figures are written to results/Delta_BoxPlot.png and results/Angular_BoxPlot.png.
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.io import loadmat

RESULTS = Path(__file__).resolve().parent.parent / "results"
COLORS = ["purple", "darkolivegreen", "darkblue"]
LABELS = ["Simple", "Kalman Aided", "ESC Aided"]
NUM_INTERVALS = 6  # 30 s flight split into six 5 s segments

plt.rcParams["font.size"] = 19


def interval_slices(t, num_intervals):
    """Same segmentation as plot_tracking_boxplots.m."""
    duration = t[-1] / num_intervals
    slices, prev_end = [], None
    for i in range(num_intervals):
        start = int(np.argmin(np.abs(t - i * duration)))
        end = int(np.argmin(np.abs(t - (i + 1) * duration)))
        if prev_end is not None:
            start = prev_end + 1
        slices.append(slice(start, end + 1))
        prev_end = end
    labels = [f"{i * duration:.0f}-{(i + 1) * duration:.0f}s" for i in range(num_intervals)]
    return slices, labels


def draw(ax, errors, slices, positions, width):
    boxes = []
    for k, err in enumerate(errors):
        data = [err[:, s].ravel() for s in slices]
        bp = ax.boxplot(data, positions=positions + (k - 1) * width, widths=width,
                        patch_artist=True, notch=True, manage_ticks=False,
                        boxprops=dict(facecolor=COLORS[k], edgecolor="black", linewidth=1.5),
                        medianprops=dict(color="orange", linewidth=2.5),
                        whiskerprops=dict(color="black", linewidth=2),
                        capprops=dict(color="black", linewidth=2),
                        flierprops=dict(marker="o", markersize=5, alpha=0.7,
                                        markerfacecolor="none", markeredgecolor=COLORS[k]))
        boxes.append(bp["boxes"][0])
    ax.grid(axis="y", linestyle=":", alpha=0.6)
    return boxes


def combined_figure(d, top, bottom, ylabel, out_name):
    t = np.ravel(d["common_time"])
    slices, labels = interval_slices(t, NUM_INTERVALS)
    positions = np.arange(NUM_INTERVALS) * 4.0

    def abs_errors(name):
        gt = np.atleast_2d(d[f"{name}_gt"])
        return [np.abs(np.atleast_2d(d[f"{name}{k}"]) - gt) for k in (1, 2, 3)]

    fig, axes = plt.subplots(2, 1, figsize=(14, 10), sharex=True)
    boxes = draw(axes[0], abs_errors(top), slices, positions, 0.8)
    draw(axes[1], abs_errors(bottom), slices, positions, 0.8)
    axes[1].set_xticks(positions)
    axes[1].set_xticklabels(labels, fontsize=18)
    fig.text(0.02, 0.5, ylabel, va="center", rotation="vertical", fontsize=20)
    fig.text(0.5, 0.02, "Seconds", ha="center", fontsize=20)
    axes[0].legend(boxes, LABELS, loc="upper right", frameon=True)
    plt.tight_layout(rect=[0.04, 0.04, 1, 1])
    out = RESULTS / out_name
    fig.savefig(out, dpi=300)
    print(f"Saved: {out}")


def main():
    mat = RESULTS / "uav_tracking_errors.mat"
    if not mat.exists():
        raise SystemExit(f"{mat} not found. Run simulations/fig08_11_uav_tracking.m first.")
    raw = loadmat(mat)
    # Short aliases: <quantity><method index>, <quantity>_gt
    d = {"common_time": raw["common_time"]}
    for q, src in (("dx", "mc_dx"), ("dy", "mc_dy"), ("elev", "mc_elev"), ("azim", "mc_azim")):
        suffix = "_unwrapped" if q in ("dx", "dy") else ""
        for k in ("1", "2", "3", "_gt"):
            d[f"{q}{k}"] = raw[f"{src}{k}{suffix}"]

    combined_figure(d, "dx", "dy", r"$\Delta$ Absolute Error (degrees)", "Delta_BoxPlot.png")
    combined_figure(d, "elev", "azim", "Angular Absolute Error (degrees)", "Angular_BoxPlot.png")


if __name__ == "__main__":
    main()
