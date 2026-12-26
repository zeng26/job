#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot W15 CPU vs GPU CUDA preprocessing latency breakdown (incl. transfers)."""

import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary-json", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    data = json.load(open(args.summary_json, encoding="utf-8"))
    datasets = data["datasets"]

    fig, axes = plt.subplots(1, len(datasets), figsize=(4.6 * len(datasets), 4.8), dpi=135, sharey=True)
    if len(datasets) == 1:
        axes = [axes]

    stage_defs = [
        ("preproc", "CPU preproc / stage", "#94a3b8"),
        ("h2d", "H2D transfer", "#f59e0b"),
        ("kernel", "CUDA fused kernel", "#06b6d4"),
        ("exec", "TensorRT FP16 exec", "#2563eb"),
        ("d2h", "D2H transfer", "#8b5cf6"),
        ("postproc", "Postproc (NMS)", "#16a34a"),
    ]
    path_keys = ["cpu_pageable_def", "cpu_pinned_stream", "gpu_cuda_fused"]
    path_labels = ["CPU\npageable\n(def stream)", "CPU\npinned\n(custom stream)", "GPU CUDA\nfused u8\n(custom stream)"]

    ymax = 0.0
    for ds in datasets:
        for pk in path_keys:
            ymax = max(ymax, ds["paths"][pk]["total"]["p99_ms"])
    ymax = ymax * 1.28

    for ax, ds in zip(axes, datasets):
        x = np.arange(len(path_keys))
        bottom = np.zeros(len(path_keys))
        for skey, sname, color in stage_defs:
            vals = np.array([ds["paths"][pk][skey]["mean_ms"] for pk in path_keys])
            ax.bar(x, vals, bottom=bottom, width=0.58, color=color, label=sname)
            bottom += vals

        p50s = [ds["paths"][pk]["total"]["p50_ms"] for pk in path_keys]
        p99s = [ds["paths"][pk]["total"]["p99_ms"] for pk in path_keys]
        ax.scatter(x, p99s, color="#dc2626", marker="D", s=40, zorder=5, label="Total P99")
        for xi, p50, p99 in zip(x, p50s, p99s):
            ax.text(xi, max(p50, p99) + ymax * 0.025, f"P50 {p50:.2f}\nP99 {p99:.2f}",
                    ha="center", va="bottom", fontsize=7.4, color="#1e293b")
        w, h = ds["resolution"]
        pe = ds["pixel_error"]
        ax.set_title(
            f"{w}x{h} (scale={ds['scale']:.2f}, N={ds['frames']})\n"
            f"max diff={pe['max_lsb_255']:.2f} LSB | >1 LSB={pe['pct_gt_1lsb']:.3f}%",
            fontsize=9.4,
        )
        ax.set_xticks(x)
        ax.set_xticklabels(path_labels, fontsize=7.8)
        ax.set_ylim(0, ymax)
        ax.grid(axis="y", alpha=0.25)

    axes[0].set_ylabel("Latency incl. Transfer (ms)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 0.995),
               ncol=7, fontsize=7.5, frameon=True)
    fig.tight_layout(rect=[0, 0, 1, 0.90])
    os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f"[SAVED] {args.out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
