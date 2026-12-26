#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot W16 memory-path comparison: bytes copied, CPU%, latency, throughput."""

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
    paths = data["paths"]
    label_map = {
        "cpu_pageable": "CPU\npageable",
        "cpu_pinned_stage": "CPU\npinned",
        "gpu_u8_pinned_stage": "GPU u8\npinned stage",
        "gpu_u8_host_reg": "GPU u8\nhostReg/fr",
        "gpu_u8_prereg_ring": "GPU u8\npre-reg ring",
    }
    labels = [label_map.get(p["name"], p["name"]) for p in paths]
    x = np.arange(len(paths))

    fig, axes = plt.subplots(2, 2, figsize=(11.4, 7.6), dpi=135)

    # Panel 1: Bytes moved per frame (CPU user-space vs PCIe vs implicit driver bounce)
    ax = axes[0, 0]
    cpu_mb = np.array([p["accounting"]["cpu_mb"] for p in paths])
    pcie_mb = np.array([p["accounting"]["pcie_mb"] for p in paths])
    bounce_mb = np.array([p["accounting"]["bounce_mb"] for p in paths])
    ax.bar(x, cpu_mb, width=0.56, color="#64748b", label="CPU user-space write/copy")
    ax.bar(x, pcie_mb, bottom=cpu_mb, width=0.56, color="#2563eb", label="PCIe H2D + D2H")
    ax.bar(x, bounce_mb, bottom=cpu_mb + pcie_mb, width=0.56, color="#ef4444", alpha=0.8,
           label="Driver pageable bounce (est.)")
    tot_mb = cpu_mb + pcie_mb + bounce_mb
    for xi, tm in zip(x, tot_mb):
        ax.text(xi, tm + 0.4, f"{tm:.1f}", ha="center", va="bottom", fontsize=8.0)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.0)
    ax.set_ylabel("MB / Frame (after JPEG decode)")
    ax.set_ylim(0, float(tot_mb.max()) * 1.25)
    ax.set_title("Data Movement per Frame (640x480)", fontsize=10.0)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="upper right", fontsize=7.6)

    # Panel 2: Process CPU% (1 core = 100%)
    ax = axes[0, 1]
    cpus = np.array([p["cpu_pct_one_core"] for p in paths])
    bars = ax.bar(x, cpus, width=0.56, color=["#94a3b8", "#f59e0b", "#06b6d4", "#a855f7", "#16a34a"][:len(paths)])
    for b, v in zip(bars, cpus):
        ax.text(b.get_x() + b.get_width() / 2, v + 2.0, f"{v:.1f}%", ha="center", va="bottom", fontsize=8.0)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.0)
    ax.set_ylabel("Process CPU % (100% = 1 core)")
    ax.set_ylim(0, max(115.0, float(cpus.max()) * 1.22))
    ax.set_title("Measured Process CPU Utilization (rusage)", fontsize=10.0)
    ax.grid(axis="y", alpha=0.25)

    # Panel 3: Per-frame latency P50 & P99
    ax = axes[1, 0]
    p50s = np.array([p["latency_ms"]["p50_ms"] for p in paths])
    p99s = np.array([p["latency_ms"]["p99_ms"] for p in paths])
    ax.bar(x - 0.16, p50s, width=0.32, color="#2563eb", label="P50 (ms)")
    ax.bar(x + 0.16, p99s, width=0.32, color="#dc2626", label="P99 (ms)")
    for xi, v50, v99 in zip(x, p50s, p99s):
        ax.text(xi - 0.16, v50 + 0.08, f"{v50:.2f}", ha="center", va="bottom", fontsize=7.0)
        ax.text(xi + 0.16, v99 + 0.08, f"{v99:.2f}", ha="center", va="bottom", fontsize=7.0)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.0)
    ax.set_ylabel("Latency (ms)")
    ax.set_ylim(0, float(p99s.max()) * 1.25)
    ax.set_title(f"End-to-End Post-Decode Latency (N={paths[0]['iterations']}/path)", fontsize=10.0)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="upper right", fontsize=8.0)

    # Panel 4: Sustained single-thread FPS
    ax = axes[1, 1]
    fps = np.array([p["fps"] for p in paths])
    bars = ax.bar(x, fps, width=0.56, color=["#94a3b8", "#f59e0b", "#06b6d4", "#a855f7", "#16a34a"][:len(paths)])
    for b, v in zip(bars, fps):
        ax.text(b.get_x() + b.get_width() / 2, v + 12.0, f"{v:.0f}", ha="center", va="bottom", fontsize=8.2)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.0)
    ax.set_ylabel("Sustained FPS (1-thread sync)")
    ax.set_ylim(0, float(fps.max()) * 1.22)
    ax.set_title("Sustained Throughput (RTX 5060, YOLOv8n FP16)", fontsize=10.0)
    ax.grid(axis="y", alpha=0.25)

    fig.tight_layout()
    os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f"[SAVED] {args.out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
