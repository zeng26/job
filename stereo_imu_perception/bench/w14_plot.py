#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot W14 stage-latency breakdown and end-to-end frame age across backends/queues."""

import argparse
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    configs = [
        ("trt_fp16_q2_old", "RTX 5060 TRT FP16\n(q=2, DROP_OLDEST)"),
        ("onnx_cpu_q1_old", "ONNX CPU\n(q=1, DROP_OLDEST)"),
        ("onnx_cpu_q4_old", "ONNX CPU\n(q=4, DROP_OLDEST)"),
        ("onnx_cpu_q4_new", "ONNX CPU\n(q=4, DROP_NEWEST)"),
    ]

    summaries = []
    labels = []
    for tag, label in configs:
        jp = os.path.join(args.run_dir, f"{tag}_summary.json")
        if os.path.exists(jp):
            summaries.append((tag, json.load(open(jp, encoding="utf-8"))))
            labels.append(label)

    if not summaries:
        print("[ERROR] no summary JSONs found", file=sys.stderr)
        return 1

    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.9), dpi=135)

    # Panel 1: Stacked mean stage latencies + E2E P99 marker
    ax = axes[0]
    x = np.arange(len(summaries))
    stage_defs = [
        ("decode", "Decode", "#94a3b8"),
        ("queue_wait", "Queue wait", "#f59e0b"),
        ("preprocess", "Preprocess", "#38bdf8"),
        ("infer", "Infer (incl. H2D/D2H)", "#2563eb"),
        ("postprocess", "Postprocess (NMS)", "#16a34a"),
    ]
    bottom = np.zeros(len(summaries))
    for key, name, color in stage_defs:
        vals = np.array([s["stages"][key]["mean_ms"] for _, s in summaries])
        ax.bar(x, vals, bottom=bottom, width=0.58, color=color, label=name)
        bottom += vals

    p99s = np.array([s["stages"]["e2e_age"]["p99_ms"] for _, s in summaries])
    ax.scatter(x, p99s, color="#dc2626", marker="D", s=46, zorder=5, label="E2E Age P99")
    for xi, bm, p99 in zip(x, bottom, p99s):
        ax.text(xi, max(bm, p99) + 6.0, f"P99\n{p99:.1f}", ha="center", va="bottom",
                fontsize=7.6, color="#991b1b")
    max_age_ms = summaries[0][1]["max_age_ms"]
    ax.axhline(max_age_ms, color="#7c3aed", lw=1.2, ls="--", label=f"Freshness limit ({max_age_ms:.0f} ms)")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.0)
    ax.set_ylabel("Latency / Frame Age (ms)")
    ax.set_ylim(0, max(float(p99s.max()), max_age_ms) * 1.38)
    ax.set_title("Stage-by-Stage Mean Latency & E2E Age P99 (25 FPS)", fontsize=10.2)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="upper left", fontsize=7.6, ncol=2, framealpha=0.95)

    # Panel 2: E2E frame age timeline over capture time
    ax = axes[1]
    colors = {
        "trt_fp16_q2_old": "#16a34a",
        "onnx_cpu_q1_old": "#2563eb",
        "onnx_cpu_q4_old": "#dc2626",
        "onnx_cpu_q4_new": "#f59e0b",
    }
    short_names = {
        "trt_fp16_q2_old": "TRT FP16 q=2 old",
        "onnx_cpu_q1_old": "ONNX CPU q=1 old",
        "onnx_cpu_q4_old": "ONNX CPU q=4 old",
        "onnx_cpu_q4_new": "ONNX CPU q=4 new",
    }
    for tag, s in summaries:
        cp = os.path.join(args.run_dir, f"{tag}_frames.csv")
        ts, ages = [], []
        with open(cp, encoding="utf-8", newline="") as f:
            for r in csv.DictReader(f):
                if r["outcome"] in ("published_fresh", "expired_stale_output"):
                    ts.append(float(r["capture_rel_s"]))
                    ages.append(float(r["e2e_age_ms"]))
        ax.plot(ts, ages, color=colors[tag], lw=1.45, alpha=0.9,
                label=f"{short_names[tag]} (stale={s['counts'].get('expired_stale_output', 0)}/{s['stages']['e2e_age']['count']})")
    ax.axhline(max_age_ms, color="#7c3aed", lw=1.2, ls="--", label=f"Freshness limit ({max_age_ms:.0f} ms)")
    ax.set_xlabel("Capture Elapsed Time (s)")
    ax.set_ylabel("E2E Frame Age: publish - capture (ms)")
    ax.set_title("Frame Age Timeline: Queue Depth & Policy Impact", fontsize=10.2)
    ax.grid(alpha=0.25)
    ax.legend(loc="upper left", fontsize=7.8, framealpha=0.95)

    fig.tight_layout()
    os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f"[SAVED] {args.out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
