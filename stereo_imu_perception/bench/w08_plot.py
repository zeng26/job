#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot W08 cross-clock mapping residuals: fixed offset vs linear fit + RTT filter."""

import argparse
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples-csv", required=True)
    ap.add_argument("--summary-json", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    summary = json.load(open(args.summary_json, encoding="utf-8"))
    rows = []
    with open(args.samples_csv, encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            rows.append({
                "segment": r["segment"],
                "gen": int(r["generation"]),
                "host_tx_ns": int(r["host_tx_ns"]),
                "rtt_ms": float(r["rtt_us"]) / 1000.0,
                "status": r["status"],
                "injected": r["injected"],
                "has_pred": int(r["has_pred"]),
                "res_fixed_ms": float(r["res_fixed_ms"]),
                "res_linear_ms": float(r["res_linear_ms"]),
            })

    if not rows:
        print("[ERROR] empty samples CSV", file=sys.stderr)
        return 1

    t0_ns = rows[0]["host_tx_ns"]
    for r in rows:
        r["t_s"] = (r["host_tx_ns"] - t0_ns) / 1.0e9

    if summary.get("mode") == "replay_csv":
        fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.6), dpi=135)
        ax = axes[0]
        test_acc = [r for r in rows if r["segment"] == "test" and r["has_pred"] and r["status"] == "accepted"]
        test_rej = [r for r in rows if r["segment"] == "test" and r["has_pred"] and r["status"] != "accepted"]
        ax.plot([r["t_s"] for r in test_acc], [r["res_fixed_ms"] for r in test_acc],
                color="#dc2626", lw=1.5, label="Fixed offset residual (median of train)")
        ax.plot([r["t_s"] for r in test_acc], [r["res_linear_ms"] for r in test_acc],
                color="#2563eb", lw=1.3, label="Linear fit residual (a*board + b)")
        if test_rej:
            ax.scatter([r["t_s"] for r in test_rej], [r["res_linear_ms"] for r in test_rej],
                       color="#f59e0b", marker="x", s=24, zorder=4, label=f"Rejected RTT outliers ({len(test_rej)})")
        ax.axhline(0.0, color="#64748b", lw=0.8, ls="--")
        e1f = summary["heldout_errors"]["gen1_fixed"]
        e1l = summary["heldout_errors"]["gen1_linear"]
        m1 = summary["models"]["gen1"]
        ax.set_title(
            f"Live Cross-Clock Held-Out Test (Host vs i.MX6ULL CLOCK_MONOTONIC | "
            f"fit drift={m1['drift_ppm']:+.2f} ppm, inliers={m1['inlier_count']}/{m1['samples_in_window']})",
            fontsize=10.0,
        )
        ax.set_ylabel("Residual (ms)")
        ax.set_xlabel("Host Elapsed Time (s)")
        ax.set_ylim(-0.9, 9.8)
        ax.grid(alpha=0.25)
        ax.legend(loc="upper left", fontsize=8.3)
        ax.text(
            0.015, 0.56,
            f"Accepted N={e1l['count']}\n"
            f"Fixed  P99={e1f['p99_ms']:.3f} ms | Max={e1f['max_ms']:.3f} ms\n"
            f"Linear P99={e1l['p99_ms']:.3f} ms | Max={e1l['max_ms']:.3f} ms",
            transform=ax.transAxes, ha="left", va="center", fontsize=8.3,
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8fafc", edgecolor="#cbd5e1"),
        )

        ax = axes[1]
        acc = [r for r in rows if r["status"] == "accepted"]
        r_max = [r for r in rows if r["status"] == "rtt_exceeds_max"]
        r_spk = [r for r in rows if r["status"] == "rtt_outlier_spike"]
        r_res = [r for r in rows if r["status"] == "residual_outlier"]
        ax.scatter([r["t_s"] for r in acc], [r["rtt_ms"] for r in acc],
                   s=10, color="#2563eb", alpha=0.65, label=f"Accepted ({len(acc)})")
        if r_spk:
            ax.scatter([r["t_s"] for r in r_spk], [r["rtt_ms"] for r in r_spk],
                       s=24, color="#f59e0b", marker="^", label=f"MAD RTT spike ({len(r_spk)})")
        if r_res:
            ax.scatter([r["t_s"] for r in r_res], [r["rtt_ms"] for r in r_res],
                       s=28, color="#a855f7", marker="D", label=f"Residual outlier ({len(r_res)})")
        if r_max:
            ax.scatter([r["t_s"] for r in r_max], [r["rtt_ms"] for r in r_max],
                       s=24, color="#dc2626", marker="x", label=f"RTT > max cap ({len(r_max)})")
        thr_ms = m1["rtt_threshold_us"] / 1000.0
        ax.axhline(thr_ms, color="#f59e0b", lw=1.0, ls="--", label=f"Adaptive threshold ({thr_ms:.2f} ms)")
        ax.set_yscale("log")
        ax.set_ylim(0.32, 1.85)
        ax.set_title("Live Ethernet UDP Round-Trip Time (RTT) & Outlier Filtering", fontsize=10.0)
        ax.set_ylabel("RTT (ms, log scale)")
        ax.set_xlabel("Host Elapsed Time (s)")
        ax.grid(alpha=0.25, which="both")
        ax.legend(loc="upper right", fontsize=8.0, ncol=3, framealpha=0.95)

        fig.tight_layout()
        os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
        fig.savefig(args.out_png)
        plt.close(fig)
        print(f"[SAVED] {args.out_png}")
        return 0

    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.6), dpi=135)

    # Panel 1: Gen 1 independent held-out test segment residuals
    ax = axes[0]
    g1_test = [r for r in rows if r["segment"] == "gen1_test" and r["has_pred"] and r["status"] == "accepted"]
    g1_test_all = [r for r in rows if r["segment"] == "gen1_test" and r["has_pred"]]
    g1_rej = [r for r in g1_test_all if r["status"] != "accepted"]
    ax.plot([r["t_s"] for r in g1_test], [r["res_fixed_ms"] for r in g1_test],
            color="#dc2626", lw=1.6, label="Fixed offset residual (median of train)")
    ax.plot([r["t_s"] for r in g1_test], [r["res_linear_ms"] for r in g1_test],
            color="#2563eb", lw=1.4, label="Linear fit residual (a*mcu + b)")
    if g1_rej:
        ax.scatter([r["t_s"] for r in g1_rej], [r["res_linear_ms"] for r in g1_rej],
                   color="#f59e0b", marker="x", s=26, zorder=4, label=f"Rejected RTT outliers ({len(g1_rej)})")
    ax.axhline(0.0, color="#64748b", lw=0.8, ls="--")
    e1f = summary["heldout_errors"]["gen1_fixed"]
    e1l = summary["heldout_errors"]["gen1_linear"]
    m1 = summary["models"]["gen1"]
    ax.set_title(
        f"Gen 1 Held-Out Test Residuals (model frozen after 120 s train | "
        f"fit drift={m1['drift_ppm']:+.2f} ppm, true={summary['drift1_injected_ppm']:+.2f} ppm)",
        fontsize=10.2,
    )
    ax.set_ylabel("Residual (ms)")
    ax.set_xlabel("Host Elapsed Time (s)")
    ax.set_ylim(-12.5, 16.5)
    ax.grid(alpha=0.25)
    ax.legend(loc="upper left", fontsize=8.3)
    ax.text(
        0.54, 0.96,
        f"Accepted N={e1l['count']}\n"
        f"Fixed  P99={e1f['p99_ms']:.3f} ms | Max={e1f['max_ms']:.3f} ms\n"
        f"Linear P99={e1l['p99_ms']:.3f} ms | Max={e1l['max_ms']:.3f} ms",
        transform=ax.transAxes, ha="center", va="top", fontsize=8.2,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8fafc", edgecolor="#cbd5e1"),
    )

    # Panel 2: Gen 2 post-reset held-out test segment residuals
    ax = axes[1]
    g2_test = [r for r in rows if r["segment"] == "gen2_test" and r["has_pred"] and r["status"] == "accepted"]
    g2_train = [r for r in rows if r["segment"] == "gen2_train" and r["has_pred"] and r["status"] == "accepted"]
    if g2_train:
        t_reset = g2_train[0]["t_s"]
        ax.axvline(t_reset, color="#7c3aed", lw=1.2, ls="--", label="MCU reset (gen 1 -> 2)")
        ax.plot([r["t_s"] for r in g2_train], [r["res_linear_ms"] for r in g2_train],
                color="#60a5fa", lw=1.6, ls=":", label="Gen 2 refit train (linear)")
    ax.plot([r["t_s"] for r in g2_test], [r["res_fixed_ms"] for r in g2_test],
            color="#dc2626", lw=1.6, label="Fixed offset residual (post-reset)")
    ax.plot([r["t_s"] for r in g2_test], [r["res_linear_ms"] for r in g2_test],
            color="#16a34a", lw=1.4, label="Linear fit residual (post-reset)")
    ax.axhline(0.0, color="#64748b", lw=0.8, ls="--")
    e2f = summary["heldout_errors"]["gen2_fixed"]
    e2l = summary["heldout_errors"]["gen2_linear"]
    m2 = summary["models"]["gen2"]
    ax.set_title(
        f"Gen 2 Post-Reset Recovery & Held-Out Test "
        f"(fit drift={m2['drift_ppm']:+.2f} ppm, true={summary['drift2_injected_ppm']:+.2f} ppm)",
        fontsize=10.2,
    )
    ax.set_ylabel("Residual (ms)")
    ax.set_xlabel("Host Elapsed Time (s)")
    ax.grid(alpha=0.25)
    ax.legend(loc="lower left", fontsize=8.3)
    ax.text(
        0.99, 0.94,
        f"Accepted N={e2l['count']}\n"
        f"Fixed  P99={e2f['p99_ms']:.3f} ms | Max={e2f['max_ms']:.3f} ms\n"
        f"Linear P99={e2l['p99_ms']:.3f} ms | Max={e2l['max_ms']:.3f} ms",
        transform=ax.transAxes, ha="right", va="top", fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8fafc", edgecolor="#cbd5e1"),
    )

    # Panel 3: RTT outlier filtering across full timeline
    ax = axes[2]
    acc = [r for r in rows if r["status"] == "accepted"]
    r_max = [r for r in rows if r["status"] == "rtt_exceeds_max"]
    r_spk = [r for r in rows if r["status"] == "rtt_outlier_spike"]
    r_res = [r for r in rows if r["status"] == "residual_outlier"]
    ax.scatter([r["t_s"] for r in acc], [r["rtt_ms"] for r in acc],
               s=8, color="#2563eb", alpha=0.6, label=f"Accepted ({len(acc)})")
    if r_spk:
        ax.scatter([r["t_s"] for r in r_spk], [r["rtt_ms"] for r in r_spk],
                   s=22, color="#f59e0b", marker="^", label=f"MAD RTT spike ({len(r_spk)})")
    if r_res:
        ax.scatter([r["t_s"] for r in r_res], [r["rtt_ms"] for r in r_res],
                   s=28, color="#a855f7", marker="D", label=f"Residual outlier ({len(r_res)})")
    if r_max:
        ax.scatter([r["t_s"] for r in r_max], [r["rtt_ms"] for r in r_max],
                   s=24, color="#dc2626", marker="x", label=f"RTT > max cap ({len(r_max)})")
    thr_ms = m1["rtt_threshold_us"] / 1000.0
    ax.axhline(thr_ms, color="#f59e0b", lw=1.0, ls="--", label=f"Gen 1 adaptive threshold ({thr_ms:.2f} ms)")
    ax.axhline(5.0, color="#dc2626", lw=0.9, ls=":", label="Hard max RTT cap (5.00 ms)")
    ax.set_yscale("log")
    ax.set_ylim(0.35, 160.0)
    ax.set_title("Round-Trip Time (RTT) & Outlier Rejection (Simulated Trace)", fontsize=10.2)
    ax.set_ylabel("RTT (ms, log scale)")
    ax.set_xlabel("Host Elapsed Time (s)")
    ax.grid(alpha=0.25, which="both")
    ax.legend(loc="upper center", fontsize=8.0, ncol=3, framealpha=0.95)

    fig.tight_layout()
    os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f"[SAVED] {args.out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
