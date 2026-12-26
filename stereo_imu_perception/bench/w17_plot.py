#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W17 communication stress summary aggregator & 4-panel comparison plotter."""

import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base-dir", required=True)
    ap.add_argument("--cases", required=True, help="Comma-separated case names in display order")
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    case_ids = [c.strip() for c in args.cases.split(",") if c.strip()]
    records = []
    for cid in case_ids:
        cdir = os.path.join(args.base_dir, cid)
        sub = json.load(open(os.path.join(cdir, "sub_summary.json")))
        pub = json.load(open(os.path.join(cdir, "pub_summary.json")))
        total_cpu_pct = round(pub["cpu_pct"] + sub["cpu_pct"], 2)
        records.append({
            "case_id": cid,
            "rmw": "cyclonedds" if cid.startswith("cyc_") else "fastrtps",
            "transport": sub["transport"],
            "reliability": sub["reliability"],
            "depth": sub["depth"],
            "stall_ms": sub["stall_ms"],
            "stalls_injected": sub["stalls_injected"],
            "sent": pub["sent_frames"],
            "rx": sub["rx_frames"],
            "dropped": sub["dropped_frames"],
            "arrival_rate_pct": round(sub["arrival_rate"] * 100.0, 2),
            "expired_count": sub["expired_count"],
            "expired_rate_of_rx_pct": round(sub["expired_rate_of_rx"] * 100.0, 2),
            "fresh_delivered": sub["fresh_delivered"],
            "effective_fresh_rate_pct": round(sub["effective_fresh_rate"] * 100.0, 2),
            "age_n": sub["age_n"],
            "age_p50_ms": round(sub["age_p50_ms"], 3),
            "age_p95_ms": round(sub["age_p95_ms"], 3),
            "age_p99_ms": round(sub["age_p99_ms"], 3),
            "age_max_ms": round(sub["age_max_ms"], 3),
            "pub_period_p99_ms": round(pub["pub_period_p99_ms"], 3),
            "pub_call_p99_ms": round(pub["pub_call_p99_ms"], 3),
            "pub_call_max_ms": round(pub["pub_call_max_ms"], 3),
            "pub_cpu_pct": round(pub["cpu_pct"], 2),
            "sub_cpu_pct": round(sub["cpu_pct"], 2),
            "total_cpu_pct": total_cpu_pct,
            "intra_zero_copy_pct": sub["intra_zero_copy_pct"],
            "dup_count": sub["dup_count"],
            "ooo_count": sub["ooo_count"],
        })

    with open(args.out_json, "w") as f:
        json.dump({"cases": records}, f, indent=2)

    # Filter stall cases for main visual comparison (clean baselines shown in Panel 4 / table).
    clean = [r for r in records if r["stall_ms"] == 0]
    stall = [r for r in records if r["stall_ms"] > 0]

    def short_label(cid):
        return (cid.replace("_stall", "")
                   .replace("_clean", "")
                   .replace("ipc_", "IPC\n")
                   .replace("intra_", "INTRA\n")
                   .replace("cyc_IPC\n", "CYC\n")
                   .replace("_d", " d="))

    plt.rcParams.update({"font.size": 8.6, "axes.grid": True, "grid.alpha": 0.28})
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 9.2), dpi=140)
    fig.suptitle(
        "W17 ROS 2 Communication Stress: QoS × Queue Depth × Transport (640x480 bgr8 @ 25 FPS, max_age=120 ms)",
        fontsize=12.0, fontweight="bold", y=0.98
    )

    # Panel 1: Stall cases — Arrival Rate vs Effective Fresh Rate
    ax = axes[0, 0]
    xs = np.arange(len(stall))
    w = 0.37
    arr_vals = [r["arrival_rate_pct"] for r in stall]
    fr_vals = [r["effective_fresh_rate_pct"] for r in stall]
    b1 = ax.bar(xs - w / 2, arr_vals, w, label="Arrival Rate (rx / sent)", color="#64748b")
    b2 = ax.bar(xs + w / 2, fr_vals, w, label="Effective Fresh Rate (<=120ms / sent)", color="#16a34a")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 1.2, f"{h:.0f}%",
                    ha="center", va="bottom", fontsize=6.5)
    ax.set_xticks(xs)
    ax.set_xticklabels([short_label(r["case_id"]) for r in stall], fontsize=7.0)
    ax.set_ylim(0, 122)
    ax.set_ylabel("Percentage of Sent Frames (%)")
    ax.set_title("Periodic Stall (200 ms / 600 ms): Arrival vs Effective Fresh Rate", fontsize=10.0)
    ax.legend(loc="upper left", fontsize=7.6)

    # Panel 2: Stall cases — Frame Age P50 / P99 / Max (ms)
    ax = axes[0, 1]
    p50s = [r["age_p50_ms"] for r in stall]
    p99s = [r["age_p99_ms"] for r in stall]
    mxs = [r["age_max_ms"] for r in stall]
    ax.bar(xs - 0.25, p50s, 0.24, label="Age P50", color="#0284c7")
    b99 = ax.bar(xs, p99s, 0.24, label="Age P99", color="#ea580c")
    ax.bar(xs + 0.25, mxs, 0.24, label="Age Max", color="#b91c1c", alpha=0.8)
    ax.axhline(120.0, color="#111827", ls="--", lw=1.4, label="max_age = 120 ms")
    for bar in b99:
        h = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, h + 3.0, f"{h:.0f}",
                ha="center", va="bottom", fontsize=6.5)
    ymax2 = max(max(mxs, default=200) * 1.24, 180)
    ax.set_xticks(xs)
    ax.set_xticklabels([short_label(r["case_id"]) for r in stall], fontsize=7.0)
    ax.set_ylim(0, ymax2)
    ax.set_ylabel("Frame Age at Callback Entry (ms)")
    ax.set_title("Periodic Stall: Frame Age Tail Latency (P50 / P99 / Max)", fontsize=10.0)
    ax.legend(loc="upper left", fontsize=7.4)

    # Panel 3: Stall cases — Expired Ratio of Received (%) + Pub Call Max marker
    ax = axes[1, 0]
    exp_pcts = [r["expired_rate_of_rx_pct"] for r in stall]
    bars_e = ax.bar(xs, exp_pcts, 0.52, color="#dc2626", alpha=0.86, label="Expired Ratio (age>120ms / rx)")
    for bar in bars_e:
        h = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, h + 0.7, f"{h:.1f}%",
                ha="center", va="bottom", fontsize=6.5,
                bbox=dict(boxstyle="square,pad=0.06", fc="white", ec="none", alpha=0.75))
    ax.set_xticks(xs)
    ax.set_xticklabels([short_label(r["case_id"]) for r in stall], fontsize=7.0)
    ax.set_ylim(0, max(max(exp_pcts, default=25) * 1.35, 25))
    ax.set_ylabel("Expired Frames / Received (%)")
    ax.set_title("Periodic Stall: Stale Frame Waste & Pub Call Max (ms)", fontsize=10.0)
    ax.legend(loc="upper left", fontsize=7.5)
    ax2 = ax.twinx()
    ax2.plot(xs, [r["pub_call_max_ms"] for r in stall], "o--", color="#1d4ed8",
             lw=1.4, ms=4.5, label="Pub Call Max (ms)")
    ax2.set_ylabel("Publisher publish() Max (ms)", color="#1d4ed8")
    ax2.tick_params(axis="y", labelcolor="#1d4ed8")
    ax2.set_ylim(0, max(max(r["pub_call_max_ms"] for r in stall) * 1.35, 5.0))
    ax2.grid(False)
    ax2.legend(loc="upper right", fontsize=7.5)

    # Panel 4: Clean no-stall baselines — CPU% & Transport Age P99
    ax = axes[1, 1]
    xc = np.arange(len(clean))
    cpus = [r["total_cpu_pct"] for r in clean]
    c_p99 = [r["age_p99_ms"] for r in clean]
    bc = ax.bar(xc - 0.18, cpus, 0.34, color="#7c3aed", label="Total CPU% (pub+sub)")
    for i, bar in enumerate(bc):
        h = bar.get_height()
        zc_txt = f"\nZC={clean[i]['intra_zero_copy_pct']:.0f}%" if clean[i]["transport"] == "intra" else ""
        ax.text(bar.get_x() + bar.get_width() / 2, h + 0.5, f"{h:.1f}%{zc_txt}",
                ha="center", va="bottom", fontsize=6.8)
    ax.set_xticks(xc)
    ax.set_xticklabels([short_label(r["case_id"]) for r in clean], fontsize=7.6)
    ax.set_ylim(0, max(max(cpus, default=10) * 1.42, 10))
    ax.set_ylabel("Total CPU% (single-core equiv.)")
    ax.set_title("No-Stall Baselines: IPC vs Intra-Process Zero-Copy Cost", fontsize=10.0)
    ax.legend(loc="upper left", fontsize=7.5)
    ax4 = ax.twinx()
    ax4.plot(xc + 0.18, c_p99, "s-", color="#059669", lw=1.6, ms=5.5, label="Age P99 (ms)")
    for i, v in enumerate(c_p99):
        ax4.text(xc[i] + 0.18, v + 0.65, f"{v:.2f}ms", ha="center", va="bottom",
                 fontsize=6.5, color="#047857",
                 bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="#a7f3d0", alpha=0.9))
    ax4.set_ylabel("Clean Age P99 (ms)", color="#047857")
    ax4.tick_params(axis="y", labelcolor="#047857")
    ax4.set_ylim(0, max(max(c_p99, default=3.0) * 1.65, 2.0))
    ax4.grid(False)
    ax4.legend(loc="upper right", fontsize=7.5)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(args.out_png)
    plt.close(fig)

    print(f"[W17 SUMMARY] cases={len(records)} saved={args.out_json}")
    for r in records:
        print(f"  {r['case_id']:22s} {r['rmw']:10s} {r['transport']:5s} {r['reliability']:11s} "
              f"d={r['depth']:2d} st={int(r['stall_ms']):3d} rx={r['rx']:3d}/{r['sent']} "
              f"arr={r['arrival_rate_pct']:5.1f}% fresh={r['effective_fresh_rate_pct']:5.1f}% "
              f"exp={r['expired_rate_of_rx_pct']:4.1f}% p50/p99/max={r['age_p50_ms']:.2f}/"
              f"{r['age_p99_ms']:.2f}/{r['age_max_ms']:.2f}ms pubMax={r['pub_call_max_ms']:.2f}ms "
              f"cpu={r['total_cpu_pct']:5.1f}% zc={r['intra_zero_copy_pct']:.0f}%")


if __name__ == "__main__":
    main()
