#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W03 Dual-Stream Analyzer & Plotter.

Computes per-stream (left / right) and aggregate metrics from frames.csv:
- FPS, bandwidth (Mbps), driver_seq_missing, driver_seq_resets, max_seq_jump
- queue_max_depth, queue_drop_oldest, dq_interval_ms, dq_to_publish_ms
  (P99 = sorted[ceil(0.99 * N) - 1] with sample count N)
- Optional --assert-left-isolated to strictly verify slow right does not drop left.
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, defaultdict
from typing import Dict, List, Optional

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def pct(values: List[float], q: float) -> Optional[float]:
    if not values:
        return None
    s = sorted(values)
    idx = max(0, min(len(s) - 1, math.ceil(q * len(s)) - 1))
    return float(s[idx])


def dist(values: List[float]) -> Dict[str, Optional[float]]:
    if not values:
        return {"n": 0, "min": None, "mean": None, "std": None,
                "p50": None, "p95": None, "p99": None, "max": None}
    arr = np.asarray(values, dtype=np.float64)
    return {
        "n": int(len(values)),
        "min": float(arr.min()),
        "mean": float(arr.mean()),
        "std": float(arr.std(ddof=1)) if len(values) > 1 else 0.0,
        "p50": pct(values, 0.50),
        "p95": pct(values, 0.95),
        "p99": pct(values, 0.99),
        "max": float(arr.max()),
    }


def analyze_stream(rows: List[Dict[str, str]]) -> Dict:
    rows.sort(key=lambda r: (int(r["generation"]), int(r["dq_ns"]), int(r["sequence"])))
    n = len(rows)
    dq_ns = [int(r["dq_ns"]) for r in rows]
    bytes_list = [int(r["bytes_used"]) for r in rows]
    q_depths = [int(r["queue_depth"] or 0) for r in rows]
    drop_counts = Counter(r["drop_reason"] for r in rows)

    span_s = (dq_ns[-1] - dq_ns[0]) / 1e9 if n >= 2 and dq_ns[-1] > dq_ns[0] else 0.0
    fps = ((n - 1) / span_s) if span_s > 0 else 0.0
    total_bytes = sum(bytes_list)
    mbps = (total_bytes * 8.0 / 1e6 / span_s) if span_s > 0 else 0.0

    t0 = dq_ns[0] if dq_ns else 0
    t_rel = [(t - t0) / 1e9 for t in dq_ns]
    dq_iv: List[float] = []
    pub_lat: List[float] = []
    drop_pts: List[float] = []
    gap_pts: List[float] = []
    drv_miss = 0
    drv_resets = 0
    max_jump = 1
    marker_bad = 0

    for i, r in enumerate(rows):
        if r.get("marker_ok", "1") == "0":
            marker_bad += 1
        if r["drop_reason"] == "queue_drop_oldest":
            drop_pts.append(t_rel[i])
        if r["publish_ns"]:
            p = int(r["publish_ns"])
            if p >= dq_ns[i]:
                pub_lat.append((p - dq_ns[i]) / 1e6)
        if i > 0:
            dq_iv.append((dq_ns[i] - dq_ns[i - 1]) / 1e6)
            if int(r["generation"]) == int(rows[i - 1]["generation"]):
                s_prev = int(rows[i - 1]["sequence"])
                s_cur = int(r["sequence"])
                if s_cur <= s_prev:
                    drv_resets += 1
                else:
                    d = s_cur - s_prev
                    if d > 1:
                        drv_miss += (d - 1)
                        gap_pts.append(t_rel[i])
                        if d > max_jump:
                            max_jump = d

    return {
        "metrics": {
            "raw_dequeued": n,
            "span_sec": span_s,
            "raw_dq_fps": fps,
            "total_bytes": total_bytes,
            "avg_mbps": mbps,
            "driver_seq_missing": drv_miss,
            "driver_seq_resets": drv_resets,
            "max_seq_jump": max_jump,
            "queue_max_depth": max(q_depths) if q_depths else 0,
            "queue_drop_oldest": drop_counts.get("queue_drop_oldest", 0),
            "marker_bad": marker_bad,
            "drop_reason_counts": dict(drop_counts),
            "dq_interval_ms": dist(dq_iv),
            "dq_to_publish_ms": dist(pub_lat),
        },
        "plot": {
            "t_rel": t_rel,
            "dq_iv": dq_iv,
            "q_depths": q_depths,
            "drop_pts": drop_pts,
            "gap_pts": gap_pts,
        },
    }


def make_plot(out_path: str, per_stream: Dict[str, Dict]) -> None:
    names = sorted(per_stream.keys())
    cols = len(names)
    fig, axes = plt.subplots(2, cols, figsize=(6.2 * cols, 6.2), dpi=130, squeeze=False)
    for ci, name in enumerate(names):
        pd = per_stream[name]["plot"]
        m = per_stream[name]["metrics"]
        ax0 = axes[0, ci]
        if pd["dq_iv"]:
            ax0.plot(pd["t_rel"][1:], pd["dq_iv"], linewidth=0.7, color="#2563eb", label="dq interval")
        if pd["gap_pts"]:
            ax0.scatter(pd["gap_pts"], [0.0] * len(pd["gap_pts"]), marker="x", color="#dc2626", s=24, label="seq gap")
        ax0.set_title(f"{name}: {m['raw_dq_fps']:.2f} FPS | {m['avg_mbps']:.2f} Mbps | drv_miss={m['driver_seq_missing']}")
        ax0.set_ylabel("Interval (ms)")
        ax0.legend(loc="upper right")
        ax0.grid(alpha=0.25)

        ax1 = axes[1, ci]
        if pd["t_rel"]:
            ax1.step(pd["t_rel"], pd["q_depths"], where="post", linewidth=0.9, color="#7c3aed", label="queue_depth")
        if pd["drop_pts"]:
            ax1.scatter(pd["drop_pts"], [max(pd["q_depths"], default=1)] * len(pd["drop_pts"]),
                        marker="v", color="#ea580c", s=20, label=f"q_drop ({m['queue_drop_oldest']})")
        ax1.set_xlabel("Elapsed Time (s)")
        ax1.set_ylabel("Queue Depth")
        ax1.legend(loc="upper right")
        ax1.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="W03 dual-stream analyzer")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--capture-summary", default="")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--assert-left-isolated", action="store_true")
    ap.add_argument("--assert-right-dropping", action="store_true")
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    grouped: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    with open(args.csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            grouped[r["source"]].append(r)

    if not grouped:
        print("[ERROR] CSV contains no rows", file=sys.stderr)
        return 2

    per_stream = {k: analyze_stream(v) for k, v in sorted(grouped.items())}
    fail_reasons: List[str] = []

    cap_summary = None
    if args.capture_summary and os.path.isfile(args.capture_summary):
        cap_summary = json.load(open(args.capture_summary, encoding="utf-8"))
        if cap_summary.get("exit_code", 0) != 0:
            fail_reasons.append(f"capture_exit_code={cap_summary['exit_code']}")
        if cap_summary.get("logger_dropped", 0) > 0:
            fail_reasons.append(f"logger_dropped={cap_summary['logger_dropped']}")

    if args.assert_left_isolated:
        lm = per_stream.get("left", {}).get("metrics")
        if not lm:
            fail_reasons.append("left_stream_missing")
        else:
            if lm["queue_drop_oldest"] != 0:
                fail_reasons.append(f"left_queue_drop_oldest={lm['queue_drop_oldest']}")
            if lm["driver_seq_missing"] != 0:
                fail_reasons.append(f"left_driver_seq_missing={lm['driver_seq_missing']}")
    if args.assert_right_dropping:
        rm = per_stream.get("right", {}).get("metrics")
        if not rm or rm["queue_drop_oldest"] <= 0:
            fail_reasons.append("right_did_not_drop_as_expected")

    total_mbps = sum(v["metrics"]["avg_mbps"] for v in per_stream.values())
    report = {
        "pass": (len(fail_reasons) == 0),
        "fail_reasons": fail_reasons,
        "total_mbps": total_mbps,
        "streams": {k: v["metrics"] for k, v in per_stream.items()},
        "capture_summary": cap_summary,
    }
    with open(os.path.join(args.out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
        f.write("\n")

    if not args.no_plots:
        make_plot(os.path.join(args.out_dir, "dual_timeline.png"), per_stream)

    for k, v in report["streams"].items():
        dq_p99 = v["dq_interval_ms"]["p99"]
        pub_p99 = v["dq_to_publish_ms"]["p99"]
        print(f"[{k}] raw={v['raw_dequeued']} fps={v['raw_dq_fps']:.2f} "
              f"mbps={v['avg_mbps']:.3f} drv_miss={v['driver_seq_missing']} "
              f"q_max={v['queue_max_depth']} q_drop={v['queue_drop_oldest']} "
              f"dq_p99={dq_p99 if dq_p99 is not None else 'NA'} (N={v['dq_interval_ms']['n']}) "
              f"pub_p99={pub_p99 if pub_p99 is not None else 'NA'} (N={v['dq_to_publish_ms']['n']}) "
              f"marker_bad={v['marker_bad']}")
    print(f"[W03 ANALYZE] verdict={'PASS' if report['pass'] else 'FAIL'} total_mbps={total_mbps:.3f}")
    if fail_reasons:
        print(f"[FAIL REASONS] {', '.join(fail_reasons)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
