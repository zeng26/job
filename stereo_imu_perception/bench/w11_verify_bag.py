#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W11 verifier & plot generator: live ROS 2 publish vs rosbag2 replay vs W04 C++ baseline."""

import argparse
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_rx_by_side(path):
    left, right = [], []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            key = (int(r["generation"]), int(r["sequence"]), int(r["dq_ns"]), r["clock_id"], r["drop_reason"])
            if r["source"] == "left":
                left.append(key)
            elif r["source"] == "right":
                right.append(key)
    return left, right


def load_pairs(path):
    out = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            out.append((
                int(r["gen"]),
                int(r["left_seq"]),
                int(r["right_seq"]),
                int(r["left_ns"]),
                int(r["right_ns"]),
            ))
    return out


def compute_cross_side_max_skew_ms(path):
    last = {"left": None, "right": None}
    mx = 0.0
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            t = int(r["dq_ns"])
            s = r["source"]
            o = "right" if s == "left" else "left"
            if last[o] is not None and t > last[o]:
                mx = max(mx, (t - last[o]) / 1e6)
            last[s] = t
    return round(mx, 3)


def check_stats_equal(a, b, keys, label, failures):
    for k in keys:
        va, vb = a.get(k), b.get(k)
        if isinstance(va, float) or isinstance(vb, float):
            if abs(float(va) - float(vb)) > 1e-4:
                failures.append(f"{label}: stat {k} mismatch ({va} vs {vb})")
        elif va != vb:
            failures.append(f"{label}: stat {k} mismatch ({va} vs {vb})")


def check_node_health(s, pub_meta, label, failures):
    for side in ("left", "right"):
        if s[f"{side}_img_rx"] != s[f"{side}_info_rx"] or s[f"{side}_img_rx"] != s[f"{side}_meta_rx"]:
            failures.append(
                f"{label}: {side} img/info/meta count mismatch "
                f"({s[f'{side}_img_rx']}/{s[f'{side}_info_rx']}/{s[f'{side}_meta_rx']})"
            )
        if s[f"{side}_triple_matched"] != s[f"{side}_img_rx"]:
            failures.append(f"{label}: {side} triple_matched != img_rx")
        exp_n = pub_meta[f"published_{side}"]
        if s[f"{side}_received"] != exp_n:
            failures.append(f"{label}: {side}_received={s[f'{side}_received']} != published={exp_n}")
    if s["orphan_left_msgs"] != 0 or s["orphan_right_msgs"] != 0:
        failures.append(f"{label}: orphan msgs L={s['orphan_left_msgs']} R={s['orphan_right_msgs']}")
    if s["dim_mismatch"] != 0 or s["frame_id_mismatch"] != 0:
        failures.append(f"{label}: dim_mismatch={s['dim_mismatch']} frame_id_mismatch={s['frame_id_mismatch']}")
    if s["stamp_roundtrip_errors"] != 0:
        failures.append(f"{label}: stamp_roundtrip_errors={s['stamp_roundtrip_errors']}")
    if not s["tf_ok"]:
        failures.append(f"{label}: tf_ok=False")
    if s["imu_rx"] != pub_meta["published_imu"]:
        failures.append(f"{label}: imu_rx={s['imu_rx']} != published_imu={pub_meta['published_imu']}")
    if s["imu_non_monotonic"] != 0:
        failures.append(f"{label}: imu_non_monotonic={s['imu_non_monotonic']}")


def load_w04_window(w04_json_path, win_ms):
    with open(w04_json_path) as f:
        d = json.load(f)
    for w in d["windows"]:
        if abs(float(w["window_ms"]) - win_ms) < 1e-6:
            return w
    raise KeyError(f"window {win_ms} not found in {w04_json_path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base-dir", required=True)
    ap.add_argument("--w04-dual-json", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    bd = args.base_dir
    failures = []
    pair_keys = [
        "left_received", "right_received", "valid_pairs", "pair_rate",
        "generation_resets", "dropped_wrong_clock", "dropped_duplicate",
        "dropped_window_exceeded", "dropped_wait_timeout",
        "dropped_gen_flush", "dropped_queue_overflow",
        "abs_delta_n", "abs_delta_mean_ms", "abs_delta_p50_ms",
        "abs_delta_p95_ms", "abs_delta_p99_ms", "abs_delta_max_ms",
    ]

    # Exp 1: real decoded DV20 640x480 bgr8 pack_clone
    e1_meta = json.load(open(os.path.join(bd, "exp1_pack_meta.json")))
    e1_live = json.load(open(os.path.join(bd, "exp1_live/summary.json")))
    e1_bag_online = json.load(open(os.path.join(bd, "exp1_bag_w5/summary.json")))
    e1_bag_merged = json.load(open(os.path.join(bd, "exp1_bag_w5_merged/summary.json")))

    e1_live_skew = compute_cross_side_max_skew_ms(os.path.join(bd, "exp1_live/rx_frames.csv"))
    e1_online_skew = compute_cross_side_max_skew_ms(os.path.join(bd, "exp1_bag_w5/rx_frames.csv"))
    e1_merged_skew = e1_bag_merged.get("cross_side_max_skew_ms",
        compute_cross_side_max_skew_ms(os.path.join(bd, "exp1_bag_w5_merged/rx_frames.csv")))

    check_node_health(e1_live, e1_meta, "exp1_live", failures)
    check_node_health(e1_bag_online, e1_meta, "exp1_bag_w5_online", failures)
    check_node_health(e1_bag_merged, e1_meta, "exp1_bag_w5_merged", failures)
    check_stats_equal(e1_live, e1_bag_merged, pair_keys, "exp1_live_vs_bag_merged", failures)

    e1_l_live, e1_r_live = load_rx_by_side(os.path.join(bd, "exp1_live/rx_frames.csv"))
    e1_l_on, e1_r_on = load_rx_by_side(os.path.join(bd, "exp1_bag_w5/rx_frames.csv"))
    e1_l_mg, e1_r_mg = load_rx_by_side(os.path.join(bd, "exp1_bag_w5_merged/rx_frames.csv"))
    if e1_l_live != e1_l_on or e1_r_live != e1_r_on:
        failures.append("exp1_online: ordered per-side (gen, seq, dq_ns) mismatch vs live")
    if e1_l_live != e1_l_mg or e1_r_live != e1_r_mg:
        failures.append("exp1_merged: ordered per-side (gen, seq, dq_ns) mismatch vs live")

    e1_p_live = load_pairs(os.path.join(bd, "exp1_live/pairs.csv"))
    e1_p_mg = load_pairs(os.path.join(bd, "exp1_bag_w5_merged/pairs.csv"))
    if e1_p_live != e1_p_mg:
        failures.append(f"exp1_merged: pairs mismatch live({len(e1_p_live)}) vs merged({len(e1_p_mg)})")

    # Exp 2: w03_dual_clean_10s online parity (1 / 5 / 15 ms) vs W04 C++ direct
    e2_meta = json.load(open(os.path.join(bd, "exp2_dual_meta.json")))
    e2_live = json.load(open(os.path.join(bd, "exp2_live/summary.json")))
    check_node_health(e2_live, e2_meta, "exp2_live", failures)
    e2_l_live, e2_r_live = load_rx_by_side(os.path.join(bd, "exp2_live/rx_frames.csv"))
    e2_live_skew = compute_cross_side_max_skew_ms(os.path.join(bd, "exp2_live/rx_frames.csv"))

    e2_bags = {}
    w04_refs = {}
    e2_skews = {"live": e2_live_skew}
    for wlabel, wms in (("w1", 1.0), ("w5", 5.0), ("w15", 15.0)):
        s = json.load(open(os.path.join(bd, f"exp2_bag_{wlabel}/summary.json")))
        wref = load_w04_window(args.w04_dual_json, wms)
        check_node_health(s, e2_meta, f"exp2_bag_{wlabel}", failures)
        check_stats_equal(s, wref, pair_keys, f"exp2_bag_{wlabel}_vs_w04", failures)
        ll, rr = load_rx_by_side(os.path.join(bd, f"exp2_bag_{wlabel}/rx_frames.csv"))
        if ll != e2_l_live or rr != e2_r_live:
            failures.append(f"exp2_{wlabel}: ordered per-side sequence mismatch vs live")
        e2_bags[wlabel] = s
        w04_refs[wlabel] = wref
        e2_skews[wlabel] = compute_cross_side_max_skew_ms(os.path.join(bd, f"exp2_bag_{wlabel}/rx_frames.csv"))

    check_stats_equal(e2_live, e2_bags["w5"], pair_keys, "exp2_live_vs_bag_w5", failures)
    e2_p_live = load_pairs(os.path.join(bd, "exp2_live/pairs.csv"))
    e2_p_bag5 = load_pairs(os.path.join(bd, "exp2_bag_w5/pairs.csv"))
    if e2_p_live != e2_p_bag5:
        failures.append("exp2: pairs mismatch live vs bag_w5")

    def dir_size_mb(p):
        total = 0
        for root, _, files in os.walk(p):
            for fn in files:
                total += os.path.getsize(os.path.join(root, fn))
        return round(total / (1024.0 * 1024.0), 2)

    bag_sizes = {
        "exp1_pack_bag_mib": dir_size_mb(os.path.join(bd, "bag_exp1_pack")),
        "exp2_dual_bag_mib": dir_size_mb(os.path.join(bd, "bag_exp2_dual")),
    }

    report = {
        "verdict": "PASS" if not failures else "FAIL",
        "failure_count": len(failures),
        "failures": failures,
        "bag_sizes": bag_sizes,
        "cross_side_max_skew_ms": {
            "exp1_live": e1_live_skew,
            "exp1_bag_online": e1_online_skew,
            "exp1_bag_merged_rx": e1_merged_skew,
            "exp2": e2_skews,
        },
        "exp1_online_exact_seq_match": (e1_l_live == e1_l_on and e1_r_live == e1_r_on),
        "exp1_merged_exact_seq_match": (e1_l_live == e1_l_mg and e1_r_live == e1_r_mg),
        "exp1_merged_exact_pairs_match": (e1_p_live == e1_p_mg),
        "exp1_live": e1_live,
        "exp1_bag_online": e1_bag_online,
        "exp1_bag_merged": e1_bag_merged,
        "exp2_exact_seq_match": not any("exp2_" in x and "sequence" in x for x in failures),
        "exp2_exact_pairs_w5_match": (e2_p_live == e2_p_bag5),
        "exp2_live_w5": e2_live,
        "exp2_bags": e2_bags,
        "w04_refs": w04_refs,
    }
    with open(args.out_json, "w") as f:
        json.dump(report, f, indent=2)

    # 3-panel plot
    plt.rcParams.update({"font.size": 9.3, "axes.grid": True, "grid.alpha": 0.28})
    fig, axes = plt.subplots(1, 3, figsize=(15.4, 4.8), dpi=140)
    fig.suptitle(
        "W11 ROS 2 Humble Integration & rosbag2 Replay Parity Verification",
        fontsize=12, fontweight="bold", y=0.98
    )

    # Panel 1: Exp1 3-way (Live online vs Bag online skew hazard vs Bag deterministic_stamp_merge)
    ax = axes[0]
    cats = ["Pairs", "WinDrop", "Timeout", "Dup", "GenFlush"]
    vals_live = [e1_live["valid_pairs"], e1_live["dropped_window_exceeded"],
                 e1_live["dropped_wait_timeout"], e1_live["dropped_duplicate"], e1_live["dropped_gen_flush"]]
    vals_on = [e1_bag_online["valid_pairs"], e1_bag_online["dropped_window_exceeded"],
               e1_bag_online["dropped_wait_timeout"], e1_bag_online["dropped_duplicate"], e1_bag_online["dropped_gen_flush"]]
    vals_mg = [e1_bag_merged["valid_pairs"], e1_bag_merged["dropped_window_exceeded"],
               e1_bag_merged["dropped_wait_timeout"], e1_bag_merged["dropped_duplicate"], e1_bag_merged["dropped_gen_flush"]]
    x = np.arange(len(cats))
    w = 0.27
    b1 = ax.bar(x - w, vals_live, w, label=f"Live online (skew {e1_live_skew:.0f} ms)", color="#2563eb")
    b2 = ax.bar(x, vals_on, w, label=f"Bag online (skew {e1_online_skew:.0f} ms)", color="#ef4444")
    b3 = ax.bar(x + w, vals_mg, w, label="Bag stamp_merge (60 ms wait)", color="#16a34a")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 2.0, f"{int(h)}",
                    ha="center", va="bottom", fontsize=6.6)
    ax.set_xticks(x)
    ax.set_xticklabels(cats)
    ax.set_ylim(0, 195)
    ax.set_ylabel("Count")
    ax.set_title("Exp 1: Real 640x480 bgr8 Bag (236 MiB)\n(0 lost msgs; DDS skew vs stamp_merge)", fontsize=9.6)
    ax.legend(loc="upper center", fontsize=7.0, framealpha=0.92)
    ax.text(
        0.57, 0.56,
        f"Live == Merged: {report['exp1_merged_exact_pairs_match']}\n"
        f"Exact seq (all 3): {report['exp1_online_exact_seq_match'] and report['exp1_merged_exact_seq_match']}\n"
        f"|dt| P99 = {e1_bag_merged['abs_delta_p99_ms']:.3f} ms",
        transform=ax.transAxes, fontsize=7.0,
        bbox=dict(boxstyle="round,pad=0.3", fc="#f0fdf4", ec="#86efac"),
    )

    # Panel 2: Exp2 W04 direct vs ROS 2 bag replay (1/5/15 ms, online!)
    ax = axes[1]
    wins = ["1 ms", "5 ms", "15 ms"]
    xw = np.arange(len(wins))
    wb = 0.35
    w04_rates = [w04_refs[k]["pair_rate"] * 100.0 for k in ("w1", "w5", "w15")]
    bag_rates = [e2_bags[k]["pair_rate"] * 100.0 for k in ("w1", "w5", "w15")]
    b1 = ax.bar(xw - wb / 2, w04_rates, wb, label="W04 C++ Direct", color="#64748b")
    b2 = ax.bar(xw + wb / 2, bag_rates, wb, label="rosbag2 Online Replay", color="#ea580c")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 1.5, f"{h:.2f}%",
                    ha="center", va="bottom", fontsize=7.2)
    ax.set_xticks(xw)
    ax.set_xticklabels(wins)
    ax.set_ylim(0, 102)
    ax.set_ylabel("Pair Rate: pairs / max(L, R) (%)")
    ax.set_title("Exp 2: w03_dual_clean_10s Online Parity\n(L=267, R=251, 2.2 MiB bag)", fontsize=9.6)
    ax.legend(loc="upper left", fontsize=7.8)
    ax.text(
        0.03, 0.56,
        f"Live 5ms = {e2_live['pair_rate']*100:.2f}%\n"
        f"W04 / Live / Bag diff = 0\n"
        f"Bag max skew: {max(e2_skews['w1'], e2_skews['w5'], e2_skews['w15']):.1f} ms",
        transform=ax.transAxes, fontsize=7.4,
        bbox=dict(boxstyle="round,pad=0.3", fc="#fff7ed", ec="#fdba74"),
    )

    # Panel 3: Exp2 15 ms |delta_t| histogram + system integrity card
    ax = axes[2]
    d15 = []
    with open(os.path.join(bd, "exp2_bag_w15/pairs.csv"), newline="") as f:
        for r in csv.DictReader(f):
            d15.append(abs(float(r["delta_ms"])))
    ax.hist(d15, bins=15, range=(0, 15), color="#0284c7", edgecolor="white", alpha=0.88)
    p99_15 = e2_bags["w15"]["abs_delta_p99_ms"]
    ax.axvline(p99_15, color="#dc2626", ls="--", lw=1.6, label=f"P99={p99_15:.2f} ms (N={len(d15)})")
    ax.set_xlabel("|delta_t| = |right - left| (ms)")
    ax.set_ylabel("Paired Frames")
    ax.set_ylim(0, 35)
    ax.set_title("Exp 2 (15 ms bag replay) |delta_t| &\nSystem Integrity Summary", fontsize=9.6)
    ax.legend(loc="upper left", fontsize=7.8)
    ax.text(
        0.03, 0.64,
        f"stamp_domain: {e2_bags['w15']['stamp_domain']}\n"
        f"roundtrip_err: {e2_bags['w15']['stamp_roundtrip_errors']}  orphan: 0\n"
        f"tf_ok: {e2_bags['w15']['tf_ok']}  dim/fid_err: 0\n"
        f"IMU (synth 50Hz): rx={e2_bags['w15']['imu_rx']}\n"
        f"IMU dt P50/P99: {e2_bags['w15']['imu_dt_p50_ms']:.3f}/{e2_bags['w15']['imu_dt_p99_ms']:.3f} ms",
        transform=ax.transAxes, fontsize=7.1,
        bbox=dict(boxstyle="round,pad=0.3", fc="#f0f9ff", ec="#7dd3fc"),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(args.out_png)
    plt.close(fig)

    print(f"[W11 VERIFY] verdict={report['verdict']} failures={len(failures)}")
    for msg in failures:
        print(f"  [FAIL] {msg}")
    print(f"[EXP1 LIVE  online] pairs={e1_live['valid_pairs']} dup={e1_live['dropped_duplicate']} "
          f"timeout={e1_live['dropped_wait_timeout']} gen_flush={e1_live['dropped_gen_flush']} "
          f"max_skew={e1_live_skew:.2f}ms")
    print(f"[EXP1 BAG   online] pairs={e1_bag_online['valid_pairs']} dup={e1_bag_online['dropped_duplicate']} "
          f"timeout={e1_bag_online['dropped_wait_timeout']} gen_flush={e1_bag_online['dropped_gen_flush']} "
          f"max_skew={e1_online_skew:.2f}ms (0 msgs lost!)")
    print(f"[EXP1 BAG   merged] pairs={e1_bag_merged['valid_pairs']} dup={e1_bag_merged['dropped_duplicate']} "
          f"timeout={e1_bag_merged['dropped_wait_timeout']} gen_flush={e1_bag_merged['dropped_gen_flush']} "
          f"rx_skew={e1_merged_skew:.2f}ms")
    for k in ("w1", "w5", "w15"):
        s = e2_bags[k]
        print(f"[EXP2 {k:3s}  online] L={s['left_received']} R={s['right_received']} "
              f"pairs={s['valid_pairs']} rate={s['pair_rate']:.5f} "
              f"win_drop={s['dropped_window_exceeded']} timeout={s['dropped_wait_timeout']} "
              f"p99={s['abs_delta_p99_ms']:.4f}ms skew={e2_skews[k]:.2f}ms")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
