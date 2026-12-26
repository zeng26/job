#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
W01 Dual-Accounting Offline Analyzer & Plotter.

Audits frames.csv (+ optional capture_summary.json + optional .mjpgpack):
- Distinguishes raw_dequeued from valid_decoded (SOI/EOI + cv2.imdecode + dims
  + V4L2_BUF_FLAG_ERROR + bytes_used <= buf_length + CRC32).
- Never uses a blind 4 KiB minimum threshold to reject valid high-compression JPEGs.
- Computes P99 as sorted[ceil(0.99 * N) - 1] and always reports sample count N.
- Separates driver_seq_missing from app-level queue_drop_oldest.
- Returns non-zero on missing data, corruption, truncated pack, logger drops,
  or valid_decoded ratio below --min-valid-ratio.
"""

import argparse
import csv
import json
import math
import os
import struct
import sys
import zlib
from collections import Counter
from typing import Dict, List, Optional, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

V4L2_BUF_FLAG_ERROR = 0x00000040
PACK_FILE_MAGIC = b"MJPGPK01"
PACK_REC_MAGIC = b"FRM1"
PACK_FILE_HDR = struct.Struct("<8sIIII")
PACK_REC_HDR = struct.Struct("<4sIIIIIQII")

REQUIRED_PLAN_COLS = [
    "run_id", "source", "generation", "sequence", "trigger_id",
    "clock_id", "stamp_kind", "driver_ns", "dq_ns", "paired_id",
    "queue_depth", "infer_end_ns", "publish_ns", "drop_reason",
]


def fourcc_from_u32(val: int) -> str:
    return bytes([
        val & 0xFF,
        (val >> 8) & 0xFF,
        (val >> 16) & 0xFF,
        (val >> 24) & 0xFF,
    ]).decode("ascii", errors="replace")


def percentile_plan(values: List[float], q: float) -> Optional[float]:
    """Exact plan definition: sorted[ceil(q * N) - 1]."""
    if not values:
        return None
    s = sorted(values)
    idx = max(0, min(len(s) - 1, math.ceil(q * len(s)) - 1))
    return float(s[idx])


def summarize_dist(values: List[float]) -> Dict[str, Optional[float]]:
    if not values:
        return {
            "n": 0, "min": None, "mean": None, "std": None,
            "p50": None, "p95": None, "p99": None, "max": None,
        }
    arr = np.asarray(values, dtype=np.float64)
    return {
        "n": int(len(values)),
        "min": float(arr.min()),
        "mean": float(arr.mean()),
        "std": float(arr.std(ddof=1)) if len(values) > 1 else 0.0,
        "p50": percentile_plan(values, 0.50),
        "p95": percentile_plan(values, 0.95),
        "p99": percentile_plan(values, 0.99),
        "max": float(arr.max()),
    }


def check_jpeg_markers(payload: bytes) -> Tuple[bool, bool]:
    is_soi = len(payload) >= 4 and payload[0] == 0xFF and payload[1] == 0xD8
    tail = len(payload)
    while tail >= 2 and payload[tail - 1] == 0x00:
        tail -= 1
    is_eoi = tail >= 2 and payload[tail - 2] == 0xFF and payload[tail - 1] == 0xD9
    return is_soi, is_eoi


def audit_pack(pack_path: str, exp_w: int, exp_h: int, exp_fmt: str) -> Dict:
    stats = {
        "pack_path": pack_path,
        "header_ok": False,
        "pack_fmt": None,
        "pack_width": None,
        "pack_height": None,
        "records": 0,
        "truncated": 0,
        "bad_magic": 0,
        "crc_bad": 0,
        "v4l2_error_flags": 0,
        "bytes_overflow": 0,
        "bad_soi": 0,
        "bad_eoi": 0,
        "multi_frame_buffers": 0,
        "decode_fail": 0,
        "wrong_dimensions": 0,
        "bad_yuyv_size": 0,
        "valid_decoded": 0,
        "valid_decoded_any_marker": 0,
        "valid_under_4k": 0,
        "valid_bytes": [],
        "invalid_examples": [],
    }
    norm_fmt = "MJPG" if exp_fmt.upper() in ("MJPG", "MJPEG") else exp_fmt.upper()

    with open(pack_path, "rb") as f:
        hdr_raw = f.read(PACK_FILE_HDR.size)
        if len(hdr_raw) < PACK_FILE_HDR.size:
            stats["truncated"] = 1
            return stats
        magic, version, w, h, fourcc_u32 = PACK_FILE_HDR.unpack(hdr_raw)
        fmt_str = fourcc_from_u32(fourcc_u32)
        stats["pack_fmt"] = fmt_str
        stats["pack_width"] = w
        stats["pack_height"] = h
        if magic != PACK_FILE_MAGIC or version != 1:
            stats["bad_magic"] = 1
            return stats
        stats["header_ok"] = True

        while True:
            rh_raw = f.read(PACK_REC_HDR.size)
            if not rh_raw:
                break
            if len(rh_raw) < PACK_REC_HDR.size:
                stats["truncated"] += 1
                break
            rmagic, gen, seq, flags, bytes_used, buf_len, dq_ns, expected_crc, _res = PACK_REC_HDR.unpack(rh_raw)
            if rmagic != PACK_REC_MAGIC:
                stats["bad_magic"] += 1
                break
            payload = f.read(bytes_used)
            if len(payload) < bytes_used:
                stats["truncated"] += 1
                break

            stats["records"] += 1
            reasons = []

            calc_crc = zlib.crc32(payload) & 0xFFFFFFFF
            if calc_crc != expected_crc:
                stats["crc_bad"] += 1
                reasons.append("crc_bad")
            if (flags & V4L2_BUF_FLAG_ERROR) != 0:
                stats["v4l2_error_flags"] += 1
                reasons.append("v4l2_error_flag")
            if bytes_used > buf_len:
                stats["bytes_overflow"] += 1
                reasons.append("bytes_overflow")

            if norm_fmt == "MJPG":
                is_soi, is_eoi = check_jpeg_markers(payload)
                n_soi = payload.count(b"\xff\xd8")
                n_eoi = payload.count(b"\xff\xd9")
                if not is_soi:
                    stats["bad_soi"] += 1
                    reasons.append("bad_soi")
                if not is_eoi:
                    stats["bad_eoi"] += 1
                    reasons.append("bad_eoi")
                if n_soi > 1 or n_eoi > 1:
                    stats["multi_frame_buffers"] += 1
                    reasons.append(f"multi_frame(soi={n_soi},eoi={n_eoi})")
                # Check decode even on multi-frame buffers solely to track raw imdecode success.
                hard_bad = [x for x in reasons if not x.startswith("multi_frame(")]
                if not hard_bad:
                    arr = np.frombuffer(payload, dtype=np.uint8)
                    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if img is None:
                        stats["decode_fail"] += 1
                        reasons.append("decode_fail")
                    else:
                        ih, iw = img.shape[:2]
                        if (exp_w > 0 and iw != exp_w) or (exp_h > 0 and ih != exp_h):
                            stats["wrong_dimensions"] += 1
                            reasons.append(f"wrong_dim({iw}x{ih})")
                        else:
                            stats["valid_decoded_any_marker"] += 1
            elif norm_fmt == "YUYV":
                min_bytes = exp_w * exp_h * 2
                if bytes_used < min_bytes:
                    stats["bad_yuyv_size"] += 1
                    reasons.append("bad_yuyv_size")

            if not reasons:
                stats["valid_decoded"] += 1
                stats["valid_bytes"].append(bytes_used)
                if bytes_used < 4096:
                    stats["valid_under_4k"] += 1
            elif len(stats["invalid_examples"]) < 10:
                stats["invalid_examples"].append({
                    "gen": gen, "seq": seq, "bytes": bytes_used,
                    "flags": f"0x{flags:x}", "reasons": reasons,
                })

    return stats


def make_plots(out_dir: str, dq_intervals: List[float], t_rel_s: List[float],
               sizes_kb: List[float], queue_depths: List[int], gap_points: List[Tuple[float, int]],
               drop_points: List[float], dist: Dict) -> None:
    if dq_intervals:
        fig, ax = plt.subplots(figsize=(8, 4.5), dpi=130)
        p99 = dist["p99"]
        p50 = dist["p50"]
        upper = max(p99 * 1.5, 50.0) if p99 else 100.0
        clipped = [min(x, upper) for x in dq_intervals]
        ax.hist(clipped, bins=60, color="#2563eb", alpha=0.82, edgecolor="white", linewidth=0.3)
        if p50 is not None:
            ax.axvline(p50, color="#16a34a", linestyle="--", linewidth=1.4, label=f"P50 = {p50:.2f} ms")
        if p99 is not None:
            ax.axvline(p99, color="#dc2626", linestyle="--", linewidth=1.4, label=f"P99 = {p99:.2f} ms")
        ax.set_title(f"DQBUF Inter-Frame Interval Distribution (N={dist['n']}, clip@{upper:.1f} ms)")
        ax.set_xlabel("Interval (ms)")
        ax.set_ylabel("Frame Count")
        ax.legend()
        ax.grid(alpha=0.25)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "dq_interval_hist.png"))
        plt.close(fig)

    if t_rel_s:
        fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), dpi=130, sharex=True)
        if dq_intervals:
            axes[0].plot(t_rel_s[1:], dq_intervals, linewidth=0.7, color="#2563eb", label="dq interval")
        if gap_points:
            gx, gy = zip(*gap_points)
            axes[0].scatter(gx, [0.0] * len(gx), marker="x", color="#dc2626", s=24, label="driver seq gap")
        axes[0].set_ylabel("Interval (ms)")
        axes[0].set_title("W01 Capture Timeline")
        axes[0].legend(loc="upper right")
        axes[0].grid(alpha=0.25)

        axes[1].plot(t_rel_s, sizes_kb, linewidth=0.7, color="#0f766e")
        axes[1].set_ylabel("Frame Size (KiB)")
        axes[1].grid(alpha=0.25)

        axes[2].step(t_rel_s, queue_depths, where="post", linewidth=0.9, color="#7c3aed", label="queue_depth")
        if drop_points:
            axes[2].scatter(drop_points, [max(queue_depths, default=1)] * len(drop_points),
                            marker="v", color="#ea580c", s=18, label="queue_drop_oldest")
        axes[2].set_ylabel("Queue Depth")
        axes[2].set_xlabel("Elapsed Time (s)")
        axes[2].legend(loc="upper right")
        axes[2].grid(alpha=0.25)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "timeline.png"))
        plt.close(fig)


def write_summary_md(path: str, report: Dict) -> None:
    d = report["dq_interval_ms"]
    drv = report["driver_interval_ms"]
    pub = report["dq_to_publish_ms"]
    lines = [
        f"# W01 Audit Summary: {report['run_id']}",
        "",
        f"- **Verdict**: {'PASS' if report['pass'] else 'FAIL'}",
        f"- **Fail reasons**: {', '.join(report['fail_reasons']) if report['fail_reasons'] else '(none)'}",
        f"- **CSV rows (`raw_dequeued`)**: {report['raw_dequeued']}",
        f"- **Clock / Stamp**: `{report['clock_ids']}` / `{report['stamp_kinds']}`",
        f"- **Span (`dq_ns`)**: {report['span_sec']:.3f} s | **Raw DQ FPS**: {report['raw_dq_fps']:.2f}",
        f"- **Driver seq missing**: {report['driver_seq_missing']} (resets={report['driver_seq_resets']}, max_jump={report['max_seq_jump']})",
        f"- **Queue drop oldest**: {report['queue_drop_oldest']} | **Shutdown unconsumed**: {report['shutdown_unconsumed']}",
        f"- **Capture marker errors**: v4l2_err={report['csv_v4l2_error_flags']}, bytes_overflow={report['csv_bytes_overflow']}, marker_bad={report['csv_marker_bad']}",
        "",
        "## Timing Distributions (`P99 = sorted[ceil(0.99 * N) - 1]`)",
        "",
        "| Metric | N | Min | P50 | P95 | P99 | Max | Mean ± Std |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for label, s in [
        ("dq_interval_ms", d),
        ("driver_interval_ms", drv),
        ("dq_to_publish_ms", pub),
    ]:
        if s["n"] == 0:
            lines.append(f"| {label} | 0 | - | - | - | - | - | - |")
        else:
            lines.append(
                f"| {label} | {s['n']} | {s['min']:.2f} | {s['p50']:.2f} | "
                f"{s['p95']:.2f} | {s['p99']:.2f} | {s['max']:.2f} | "
                f"{s['mean']:.2f} ± {s['std']:.2f} |"
            )

    p = report.get("pack_audit")
    lines.append("")
    lines.append("## Frame Decode Verification (`.mjpgpack`)")
    if p is None:
        lines.append("- Not provided (raw-only mode: **cannot claim valid decoded FPS**).")
    else:
        lines.extend([
            f"- **Pack records**: {p['records']} | **`valid_decoded` (clean single-frame)**: {p['valid_decoded']} | **Ratio**: {report['valid_decoded_ratio']:.4f}",
            f"- **Raw `imdecode` non-None (incl. merged multi-frame buffers)**: {p['valid_decoded_any_marker']} (do NOT count merged buffers as clean frames)",
            f"- **Valid frames < 4 KiB**: {p['valid_under_4k']} (kept, NOT blindly rejected)",
            f"- **Anomalies**: truncated={p['truncated']}, bad_magic={p['bad_magic']}, crc_bad={p['crc_bad']}, "
            f"v4l2_err={p['v4l2_error_flags']}, bytes_overflow={p['bytes_overflow']}, "
            f"bad_soi={p['bad_soi']}, bad_eoi={p['bad_eoi']}, multi_frame={p['multi_frame_buffers']}, "
            f"decode_fail={p['decode_fail']}, wrong_dim={p['wrong_dimensions']}, bad_yuyv_size={p['bad_yuyv_size']}",
        ])
        if report["valid_fps_label"]:
            lines.append(f"- **Valid FPS**: {report['valid_fps']:.2f} ({report['valid_fps_label']})")

    lines.extend(["", "## `drop_reason` Breakdown", ""])
    if report["drop_reason_counts"]:
        for k, v in sorted(report["drop_reason_counts"].items()):
            lines.append(f"- `{k or '<clean>'}`: {v}")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="W01 dual-accounting frame analyzer")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--pack", default="")
    ap.add_argument("--capture-summary", default="")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--expected-width", type=int, default=640)
    ap.add_argument("--expected-height", type=int, default=480)
    ap.add_argument("--expected-fmt", default="MJPG")
    ap.add_argument("--min-frames", type=int, default=1)
    ap.add_argument("--min-valid-ratio", type=float, default=0.95)
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    fail_reasons: List[str] = []

    if not os.path.isfile(args.csv):
        print(f"[ERROR] CSV not found: {args.csv}", file=sys.stderr)
        return 2

    rows = []
    with open(args.csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            print("[ERROR] CSV missing header", file=sys.stderr)
            return 2
        missing_cols = [c for c in REQUIRED_PLAN_COLS if c not in reader.fieldnames]
        if missing_cols:
            print(f"[ERROR] CSV missing canonical columns: {missing_cols}", file=sys.stderr)
            return 2
        for r in reader:
            rows.append(r)

    raw_n = len(rows)
    if raw_n < args.min_frames:
        fail_reasons.append(f"raw_dequeued({raw_n})<min_frames({args.min_frames})")

    # Sort by (generation, dq_ns, sequence) so async CSV writer interleaving never
    # produces fake negative intervals or bogus sequence resets.
    def sort_key(r: Dict[str, str]):
        return (int(r["generation"]), int(r["dq_ns"]), int(r["sequence"]))

    rows.sort(key=sort_key)

    drop_counts = Counter(r["drop_reason"] for r in rows)
    clock_ids = sorted({r["clock_id"] for r in rows})
    stamp_kinds = sorted({r["stamp_kind"] for r in rows})

    dq_ns_list = [int(r["dq_ns"]) for r in rows]
    drv_ns_list = [int(r["driver_ns"]) for r in rows]
    sizes_bytes = [int(r.get("bytes_used", 0) or 0) for r in rows]
    sizes_kb = [b / 1024.0 for b in sizes_bytes]
    queue_depths = [int(r["queue_depth"] or 0) for r in rows]

    t0_ns = dq_ns_list[0] if dq_ns_list else 0
    t_rel_s = [(t - t0_ns) / 1e9 for t in dq_ns_list]
    span_s = (dq_ns_list[-1] - dq_ns_list[0]) / 1e9 if raw_n >= 2 and dq_ns_list[-1] > dq_ns_list[0] else 0.0
    raw_dq_fps = ((raw_n - 1) / span_s) if span_s > 0 else 0.0

    dq_intervals: List[float] = []
    drv_intervals: List[float] = []
    dq_to_pub: List[float] = []
    gap_points: List[Tuple[float, int]] = []
    drop_points: List[float] = []

    driver_seq_missing = 0
    driver_seq_resets = 0
    max_seq_jump = 1
    csv_v4l2_err = 0
    csv_overflow = 0
    csv_marker_bad = 0

    for i, r in enumerate(rows):
        flags = int(r.get("v4l2_flags_hex", "0x0") or "0x0", 16)
        b_used = int(r.get("bytes_used", 0) or 0)
        b_len = int(r.get("buf_length", b_used) or b_used)
        if (flags & V4L2_BUF_FLAG_ERROR) != 0:
            csv_v4l2_err += 1
        if b_used > b_len:
            csv_overflow += 1
        if r.get("marker_ok", "1") == "0":
            csv_marker_bad += 1
        if r["drop_reason"] == "queue_drop_oldest":
            drop_points.append(t_rel_s[i])
        pub_s = r["publish_ns"]
        if pub_s:
            pub_ns = int(pub_s)
            if pub_ns >= dq_ns_list[i]:
                dq_to_pub.append((pub_ns - dq_ns_list[i]) / 1e6)

        if i > 0:
            dq_intervals.append((dq_ns_list[i] - dq_ns_list[i - 1]) / 1e6)
            if drv_ns_list[i] > 0 and drv_ns_list[i - 1] > 0 and drv_ns_list[i] > drv_ns_list[i - 1]:
                drv_intervals.append((drv_ns_list[i] - drv_ns_list[i - 1]) / 1e6)
            g_prev = int(rows[i - 1]["generation"])
            g_cur = int(r["generation"])
            s_prev = int(rows[i - 1]["sequence"])
            s_cur = int(r["sequence"])
            if g_cur == g_prev:
                if s_cur <= s_prev:
                    driver_seq_resets += 1
                else:
                    delta = s_cur - s_prev
                    if delta > 1:
                        driver_seq_missing += (delta - 1)
                        gap_points.append((t_rel_s[i], delta - 1))
                        if delta > max_seq_jump:
                            max_seq_jump = delta

    cap_summary = None
    if args.capture_summary and os.path.isfile(args.capture_summary):
        with open(args.capture_summary, "r", encoding="utf-8") as f:
            cap_summary = json.load(f)
        if cap_summary.get("logger_dropped", 0) > 0:
            fail_reasons.append(f"logger_dropped={cap_summary['logger_dropped']}")
        if cap_summary.get("pack_io_error") or cap_summary.get("csv_io_error"):
            fail_reasons.append("io_error_in_capture_summary")
        if cap_summary.get("exit_code", 0) != 0:
            fail_reasons.append(f"capture_exit_code={cap_summary['exit_code']}")

    pack_audit = None
    valid_ratio = None
    valid_fps = None
    valid_fps_label = ""
    if args.pack:
        if not os.path.isfile(args.pack):
            fail_reasons.append(f"pack_missing:{args.pack}")
        else:
            pack_audit = audit_pack(args.pack, args.expected_width, args.expected_height, args.expected_fmt)
            if not pack_audit["header_ok"]:
                fail_reasons.append("pack_bad_header")
            if pack_audit["truncated"] > 0:
                fail_reasons.append(f"pack_truncated={pack_audit['truncated']}")
            if pack_audit["bad_magic"] > 0:
                fail_reasons.append(f"pack_bad_magic={pack_audit['bad_magic']}")
            if pack_audit["crc_bad"] > 0:
                fail_reasons.append(f"pack_crc_bad={pack_audit['crc_bad']}")
            if pack_audit["records"] == 0:
                fail_reasons.append("pack_zero_records")
                valid_ratio = 0.0
            else:
                valid_ratio = pack_audit["valid_decoded"] / float(pack_audit["records"])
                if valid_ratio < args.min_valid_ratio:
                    fail_reasons.append(
                        f"valid_decoded_ratio({valid_ratio:.4f})<min({args.min_valid_ratio:.4f})"
                    )
                if span_s > 0:
                    save_every = cap_summary.get("save_every", 1) if cap_summary else 1
                    if save_every == 1 and pack_audit["records"] >= raw_n - drop_counts.get("queue_drop_oldest", 0) - 2:
                        valid_fps = pack_audit["valid_decoded"] / span_s
                        valid_fps_label = "full_decode_span"
                    else:
                        valid_fps = raw_dq_fps * valid_ratio
                        valid_fps_label = f"estimated_from_sample(save_every={save_every})"

    dq_dist = summarize_dist(dq_intervals)
    drv_dist = summarize_dist(drv_intervals)
    pub_dist = summarize_dist(dq_to_pub)
    size_dist = summarize_dist([float(b) for b in sizes_bytes])

    run_id = rows[0]["run_id"] if rows else os.path.basename(args.out_dir)
    report = {
        "run_id": run_id,
        "pass": (len(fail_reasons) == 0),
        "fail_reasons": fail_reasons,
        "raw_dequeued": raw_n,
        "clock_ids": clock_ids,
        "stamp_kinds": stamp_kinds,
        "span_sec": span_s,
        "raw_dq_fps": raw_dq_fps,
        "driver_seq_missing": driver_seq_missing,
        "driver_seq_resets": driver_seq_resets,
        "max_seq_jump": max_seq_jump,
        "queue_drop_oldest": drop_counts.get("queue_drop_oldest", 0),
        "shutdown_unconsumed": drop_counts.get("shutdown_unconsumed", 0),
        "csv_v4l2_error_flags": csv_v4l2_err,
        "csv_bytes_overflow": csv_overflow,
        "csv_marker_bad": csv_marker_bad,
        "drop_reason_counts": dict(drop_counts),
        "dq_interval_ms": dq_dist,
        "driver_interval_ms": drv_dist,
        "dq_to_publish_ms": pub_dist,
        "frame_bytes": size_dist,
        "valid_decoded_ratio": valid_ratio,
        "valid_fps": valid_fps,
        "valid_fps_label": valid_fps_label,
        "pack_audit": (
            {k: v for k, v in pack_audit.items() if k != "valid_bytes"}
            if pack_audit is not None else None
        ),
        "capture_summary": cap_summary,
    }

    with open(os.path.join(args.out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
        f.write("\n")

    write_summary_md(os.path.join(args.out_dir, "summary.md"), report)

    if not args.no_plots and raw_n > 0:
        make_plots(args.out_dir, dq_intervals, t_rel_s, sizes_kb, queue_depths,
                   gap_points, drop_points, dq_dist)

    print(f"[ANALYZE] verdict={'PASS' if report['pass'] else 'FAIL'} "
          f"raw={raw_n} raw_fps={raw_dq_fps:.2f} "
          f"drv_miss={driver_seq_missing} q_drop={report['queue_drop_oldest']} "
          f"p99_ms={dq_dist['p99'] if dq_dist['p99'] is not None else 'NA'} (N={dq_dist['n']})")
    if pack_audit is not None:
        print(f"[PACK] records={pack_audit['records']} valid_single={pack_audit['valid_decoded']} "
              f"ratio={valid_ratio:.4f} imdecode_incl_merged={pack_audit['valid_decoded_any_marker']} "
              f"valid_under_4k={pack_audit['valid_under_4k']} crc_bad={pack_audit['crc_bad']} "
              f"bad_soi={pack_audit['bad_soi']} bad_eoi={pack_audit['bad_eoi']} "
              f"multi_frame={pack_audit['multi_frame_buffers']} "
              f"decode_fail={pack_audit['decode_fail']} wrong_dim={pack_audit['wrong_dimensions']}")
    if fail_reasons:
        print(f"[FAIL REASONS] {', '.join(fail_reasons)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
