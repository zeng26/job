#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline CPU-only self-test for W01 scaffold (no camera required).

Verifies:
1. w01_analyze.py accepts clean JPEG frames including <4 KiB valid solid-color
   JPEG and trailing 0x00 UVC padding (no blind 4 KiB threshold!).
2. w01_analyze.py strictly detects and returns FAIL on 1B/18B fragments,
   SOI/EOI-intact corrupt body, wrong resolution, V4L2_BUF_FLAG_ERROR,
   bytes_used > buf_length, and CRC32 mismatch.
3. w01_analyze.py separates driver_seq_missing (inline-stall) from
   queue_drop_oldest (slow-consumer) and computes exact ceil(0.99 * N) P99.
4. w01_capture exits non-zero on missing device (1) and invalid CLI args (2).
"""

import csv
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import zlib

import cv2
import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ANALYZER = os.path.join(REPO_ROOT, "bench", "w01_analyze.py")
CAPTURE_BIN = os.environ.get("CAP_BIN", os.path.join(REPO_ROOT, "build", "capture", "w01_capture"))

PACK_FILE_HDR = struct.Struct("<8sIIII")
PACK_REC_HDR = struct.Struct("<4sIIIIIQII")
MJPG_FOURCC = int.from_bytes(b"MJPG", "little")
V4L2_BUF_FLAG_ERROR = 0x00000040

CSV_HEADER = [
    "run_id", "source", "generation", "sequence", "trigger_id",
    "clock_id", "stamp_kind", "driver_ns", "dq_ns", "paired_id",
    "queue_depth", "infer_end_ns", "publish_ns", "drop_reason",
    "buf_index", "buf_length", "bytes_used", "v4l2_flags_hex",
    "seq_delta", "seq_reset", "marker_ok", "consumer_delay_ms",
]


def make_jpeg(w: int, h: int, solid: bool = False, quality: int = 85) -> bytes:
    if solid:
        img = np.full((h, w, 3), 128, dtype=np.uint8)
    else:
        img = np.zeros((h, w, 3), dtype=np.uint8)
        cv2.rectangle(img, (20, 20), (w - 20, h - 20), (20, 180, 240), -1)
        cv2.putText(img, f"{w}x{h}", (40, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (255, 255, 255), 3)
    params = [int(cv2.IMWRITE_JPEG_QUALITY), quality]
    if solid:
        params += [int(cv2.IMWRITE_JPEG_OPTIMIZE), 1]
    ok, enc = cv2.imencode(".jpg", img, params)
    assert ok
    return enc.tobytes()


def write_pack(path: str, records, w: int = 640, h: int = 480) -> None:
    with open(path, "wb") as f:
        f.write(PACK_FILE_HDR.pack(b"MJPGPK01", 1, w, h, MJPG_FOURCC))
        for seq, flags, payload, buf_len, crc_override in records:
            crc = (zlib.crc32(payload) & 0xFFFFFFFF) if crc_override is None else crc_override
            f.write(PACK_REC_HDR.pack(
                b"FRM1", 1, seq, flags, len(payload), buf_len,
                1_000_000_000 + seq * 33_333_333, crc, 1
            ))
            f.write(payload)


def write_csv(path: str, rows) -> None:
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        w.writerows(rows)


def run_analyzer(csv_path, out_dir, pack_path="", min_ratio=0.95):
    cmd = [
        sys.executable, ANALYZER,
        "--csv", csv_path,
        "--out-dir", out_dir,
        "--expected-width", "640",
        "--expected-height", "480",
        "--expected-fmt", "MJPG",
        "--min-frames", "1",
        "--min-valid-ratio", str(min_ratio),
    ]
    if pack_path:
        cmd += ["--pack", pack_path]
    return subprocess.run(cmd, capture_output=True, text=True)


def test_clean_including_tiny_and_padded(tmp: str) -> None:
    tiny = make_jpeg(640, 480, solid=True, quality=5)
    assert len(tiny) < 4096, f"Expected tiny valid JPEG < 4096 B, got {len(tiny)}"
    padded = make_jpeg(640, 480, solid=False, quality=80) + b"\x00\x00\x00\x00"
    normal = make_jpeg(640, 480, solid=False, quality=85)

    payloads = [tiny, padded] + [normal] * 8
    records = [(i, 0x2000, p, 614400, None) for i, p in enumerate(payloads)]
    pack_path = os.path.join(tmp, "clean.mjpgpack")
    write_pack(pack_path, records)

    csv_path = os.path.join(tmp, "clean.csv")
    base = 10_000_000_000
    rows = []
    for i, p in enumerate(payloads):
        dq = base + i * 33_000_000
        rows.append([
            "t_clean", "cam0", 1, i, "", "monotonic", "driver_eof",
            dq - 1_000_000, dq, "", 1, "", dq + 500_000, "",
            i % 4, 614400, len(p), "0x2000", 1, 0, 1, 0,
        ])
    write_csv(csv_path, rows)

    out_dir = os.path.join(tmp, "out_clean")
    res = run_analyzer(csv_path, out_dir, pack_path, min_ratio=1.0)
    assert res.returncode == 0, f"Expected PASS, got {res.returncode}\n{res.stdout}\n{res.stderr}"
    summary = json.load(open(os.path.join(out_dir, "summary.json"), encoding="utf-8"))
    pa = summary["pack_audit"]
    assert pa["records"] == 10
    assert pa["valid_decoded"] == 10
    assert pa["valid_under_4k"] == 1, pa
    assert os.path.isfile(os.path.join(out_dir, "dq_interval_hist.png"))
    assert os.path.isfile(os.path.join(out_dir, "timeline.png"))
    print(f"[PASS] Test 1: clean pack (incl. valid {len(tiny)}B JPEG + trailing 0x00 pad)")


def test_corrupt_pack_rejected(tmp: str) -> None:
    good = make_jpeg(640, 480)
    wrong_dim = make_jpeg(320, 240)
    corrupt_body = b"\xff\xd8" + b"\x11\x22\x33\x44" * 20 + b"\xff\xd9"
    records = [
        (0, 0x2000, good, 614400, None),            # valid
        (1, 0x2000, b"\xaa", 614400, None),         # 1B bad_soi + bad_eoi
        (2, 0x2000, b"\xff\xd8" + b"\x00" * 16, 614400, None),  # 18B bad_eoi
        (3, 0x2000, wrong_dim, 614400, None),       # wrong_dimensions
        (4, 0x2000, corrupt_body, 614400, None),    # decode_fail
        (5, 0x2000 | V4L2_BUF_FLAG_ERROR, good, 614400, None),  # v4l2_error_flag
        (6, 0x2000, good, 100, None),               # bytes_overflow
        (7, 0x2000, good, 614400, 0xDEADBEEF),      # crc_bad
        (8, 0x2000, good + good, 614400, None),     # concatenated multi-frame JPEG
    ]
    pack_path = os.path.join(tmp, "bad.mjpgpack")
    write_pack(pack_path, records)

    csv_path = os.path.join(tmp, "bad.csv")
    base = 10_000_000_000
    rows = [
        ["t_bad", "cam0", 1, i, "", "monotonic", "driver_eof",
         base + i * 33_000_000, base + i * 33_000_000, "", 1, "",
         base + i * 33_000_000 + 100_000, "", i % 4, 614400, len(r[2]),
         f"0x{r[1]:x}", 1, 0, 1, 0]
        for i, r in enumerate(records)
    ]
    write_csv(csv_path, rows)

    out_dir = os.path.join(tmp, "out_bad")
    res = run_analyzer(csv_path, out_dir, pack_path, min_ratio=0.95)
    assert res.returncode != 0, "Expected non-zero FAIL on corrupt pack"
    pa = json.load(open(os.path.join(out_dir, "summary.json"), encoding="utf-8"))["pack_audit"]
    assert pa["records"] == 9, pa
    assert pa["valid_decoded"] == 1, pa
    assert pa["multi_frame_buffers"] == 1, pa
    assert pa["bad_soi"] == 1, pa
    assert pa["bad_eoi"] == 2, pa
    assert pa["wrong_dimensions"] == 1, pa
    assert pa["decode_fail"] == 1, pa
    assert pa["v4l2_error_flags"] == 1, pa
    assert pa["bytes_overflow"] == 1, pa
    assert pa["crc_bad"] == 1, pa
    print("[PASS] Test 2: corrupt pack strictly flagged every anomaly and exited non-zero")


def test_gap_vs_queue_drop_and_p99(tmp: str) -> None:
    base = 20_000_000_000
    # Slow consumer: contiguous sequences 0..99, 10 queue_drop_oldest evictions
    slow_rows = []
    for i in range(100):
        dq = base + i * 33_000_000
        dropped = (i % 10 == 5)
        slow_rows.append([
            "t_slow", "cam0", 1, i, "", "monotonic", "driver_eof",
            dq, dq, "", 4 if dropped else 2, "", "" if dropped else dq + 55_000_000,
            "queue_drop_oldest" if dropped else "", i % 4, 614400, 20000, "0x2000", 1, 0, 1, 50,
        ])
    slow_csv = os.path.join(tmp, "slow.csv")
    write_csv(slow_csv, slow_rows)
    res_s = run_analyzer(slow_csv, os.path.join(tmp, "out_slow"))
    assert res_s.returncode == 0
    s = json.load(open(os.path.join(tmp, "out_slow", "summary.json"), encoding="utf-8"))
    assert s["driver_seq_missing"] == 0 and s["queue_drop_oldest"] == 10, s

    # Inline stall: sequence jumps by 2 every step (100 intervals, last one 200 ms for P99 check)
    stall_rows = []
    t = base
    for i in range(101):
        if i > 0:
            t += 200_000_000 if i == 100 else 50_000_000
        stall_rows.append([
            "t_stall", "cam0", 1, i * 2, "", "monotonic", "driver_eof",
            t, t, "", 0, "", t + 50_000_000, "", i % 4, 614400, 20000, "0x2000", 2 if i > 0 else 1, 0, 1, 0,
        ])
    stall_csv = os.path.join(tmp, "stall.csv")
    write_csv(stall_csv, stall_rows)
    res_i = run_analyzer(stall_csv, os.path.join(tmp, "out_stall"))
    assert res_i.returncode == 0
    st = json.load(open(os.path.join(tmp, "out_stall", "summary.json"), encoding="utf-8"))
    assert st["driver_seq_missing"] == 100 and st["queue_drop_oldest"] == 0, st
    # For N=100, ceil(0.99 * 100) = 99 (0-indexed 98) -> 50.0 ms; max -> 200.0 ms
    assert st["dq_interval_ms"]["n"] == 100
    assert math.isclose(st["dq_interval_ms"]["p99"], 50.0, abs_tol=1e-6), st["dq_interval_ms"]
    assert math.isclose(st["dq_interval_ms"]["max"], 200.0, abs_tol=1e-6), st["dq_interval_ms"]
    print("[PASS] Test 3: driver_seq_missing vs queue_drop_oldest & ceil(0.99*N) P99 exact")


def test_capture_binary_fail_codes() -> None:
    if not os.path.isfile(CAPTURE_BIN):
        print(f"[SKIP] Test 4: {CAPTURE_BIN} not built yet")
        return
    r_cli = subprocess.run([CAPTURE_BIN, "--bad-flag"], capture_output=True, text=True)
    assert r_cli.returncode == 2, f"Expected exit 2 for bad CLI flag, got {r_cli.returncode}"
    with tempfile.NamedTemporaryFile(suffix=".csv", delete=False) as tf:
        tmp_csv = tf.name
    try:
        r_dev = subprocess.run(
            [CAPTURE_BIN, "--dev", "/dev/nonexistent_video_999", "--csv-out", tmp_csv, "--duration", "1"],
            capture_output=True, text=True,
        )
        assert r_dev.returncode == 1, f"Expected exit 1 for missing device, got {r_dev.returncode}"
    finally:
        if os.path.exists(tmp_csv):
            os.unlink(tmp_csv)
    print("[PASS] Test 4: w01_capture exits 2 on bad CLI and 1 on missing device")


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="w01_selftest_") as tmp:
        test_clean_including_tiny_and_padded(tmp)
        test_corrupt_pack_rejected(tmp)
        test_gap_vs_queue_drop_and_p99(tmp)
    test_capture_binary_fail_codes()
    print("\nALL W01 OFFLINE SELF-TESTS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
