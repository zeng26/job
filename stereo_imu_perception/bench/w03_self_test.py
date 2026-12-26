#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline CPU-only self-test for W03 dual-stream capture & queue isolation.
"""

import json
import os
import struct
import subprocess
import sys
import tempfile
import zlib

import cv2
import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DUAL_BIN = os.environ.get("DUAL_BIN", os.path.join(REPO_ROOT, "build", "capture", "w03_dual_capture"))
ANALYZER = os.path.join(REPO_ROOT, "bench", "w03_analyze.py")

PACK_FILE_HDR = struct.Struct("<8sIIII")
PACK_REC_HDR = struct.Struct("<4sIIIIIQII")
MJPG_FOURCC = int.from_bytes(b"MJPG", "little")


def write_synth_pack(path: str, n_frames: int = 80, color=(40, 160, 220)) -> None:
    img = np.full((480, 640, 3), color, dtype=np.uint8)
    cv2.putText(img, "W03", (40, 240), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (255, 255, 255), 3)
    ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    assert ok
    payload = enc.tobytes()
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    with open(path, "wb") as f:
        f.write(PACK_FILE_HDR.pack(b"MJPGPK01", 1, 640, 480, MJPG_FOURCC))
        for i in range(n_frames):
            f.write(PACK_REC_HDR.pack(b"FRM1", 1, i, 0x12001, len(payload), 614400,
                                       1_000_000_000 + i * 40_000_000, crc, 1))
            f.write(payload)


def main() -> int:
    assert os.path.isfile(DUAL_BIN), f"Missing binary: {DUAL_BIN}"
    with tempfile.TemporaryDirectory(prefix="w03_selftest_") as tmp:
        left_pack = os.path.join(tmp, "left.mjpgpack")
        right_pack = os.path.join(tmp, "right.mjpgpack")
        write_synth_pack(left_pack, 80, (40, 160, 220))
        write_synth_pack(right_pack, 80, (220, 80, 60))

        # Test 1: Same-device guard must return exit 2
        r_dup = subprocess.run([
            DUAL_BIN, "--left", "v4l2:/dev/video0", "--right", "v4l2:/dev/video0",
            "--csv-out", os.path.join(tmp, "dup.csv"), "--duration", "1",
        ], capture_output=True, text=True)
        assert r_dup.returncode == 2, f"Expected exit 2 on duplicate device, got {r_dup.returncode}"
        print("[PASS] Test 1: duplicate live V4L2 device rejected with exit 2")

        # Test 2: Dual replay clean
        c_csv = os.path.join(tmp, "clean.csv")
        c_sum = os.path.join(tmp, "clean_sum.json")
        r_clean = subprocess.run([
            DUAL_BIN, "--run-id", "w03_t_clean",
            "--left", f"pack:{left_pack}", "--right", f"pack:{right_pack}",
            "--fps", "25", "--duration", "2", "--queue-cap", "4",
            "--csv-out", c_csv, "--summary-json", c_sum, "--min-frames", "20",
        ], capture_output=True, text=True)
        assert r_clean.returncode == 0, r_clean.stderr + r_clean.stdout
        r_ac = subprocess.run([
            sys.executable, ANALYZER, "--csv", c_csv, "--capture-summary", c_sum,
            "--out-dir", os.path.join(tmp, "out_clean"), "--assert-left-isolated",
        ], capture_output=True, text=True)
        assert r_ac.returncode == 0, r_ac.stderr + r_ac.stdout
        sc = json.load(open(os.path.join(tmp, "out_clean", "summary.json"), encoding="utf-8"))
        assert sc["streams"]["right"]["queue_drop_oldest"] == 0, sc
        assert sc["streams"]["left"]["driver_seq_missing"] == 0, sc
        assert os.path.isfile(os.path.join(tmp, "out_clean", "dual_timeline.png"))
        print(f"[PASS] Test 2: dual replay clean (total_mbps={sc['total_mbps']:.3f})")

        # Test 3: Slow right consumer (80 ms delay @ 25 FPS) must NOT affect left
        i_csv = os.path.join(tmp, "iso.csv")
        i_sum = os.path.join(tmp, "iso_sum.json")
        r_iso = subprocess.run([
            DUAL_BIN, "--run-id", "w03_t_iso",
            "--left", f"pack:{left_pack}", "--right", f"pack:{right_pack}",
            "--fps", "25", "--duration", "3", "--queue-cap", "4",
            "--left-delay-ms", "0", "--right-delay-ms", "80",
            "--csv-out", i_csv, "--summary-json", i_sum, "--min-frames", "20",
        ], capture_output=True, text=True)
        assert r_iso.returncode == 0, r_iso.stderr + r_iso.stdout
        r_ai = subprocess.run([
            sys.executable, ANALYZER, "--csv", i_csv, "--capture-summary", i_sum,
            "--out-dir", os.path.join(tmp, "out_iso"),
            "--assert-left-isolated", "--assert-right-dropping",
        ], capture_output=True, text=True)
        assert r_ai.returncode == 0, r_ai.stderr + r_ai.stdout
        si = json.load(open(os.path.join(tmp, "out_iso", "summary.json"), encoding="utf-8"))
        assert si["streams"]["left"]["queue_drop_oldest"] == 0, si
        assert si["streams"]["left"]["dq_to_publish_ms"]["p99"] < 25.0, si
        assert si["streams"]["right"]["queue_drop_oldest"] > 0, si
        assert si["streams"]["right"]["queue_max_depth"] == 4, si
        print(f"[PASS] Test 3: slow-right isolated (left q_drop=0 pub_p99={si['streams']['left']['dq_to_publish_ms']['p99']:.2f}ms; "
              f"right q_drop={si['streams']['right']['queue_drop_oldest']} q_max=4)")

    print("\nALL W03 OFFLINE SELF-TESTS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
