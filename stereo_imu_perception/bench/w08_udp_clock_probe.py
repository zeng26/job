#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Host-side UDP cross-clock RTT probe client for W08 (Host QPC vs Board CLOCK_MONOTONIC)."""

import argparse
import csv
import os
import socket
import struct
import sys
import time

MAGIC = 0x57303843  # "W08C"
PKT_FMT = "<IIQQ"
PKT_SIZE = struct.calcsize(PKT_FMT)


def measure_clock_res_ns(fn, loops: int = 2000) -> int:
    deltas = []
    prev = fn()
    for _ in range(loops):
        cur = fn()
        if cur > prev:
            deltas.append(cur - prev)
            prev = cur
            if len(deltas) >= 200:
                break
    return min(deltas) if deltas else -1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--board-ip", required=True)
    ap.add_argument("--port", type=int, default=9208)
    ap.add_argument("--duration-s", type=float, default=120.0)
    ap.add_argument("--rate-hz", type=float, default=5.0)
    ap.add_argument("--timeout-s", type=float, default=0.5)
    ap.add_argument("--out-csv", required=True)
    args = ap.parse_args()

    perf_res = measure_clock_res_ns(time.perf_counter_ns)
    mono_res = measure_clock_res_ns(time.monotonic_ns)
    print(f"[CLOCK] host perf_counter_ns min_step={perf_res} ns | monotonic_ns min_step={mono_res} ns")
    # Use perf_counter_ns (Windows QPC, ~100 ns) when monotonic_ns is coarse (>100 us).
    if perf_res > 0 and (mono_res <= 0 or mono_res > 100_000):
        clk_fn = time.perf_counter_ns
        clk_name = "host_perf_counter_qpc"
    else:
        clk_fn = time.monotonic_ns
        clk_name = "host_monotonic"
    print(f"[CLOCK] selected={clk_name}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(args.timeout_s)
    addr = (args.board_ip, args.port)

    interval_s = 1.0 / args.rate_hz
    t_start = clk_fn()
    deadline_ns = t_start + int(args.duration_s * 1e9)
    next_send_ns = t_start

    rows = []
    timeouts = 0
    seq = 0

    try:
        while clk_fn() < deadline_ns:
            now_ns = clk_fn()
            if now_ns < next_send_ns:
                rem = (next_send_ns - now_ns) / 1e9
                if rem > 0.002:
                    time.sleep(rem - 0.001)
                continue

            pkt = struct.pack(PKT_FMT, MAGIC, 1, seq, 0)
            tx_ns = clk_fn()
            sock.sendto(pkt, addr)
            try:
                resp, _ = sock.recvfrom(PKT_SIZE)
                rx_ns = clk_fn()
                if len(resp) == PKT_SIZE:
                    r_magic, r_gen, r_seq, board_ns = struct.unpack(PKT_FMT, resp)
                    if r_magic == MAGIC and r_seq == seq and rx_ns >= tx_ns:
                        rows.append((r_gen, r_seq, tx_ns, board_ns, rx_ns, clk_name))
            except socket.timeout:
                timeouts += 1

            seq += 1
            next_send_ns += int(interval_s * 1e9)
            if seq % 100 == 0 and rows:
                rtt_us = (rows[-1][4] - rows[-1][2]) / 1000.0
                print(f"[PROBE] sent={seq} ok={len(rows)} timeouts={timeouts} last_rtt_us={rtt_us:.1f}")
    finally:
        sock.close()

    os.makedirs(os.path.dirname(os.path.abspath(args.out_csv)), exist_ok=True)
    with open(args.out_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["generation", "seq", "host_tx_ns", "mcu_ts_ns", "host_rx_ns", "note"])
        w.writerows(rows)

    rtts_us = sorted((r[4] - r[2]) / 1000.0 for r in rows)
    if rtts_us:
        p50 = rtts_us[len(rtts_us) // 2]
        p99 = rtts_us[max(0, int((0.99 * len(rtts_us)) + 0.999999) - 1)]
        print(
            f"[DONE] sent={seq} ok={len(rows)} timeouts={timeouts} "
            f"rtt_us min={rtts_us[0]:.1f} p50={p50:.1f} p99={p99:.1f} max={rtts_us[-1]:.1f}"
        )
    else:
        print(f"[FAIL] sent={seq} ok=0 timeouts={timeouts}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
