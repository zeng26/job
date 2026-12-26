#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W16 memory-path benchmark: copy count, bytes moved, latency, and process CPU%.

Compares 5 real host->GPU->host paths on RTX 5060 (all after JPEG decode):
  1. cpu_pageable       : CPU letterbox + pageable f32 H2D (driver bounce) + default stream + pageable D2H
  2. cpu_pinned_stage   : CPU letterbox + pinned f32 memcpy + pinned H2D + custom stream + pinned D2H
  3. gpu_u8_pinned_stage: pinned u8 BGR memcpy + pinned H2D + fused CUDA kernel + custom stream + pinned D2H
  4. gpu_u8_host_reg    : per-frame cudaHostRegister (0 CPU staging memcpy) + H2D + fused kernel + unregister
  5. gpu_u8_prereg_ring : pre-registered pinned ring (0 CPU staging memcpy, 0 per-frame pin syscall) + H2D + fused kernel
"""

import argparse
import ctypes
import json
import math
import os
import resource
import sys
import time

import cv2
import numpy as np
import tensorrt as trt
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from w14_infer_replay import letterbox, load_valid_mjpgpack_frames, postprocess_yolov8
from w15_cuda_preproc_bench import load_cuda_lib


def summarize(vals):
    n = len(vals)
    if n == 0:
        return {"count": 0, "mean_ms": 0.0, "p50_ms": 0.0, "p95_ms": 0.0, "p99_ms": 0.0, "max_ms": 0.0}
    s = sorted(vals)
    def pct(q):
        idx = int(math.ceil(q * n))
        return s[max(0, min(n - 1, idx - 1))]
    return {
        "count": n,
        "mean_ms": sum(s) / n,
        "p50_ms": pct(0.50),
        "p95_ms": pct(0.95),
        "p99_ms": pct(0.99),
        "max_ms": s[-1],
    }


def load_cudart():
    for cand in ("libcudart.so.12", "libcudart.so"):
        try:
            lib = ctypes.CDLL(cand)
            lib.cudaHostRegister.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint]
            lib.cudaHostRegister.restype = ctypes.c_int
            lib.cudaHostUnregister.argtypes = [ctypes.c_void_p]
            lib.cudaHostUnregister.restype = ctypes.c_int
            return lib
        except OSError:
            continue
    raise RuntimeError("libcudart not found")


def cpu_time_s():
    ru = resource.getrusage(resource.RUSAGE_SELF)
    return ru.ru_utime + ru.ru_stime


def probe_dmabuf_attrs():
    libcuda = ctypes.CDLL("libcuda.so.1")
    libcuda.cuInit(0)
    dev = ctypes.c_int()
    libcuda.cuDeviceGet(ctypes.byref(dev), 0)
    attrs = {}
    for name, aid in [
        ("integrated", 18),
        ("can_map_host_memory", 19),
        ("async_engine_count", 40),
        ("unified_addressing", 41),
        ("host_register_supported", 99),
        ("posix_fd_handle_supported", 103),
        ("read_only_host_register_supported", 113),
        ("mempool_supported_handle_types", 119),
        ("dma_buf_supported", 124),
    ]:
        v = ctypes.c_int()
        rc = libcuda.cuDeviceGetAttribute(ctypes.byref(v), aid, dev)
        attrs[name] = {"attr_id": aid, "rc": rc, "value": v.value}
    return {
        "dev_dri_present": os.path.exists("/dev/dri"),
        "dev_dma_heap_present": os.path.exists("/dev/dma_heap"),
        "dev_dxg_present": os.path.exists("/dev/dxg"),
        "dev_video0_present": os.path.exists("/dev/video0"),
        "cuda_attrs": attrs,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--so-path", required=True)
    ap.add_argument("--engine", required=True)
    ap.add_argument("--pack", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--max-frames", type=int, default=135)
    ap.add_argument("--loops", type=int, default=6)
    ap.add_argument("--warmup", type=int, default=20)
    ap.add_argument("--conf-thr", type=float, default=0.25)
    args = ap.parse_args()

    env_audit = probe_dmabuf_attrs()
    cuda_fn = load_cuda_lib(args.so_path)
    cudart = load_cudart()

    frames, skipped = load_valid_mjpgpack_frames(args.pack, max_frames=args.max_frames)
    bgr_list = [np.ascontiguousarray(cv2.imdecode(np.frombuffer(fr["payload"], dtype=np.uint8), cv2.IMREAD_COLOR))
                for fr in frames]
    h, w = bgr_list[0].shape[:2]
    scale = min(640 / w, 640 / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    pad_x, pad_y = (640 - nw) // 2, (640 - nh) // 2

    u8_mb = (h * w * 3) / (1024.0 * 1024.0)
    f32_mb = (1 * 3 * 640 * 640 * 4) / (1024.0 * 1024.0)
    pad_mb = (640 * 640 * 3) / (1024.0 * 1024.0)
    out_mb = (1 * 84 * 8400 * 4) / (1024.0 * 1024.0)

    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    with open(args.engine, "rb") as f:
        engine = runtime.deserialize_cuda_engine(f.read())
    ctx = engine.create_execution_context()

    d_in = torch.empty((1, 3, 640, 640), dtype=torch.float32, device="cuda")
    d_out = torch.empty((1, 84, 8400), dtype=torch.float32, device="cuda")
    d_bgr = torch.empty((h, w, 3), dtype=torch.uint8, device="cuda")
    ctx.set_tensor_address("images", d_in.data_ptr())
    ctx.set_tensor_address("output0", d_out.data_ptr())

    h_in_pin = torch.empty((1, 3, 640, 640), dtype=torch.float32, pin_memory=True)
    h_in_pin_np = h_in_pin.numpy()
    h_bgr_pin = torch.empty((h, w, 3), dtype=torch.uint8, pin_memory=True)
    h_bgr_pin_np = h_bgr_pin.numpy()
    h_out_pin = torch.empty((1, 84, 8400), dtype=torch.float32, pin_memory=True)
    h_out_pin_np = h_out_pin.numpy()

    # Pre-populated ring of pinned slots simulating a pre-registered zero-copy capture pool.
    ring_n = 4
    ring_t = [torch.empty((h, w, 3), dtype=torch.uint8, pin_memory=True) for _ in range(ring_n)]
    for k in range(ring_n):
        np.copyto(ring_t[k].numpy(), bgr_list[k % len(bgr_list)])

    def_stream = torch.cuda.default_stream()
    stream = torch.cuda.Stream()

    # Verify per-frame cudaHostRegister support explicitly before timing
    probe_arr = bgr_list[0].copy()
    rc_reg = cudart.cudaHostRegister(ctypes.c_void_p(probe_arr.ctypes.data), probe_arr.nbytes, 0)
    rc_unreg = cudart.cudaHostUnregister(ctypes.c_void_p(probe_arr.ctypes.data)) if rc_reg == 0 else -1
    host_reg_ok = (rc_reg == 0 and rc_unreg == 0)
    env_audit["per_frame_cuda_host_register_probe"] = {"register_rc": rc_reg, "unregister_rc": rc_unreg, "ok": host_reg_ok}
    print(f"[PROBE] cudaHostRegister rc={rc_reg} unregister_rc={rc_unreg} ok={host_reg_ok}")

    total_iters = len(bgr_list) * args.loops

    def run_bench(name, step_fn, accounting):
        for i in range(args.warmup):
            step_fn(i)
        lat_ms = []
        rss_before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        c0 = cpu_time_s()
        w0 = time.perf_counter_ns()
        for i in range(total_iters):
            t0 = time.perf_counter_ns()
            step_fn(i)
            t1 = time.perf_counter_ns()
            lat_ms.append((t1 - t0) / 1e6)
        w1 = time.perf_counter_ns()
        c1 = cpu_time_s()
        rss_after = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        wall_s = (w1 - w0) / 1e9
        cpu_s = c1 - c0
        cpu_pct = 100.0 * cpu_s / wall_s if wall_s > 0 else 0.0
        fps = total_iters / wall_s if wall_s > 0 else 0.0
        st = summarize(lat_ms)
        print(
            f"[W16] {name:20s} | N={total_iters} wall={wall_s:.2f}s fps={fps:.1f} "
            f"cpu={cpu_pct:.1f}% | p50={st['p50_ms']:.2f} p99={st['p99_ms']:.2f} max={st['max_ms']:.2f} ms | "
            f"cpu_cpy={accounting['cpu_mb']:.2f}MB pcie={accounting['pcie_mb']:.2f}MB bounce={accounting['bounce_mb']:.2f}MB"
        )
        return {
            "name": name,
            "iterations": total_iters,
            "wall_s": wall_s,
            "cpu_s": cpu_s,
            "cpu_pct_one_core": cpu_pct,
            "fps": fps,
            "rss_before_kb": rss_before,
            "rss_after_kb": rss_after,
            "latency_ms": st,
            "accounting": accounting,
        }

    def s_cpu_pageable(i):
        img = bgr_list[i % len(bgr_list)]
        inp, sc, px, py = letterbox(img, 640)
        d_in.copy_(torch.from_numpy(inp), non_blocking=False)
        ctx.execute_async_v3(stream_handle=def_stream.cuda_stream)
        def_stream.synchronize()
        out = d_out.cpu().numpy()
        postprocess_yolov8(out, sc, px, py, w, h, conf_thr=args.conf_thr)

    def s_cpu_pinned(i):
        img = bgr_list[i % len(bgr_list)]
        inp, sc, px, py = letterbox(img, 640)
        np.copyto(h_in_pin_np, inp)
        with torch.cuda.stream(stream):
            d_in.copy_(h_in_pin, non_blocking=True)
            ctx.execute_async_v3(stream_handle=stream.cuda_stream)
            h_out_pin.copy_(d_out, non_blocking=True)
        stream.synchronize()
        postprocess_yolov8(h_out_pin_np, sc, px, py, w, h, conf_thr=args.conf_thr)

    def s_gpu_u8_staged(i):
        img = bgr_list[i % len(bgr_list)]
        np.copyto(h_bgr_pin_np, img)
        with torch.cuda.stream(stream):
            d_bgr.copy_(h_bgr_pin, non_blocking=True)
            cuda_fn(ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                    ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                    ctypes.c_void_p(stream.cuda_stream))
            ctx.execute_async_v3(stream_handle=stream.cuda_stream)
            h_out_pin.copy_(d_out, non_blocking=True)
        stream.synchronize()
        postprocess_yolov8(h_out_pin_np, scale, pad_x, pad_y, w, h, conf_thr=args.conf_thr)

    def s_gpu_u8_host_reg(i):
        img = bgr_list[i % len(bgr_list)]
        ptr = ctypes.c_void_p(img.ctypes.data)
        rc = cudart.cudaHostRegister(ptr, img.nbytes, 0)
        if rc != 0:
            raise RuntimeError(f"cudaHostRegister failed rc={rc}")
        try:
            t_view = torch.from_numpy(img)
            with torch.cuda.stream(stream):
                d_bgr.copy_(t_view, non_blocking=True)
                cuda_fn(ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                        ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                        ctypes.c_void_p(stream.cuda_stream))
                ctx.execute_async_v3(stream_handle=stream.cuda_stream)
                h_out_pin.copy_(d_out, non_blocking=True)
            stream.synchronize()
        finally:
            cudart.cudaHostUnregister(ptr)
        postprocess_yolov8(h_out_pin_np, scale, pad_x, pad_y, w, h, conf_thr=args.conf_thr)

    def s_gpu_u8_prereg_ring(i):
        slot = ring_t[i % ring_n]
        with torch.cuda.stream(stream):
            d_bgr.copy_(slot, non_blocking=True)
            cuda_fn(ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                    ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                    ctypes.c_void_p(stream.cuda_stream))
            ctx.execute_async_v3(stream_handle=stream.cuda_stream)
            h_out_pin.copy_(d_out, non_blocking=True)
        stream.synchronize()
        postprocess_yolov8(h_out_pin_np, scale, pad_x, pad_y, w, h, conf_thr=args.conf_thr)

    results = [
        run_bench("cpu_pageable", s_cpu_pageable, {
            "cpu_copies": 2, "cpu_mb": pad_mb + f32_mb,
            "pcie_copies": 2, "pcie_mb": f32_mb + out_mb,
            "bounce_mb": f32_mb + out_mb,
        }),
        run_bench("cpu_pinned_stage", s_cpu_pinned, {
            "cpu_copies": 3, "cpu_mb": pad_mb + f32_mb + f32_mb,
            "pcie_copies": 2, "pcie_mb": f32_mb + out_mb,
            "bounce_mb": 0.0,
        }),
        run_bench("gpu_u8_pinned_stage", s_gpu_u8_staged, {
            "cpu_copies": 1, "cpu_mb": u8_mb,
            "pcie_copies": 2, "pcie_mb": u8_mb + out_mb,
            "bounce_mb": 0.0,
        }),
    ]
    if host_reg_ok:
        results.append(run_bench("gpu_u8_host_reg", s_gpu_u8_host_reg, {
            "cpu_copies": 0, "cpu_mb": 0.0,
            "pcie_copies": 2, "pcie_mb": u8_mb + out_mb,
            "bounce_mb": 0.0,
        }))
    results.append(run_bench("gpu_u8_prereg_ring", s_gpu_u8_prereg_ring, {
        "cpu_copies": 0, "cpu_mb": 0.0,
        "pcie_copies": 2, "pcie_mb": u8_mb + out_mb,
        "bounce_mb": 0.0,
    }))

    os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
    with open(args.out_json, "w", encoding="utf-8") as f:
        json.dump({
            "resolution": [w, h],
            "frames_unique": len(bgr_list),
            "loops": args.loops,
            "skipped_pack": skipped,
            "u8_mb": u8_mb,
            "f32_mb": f32_mb,
            "pad_mb": pad_mb,
            "out_mb": out_mb,
            "env_audit": env_audit,
            "paths": results,
        }, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
