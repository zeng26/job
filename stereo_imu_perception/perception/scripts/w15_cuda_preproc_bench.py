#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W15 CPU vs GPU CUDA fused preprocessing + pinned/non-default stream benchmark.

Compares 3 execution paths on identical real DV20 frames:
  1. cpu_pageable_def  : CPU OpenCV letterbox + pageable float32 H2D + TRT default stream + pageable D2H
  2. cpu_pinned_stream : CPU OpenCV letterbox + pinned float32 H2D + non-default stream + pinned D2H
  3. gpu_cuda_fused    : Pinned uint8 BGR H2D + fused CUDA kernel + non-default stream + pinned D2H

Reports pixel errors (float & uint8 LSB), detection matching & box-coord restoration error (px),
and stage-by-stage + total latencies (incl. transfers) using nearest-rank P50/P95/P99/Max with N.
"""

import argparse
import ctypes
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import tensorrt as trt
import torch

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "perception", "scripts"))
from w14_infer_replay import letterbox, load_valid_mjpgpack_frames, postprocess_yolov8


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


def box_iou(a, b):
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    ua = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    ub = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    denom = ua + ub - inter
    return inter / denom if denom > 0.0 else 0.0


def match_detections(ref_dets, cand_dets, iou_thr=0.5):
    used = set()
    ious, score_diffs, coord_diffs = [], [], []
    for rc, rs, rx1, ry1, rx2, ry2 in ref_dets:
        best_j, best_iou = -1, -1.0
        for j, (cc, cs, cx1, cy1, cx2, cy2) in enumerate(cand_dets):
            if j in used or cc != rc:
                continue
            ov = box_iou((rx1, ry1, rx2, ry2), (cx1, cy1, cx2, cy2))
            if ov > best_iou:
                best_iou = ov
                best_j = j
        if best_j >= 0 and best_iou >= iou_thr:
            used.add(best_j)
            _cc, cs, cx1, cy1, cx2, cy2 = cand_dets[best_j]
            ious.append(best_iou)
            score_diffs.append(abs(rs - cs))
            coord_diffs.append(max(abs(rx1 - cx1), abs(ry1 - cy1), abs(rx2 - cx2), abs(ry2 - cy2)))
    return len(ious), len(ref_dets), len(cand_dets), ious, score_diffs, coord_diffs


def check_letterbox_roundtrip(w, h, size=640):
    scale = min(size / w, size / h)
    nw = int(round(w * scale))
    nh = int(round(h * scale))
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    orig_box = (w * 0.17, h * 0.23, w * 0.81, h * 0.79)
    # Forward -> inverse
    lb_box = (orig_box[0] * scale + pad_x, orig_box[1] * scale + pad_y,
              orig_box[2] * scale + pad_x, orig_box[3] * scale + pad_y)
    restored = ((lb_box[0] - pad_x) / scale, (lb_box[1] - pad_y) / scale,
                (lb_box[2] - pad_x) / scale, (lb_box[3] - pad_y) / scale)
    return max(abs(a - b) for a, b in zip(orig_box, restored))


def load_cuda_lib(so_path: str):
    lib = ctypes.CDLL(so_path)
    fn = lib.w15_letterbox_bgr_to_nchw_f32
    fn.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_void_p,
    ]
    fn.restype = ctypes.c_int
    return fn


def bench_dataset(name: str, pack_path: str, engine_path: str, cuda_fn, warmup: int, max_frames: int, conf_thr: float):
    frames, skipped = load_valid_mjpgpack_frames(pack_path, max_frames=max_frames)
    if not frames:
        raise RuntimeError(f"No valid frames in {pack_path}")
    bgr_list = []
    for fr in frames:
        img = cv2.imdecode(np.frombuffer(fr["payload"], dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            bgr_list.append(np.ascontiguousarray(img))
    h, w = bgr_list[0].shape[:2]
    scale = min(640 / w, 640 / h)
    nw = int(round(w * scale))
    nh = int(round(h * scale))
    pad_x = (640 - nw) // 2
    pad_y = (640 - nh) // 2

    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    with open(engine_path, "rb") as f:
        engine = runtime.deserialize_cuda_engine(f.read())
    ctx = engine.create_execution_context()

    d_in = torch.empty((1, 3, 640, 640), dtype=torch.float32, device="cuda")
    d_out = torch.empty((1, 84, 8400), dtype=torch.float32, device="cuda")
    d_bgr = torch.empty((h, w, 3), dtype=torch.uint8, device="cuda")
    ctx.set_tensor_address("images", d_in.data_ptr())
    ctx.set_tensor_address("output0", d_out.data_ptr())

    # Pinned staging buffers
    h_in_pin = torch.empty((1, 3, 640, 640), dtype=torch.float32, pin_memory=True)
    h_in_pin_np = h_in_pin.numpy()
    h_bgr_pin = torch.empty((h, w, 3), dtype=torch.uint8, pin_memory=True)
    h_bgr_pin_np = h_bgr_pin.numpy()
    h_out_pin = torch.empty((1, 84, 8400), dtype=torch.float32, pin_memory=True)
    h_out_pin_np = h_out_pin.numpy()

    def_stream = torch.cuda.default_stream()
    nondef_stream = torch.cuda.Stream()

    # 1) Exact pixel & detection agreement check across ALL frames (warm cache outside timing)
    max_abs_err = 0.0
    sum_abs_err = 0.0
    sum_sq_err = 0.0
    gt_1lsb = 0
    total_vals = 0
    ref_dets_all, gpu_dets_all = [], []
    matched_tot = ref_tot = cand_tot = 0
    all_ious, all_sdiffs, all_cdiffs = [], [], []

    for img in bgr_list:
        cpu_inp, sc, px, py = letterbox(img, 640)
        # GPU preproc
        np.copyto(h_bgr_pin_np, img)
        with torch.cuda.stream(nondef_stream):
            d_bgr.copy_(h_bgr_pin, non_blocking=True)
            rc = cuda_fn(
                ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                ctypes.c_void_p(nondef_stream.cuda_stream),
            )
            if rc != 0:
                raise RuntimeError(f"CUDA kernel failed rc={rc}")
            h_in_pin.copy_(d_in, non_blocking=True)
        nondef_stream.synchronize()
        diff = np.abs(cpu_inp - h_in_pin_np)
        max_abs_err = max(max_abs_err, float(diff.max()))
        sum_abs_err += float(diff.sum())
        sum_sq_err += float((diff * diff).sum())
        gt_1lsb += int(np.sum(diff > (1.0 / 255.0 + 1e-6)))
        total_vals += diff.size

        # Run TRT on CPU-preproc input
        np.copyto(h_in_pin_np, cpu_inp)
        with torch.cuda.stream(nondef_stream):
            d_in.copy_(h_in_pin, non_blocking=True)
            ctx.execute_async_v3(stream_handle=nondef_stream.cuda_stream)
            h_out_pin.copy_(d_out, non_blocking=True)
        nondef_stream.synchronize()
        ref_dets = postprocess_yolov8(h_out_pin_np.copy(), sc, px, py, w, h, conf_thr=conf_thr)

        # Run TRT on GPU-preproc input
        np.copyto(h_bgr_pin_np, img)
        with torch.cuda.stream(nondef_stream):
            d_bgr.copy_(h_bgr_pin, non_blocking=True)
            cuda_fn(
                ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                ctypes.c_void_p(nondef_stream.cuda_stream),
            )
            ctx.execute_async_v3(stream_handle=nondef_stream.cuda_stream)
            h_out_pin.copy_(d_out, non_blocking=True)
        nondef_stream.synchronize()
        gpu_dets = postprocess_yolov8(h_out_pin_np.copy(), sc, px, py, w, h, conf_thr=conf_thr)

        ref_dets_all.append(ref_dets)
        gpu_dets_all.append(gpu_dets)
        m, nr, nc, ious, sdiffs, cdiffs = match_detections(ref_dets, gpu_dets, iou_thr=0.5)
        matched_tot += m
        ref_tot += nr
        cand_tot += nc
        all_ious.extend(ious)
        all_sdiffs.extend(sdiffs)
        all_cdiffs.extend(cdiffs)

    pixel_stats = {
        "max_abs_diff": max_abs_err,
        "mean_abs_diff": sum_abs_err / total_vals,
        "rmse": math.sqrt(sum_sq_err / total_vals),
        "max_lsb_255": max_abs_err * 255.0,
        "pct_gt_1lsb": 100.0 * gt_1lsb / total_vals,
        "roundtrip_box_err_px": check_letterbox_roundtrip(w, h, 640),
    }
    det_stats = {
        "ref_total": ref_tot,
        "gpu_total": cand_tot,
        "matched_iou50": matched_tot,
        "mean_iou": float(np.mean(all_ious)) if all_ious else None,
        "min_iou": float(np.min(all_ious)) if all_ious else None,
        "max_score_diff": float(np.max(all_sdiffs)) if all_sdiffs else None,
        "max_coord_diff_px": float(np.max(all_cdiffs)) if all_cdiffs else None,
    }

    # 2) Timed 3-way benchmarks (exact same frames, warmup before timing)
    def run_cpu_pageable_def():
        stages = {k: [] for k in ("preproc", "h2d", "kernel", "exec", "d2h", "postproc", "total")}
        for i in range(-warmup, len(bgr_list)):
            img = bgr_list[0] if i < 0 else bgr_list[i]
            t0 = time.perf_counter_ns()
            inp, sc, px, py = letterbox(img, 640)
            t1 = time.perf_counter_ns()
            d_in.copy_(torch.from_numpy(inp), non_blocking=False)
            def_stream.synchronize()
            t2 = time.perf_counter_ns()
            ctx.execute_async_v3(stream_handle=def_stream.cuda_stream)
            def_stream.synchronize()
            t3 = time.perf_counter_ns()
            out = d_out.cpu().numpy()
            def_stream.synchronize()
            t4 = time.perf_counter_ns()
            postprocess_yolov8(out, sc, px, py, w, h, conf_thr=conf_thr)
            t5 = time.perf_counter_ns()
            if i >= 0:
                stages["preproc"].append((t1 - t0) / 1e6)
                stages["h2d"].append((t2 - t1) / 1e6)
                stages["kernel"].append(0.0)
                stages["exec"].append((t3 - t2) / 1e6)
                stages["d2h"].append((t4 - t3) / 1e6)
                stages["postproc"].append((t5 - t4) / 1e6)
                stages["total"].append((t5 - t0) / 1e6)
        return {k: summarize(v) for k, v in stages.items()}

    def run_cpu_pinned_stream():
        stages = {k: [] for k in ("preproc", "h2d", "kernel", "exec", "d2h", "postproc", "total")}
        for i in range(-warmup, len(bgr_list)):
            img = bgr_list[0] if i < 0 else bgr_list[i]
            t0 = time.perf_counter_ns()
            inp, sc, px, py = letterbox(img, 640)
            np.copyto(h_in_pin_np, inp)
            t1 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                d_in.copy_(h_in_pin, non_blocking=True)
            nondef_stream.synchronize()
            t2 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                ctx.execute_async_v3(stream_handle=nondef_stream.cuda_stream)
            nondef_stream.synchronize()
            t3 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                h_out_pin.copy_(d_out, non_blocking=True)
            nondef_stream.synchronize()
            t4 = time.perf_counter_ns()
            postprocess_yolov8(h_out_pin_np, sc, px, py, w, h, conf_thr=conf_thr)
            t5 = time.perf_counter_ns()
            if i >= 0:
                stages["preproc"].append((t1 - t0) / 1e6)
                stages["h2d"].append((t2 - t1) / 1e6)
                stages["kernel"].append(0.0)
                stages["exec"].append((t3 - t2) / 1e6)
                stages["d2h"].append((t4 - t3) / 1e6)
                stages["postproc"].append((t5 - t4) / 1e6)
                stages["total"].append((t5 - t0) / 1e6)
        return {k: summarize(v) for k, v in stages.items()}

    def run_gpu_cuda_fused():
        stages = {k: [] for k in ("preproc", "h2d", "kernel", "exec", "d2h", "postproc", "total")}
        for i in range(-warmup, len(bgr_list)):
            img = bgr_list[0] if i < 0 else bgr_list[i]
            t0 = time.perf_counter_ns()
            np.copyto(h_bgr_pin_np, img)
            t1 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                d_bgr.copy_(h_bgr_pin, non_blocking=True)
            nondef_stream.synchronize()
            t2 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                cuda_fn(
                    ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                    ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                    ctypes.c_void_p(nondef_stream.cuda_stream),
                )
            nondef_stream.synchronize()
            t3 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                ctx.execute_async_v3(stream_handle=nondef_stream.cuda_stream)
            nondef_stream.synchronize()
            t4 = time.perf_counter_ns()
            with torch.cuda.stream(nondef_stream):
                h_out_pin.copy_(d_out, non_blocking=True)
            nondef_stream.synchronize()
            t5 = time.perf_counter_ns()
            postprocess_yolov8(h_out_pin_np, scale, pad_x, pad_y, w, h, conf_thr=conf_thr)
            t6 = time.perf_counter_ns()
            if i >= 0:
                stages["preproc"].append((t1 - t0) / 1e6)
                stages["h2d"].append((t2 - t1) / 1e6)
                stages["kernel"].append((t3 - t2) / 1e6)
                stages["exec"].append((t4 - t3) / 1e6)
                stages["d2h"].append((t5 - t4) / 1e6)
                stages["postproc"].append((t6 - t5) / 1e6)
                stages["total"].append((t6 - t0) / 1e6)
        return {k: summarize(v) for k, v in stages.items()}

    # End-to-end async pipelined measurement (single sync per frame, no artificial stage barriers)
    def run_gpu_cuda_fused_single_sync():
        totals = []
        for i in range(-warmup, len(bgr_list)):
            img = bgr_list[0] if i < 0 else bgr_list[i]
            t0 = time.perf_counter_ns()
            np.copyto(h_bgr_pin_np, img)
            with torch.cuda.stream(nondef_stream):
                d_bgr.copy_(h_bgr_pin, non_blocking=True)
                cuda_fn(
                    ctypes.c_void_p(d_bgr.data_ptr()), w, h, w * 3,
                    ctypes.c_void_p(d_in.data_ptr()), 640, 114,
                    ctypes.c_void_p(nondef_stream.cuda_stream),
                )
                ctx.execute_async_v3(stream_handle=nondef_stream.cuda_stream)
                h_out_pin.copy_(d_out, non_blocking=True)
            nondef_stream.synchronize()
            postprocess_yolov8(h_out_pin_np, scale, pad_x, pad_y, w, h, conf_thr=conf_thr)
            t1 = time.perf_counter_ns()
            if i >= 0:
                totals.append((t1 - t0) / 1e6)
        return summarize(totals)

    paths = {
        "cpu_pageable_def": run_cpu_pageable_def(),
        "cpu_pinned_stream": run_cpu_pinned_stream(),
        "gpu_cuda_fused": run_gpu_cuda_fused(),
        "gpu_cuda_fused_single_sync_total": run_gpu_cuda_fused_single_sync(),
    }

    res = {
        "dataset": name,
        "resolution": [w, h],
        "scale": scale,
        "frames": len(bgr_list),
        "skipped_pack": skipped,
        "h2d_bytes_cpu_f32": 1 * 3 * 640 * 640 * 4,
        "h2d_bytes_gpu_u8": h * w * 3,
        "pixel_error": pixel_stats,
        "detection_agreement": det_stats,
        "paths": paths,
    }
    print(
        f"[W15] {name} ({w}x{h}, N={len(bgr_list)}, scale={scale:.3f}) | "
        f"max_err={max_abs_err:.6f} ({max_abs_err*255:.3f} LSB, >1LSB={pixel_stats['pct_gt_1lsb']:.4f}%) | "
        f"dets ref={ref_tot} gpu={cand_tot} match={matched_tot} "
        f"mean_iou={det_stats['mean_iou']} max_coord_px={det_stats['max_coord_diff_px']}"
    )
    for k in ("cpu_pageable_def", "cpu_pinned_stream", "gpu_cuda_fused"):
        tot = paths[k]["total"]
        print(
            f"  {k:20s}: pre={paths[k]['preproc']['mean_ms']:.2f} "
            f"h2d={paths[k]['h2d']['mean_ms']:.2f} "
            f"kern={paths[k]['kernel']['mean_ms']:.2f} "
            f"exec={paths[k]['exec']['mean_ms']:.2f} "
            f"d2h={paths[k]['d2h']['mean_ms']:.2f} "
            f"post={paths[k]['postproc']['mean_ms']:.2f} | "
            f"total p50={tot['p50_ms']:.2f} p99={tot['p99_ms']:.2f} max={tot['max_ms']:.2f} ms"
        )
    ss = paths["gpu_cuda_fused_single_sync_total"]
    print(f"  {'gpu_fused_1sync':20s}: total p50={ss['p50_ms']:.2f} p99={ss['p99_ms']:.2f} max={ss['max_ms']:.2f} ms")
    return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--so-path", required=True)
    ap.add_argument("--engine", required=True)
    ap.add_argument("--runs-root", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--warmup", type=int, default=15)
    ap.add_argument("--max-frames", type=int, default=135)
    ap.add_argument("--conf-thr", type=float, default=0.25)
    args = ap.parse_args()

    cuda_fn = load_cuda_lib(args.so_path)
    results = []
    for ds_name in ("ab_mjpg_640x480_25fps", "ab_mjpg_1280x720_25fps", "diag_mjpg_480x320_5s"):
        pack = os.path.join(args.runs_root, ds_name, "frames.mjpgpack")
        results.append(bench_dataset(ds_name, pack, args.engine, cuda_fn, args.warmup, args.max_frames, args.conf_thr))

    os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
    with open(args.out_json, "w", encoding="utf-8") as f:
        json.dump({
            "gpu": torch.cuda.get_device_name(0),
            "cuda_arch": list(torch.cuda.get_device_capability(0)),
            "tensorrt_version": trt.__version__,
            "torch_version": torch.__version__,
            "warmup": args.warmup,
            "datasets": results,
        }, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
