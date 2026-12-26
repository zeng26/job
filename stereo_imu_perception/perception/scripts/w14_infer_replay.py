#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W14 left-eye YOLOv8n bounded inference replay (RTX 5060 TensorRT FP16 & ONNX CPU).

Preserves original (source, generation, sequence, orig_dq_ns) identity across a
bounded producer/consumer queue, enforces a freshness deadline (max_age_ms),
and logs exact stage-by-stage latencies with nearest-rank P50/P95/P99/Max and N.
"""

import argparse
import collections
import csv
import json
import math
import os
import struct
import sys
import threading
import time
import zlib

import cv2
import numpy as np

PACK_MAGIC = b"MJPGPK01"
REC_MAGIC = b"FRM1"
PACK_HDR_SIZE = 24
REC_HDR_SIZE = 40
V4L2_BUF_FLAG_ERROR = 0x00000040


def load_valid_mjpgpack_frames(pack_path: str, max_frames: int = 0):
    frames = []
    skipped = collections.Counter()
    with open(pack_path, "rb") as f:
        hdr = f.read(PACK_HDR_SIZE)
        if len(hdr) != PACK_HDR_SIZE or hdr[:8] != PACK_MAGIC:
            raise ValueError(f"Invalid MJPGPK01 header in {pack_path}")
        _ver, width, height, _fourcc = struct.unpack("<IIII", hdr[8:24])
        while True:
            rhdr = f.read(REC_HDR_SIZE)
            if not rhdr:
                break
            if len(rhdr) != REC_HDR_SIZE or rhdr[:4] != REC_MAGIC:
                skipped["bad_rec_magic"] += 1
                break
            gen, seq, flags, bytes_used, buf_len, dq_ns, crc_exp, _marker = struct.unpack(
                "<IIIIIQII", rhdr[4:40]
            )
            payload = f.read(bytes_used)
            if len(payload) != bytes_used:
                skipped["truncated_payload"] += 1
                break
            if flags & V4L2_BUF_FLAG_ERROR:
                skipped["v4l2_error_flag"] += 1
                continue
            if bytes_used > buf_len:
                skipped["bytes_overflow"] += 1
                continue
            crc_act = zlib.crc32(payload) & 0xFFFFFFFF
            if crc_act != crc_exp:
                skipped["crc_mismatch"] += 1
                continue
            if bytes_used < 4 or payload[:2] != b"\xff\xd8":
                skipped["bad_soi"] += 1
                continue
            if b"\xff\xd9" not in payload[-16:]:
                skipped["bad_eoi"] += 1
                continue
            if payload.count(b"\xff\xd8") > 1 or payload.count(b"\xff\xd9") > 1:
                skipped["multi_frame_buffer"] += 1
                continue
            frames.append({
                "generation": gen,
                "sequence": seq,
                "orig_dq_ns": dq_ns,
                "width": width,
                "height": height,
                "payload": payload,
            })
            if max_frames > 0 and len(frames) >= max_frames:
                break
    return frames, dict(skipped)


def letterbox(bgr: np.ndarray, size: int = 640):
    h, w = bgr.shape[:2]
    scale = min(size / w, size / h)
    nw = int(round(w * scale))
    nh = int(round(h * scale))
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
    tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) * (1.0 / 255.0)
    return tensor[None, ...], scale, pad_x, pad_y


def postprocess_yolov8(out: np.ndarray, scale: float, pad_x: int, pad_y: int,
                       orig_w: int, orig_h: int, conf_thr: float = 0.25, iou_thr: float = 0.45):
    # out: (1, 84, 8400) -> (8400, 84)
    preds = out[0].T
    scores = preds[:, 4:].max(axis=1)
    keep = scores >= conf_thr
    if not np.any(keep):
        return []
    preds = preds[keep]
    scores = scores[keep]
    cls_ids = preds[:, 4:].argmax(axis=1)
    cx, cy, bw, bh = preds[:, 0], preds[:, 1], preds[:, 2], preds[:, 3]
    x1 = cx - bw * 0.5
    y1 = cy - bh * 0.5
    boxes_xywh = np.stack([x1, y1, bw, bh], axis=1).tolist()
    idxs = cv2.dnn.NMSBoxes(boxes_xywh, scores.tolist(), conf_thr, iou_thr)
    dets = []
    if len(idxs) > 0:
        for i in np.array(idxs).reshape(-1):
            bx, by, w, h = boxes_xywh[i]
            ux1 = max(0.0, min(float(orig_w), (bx - pad_x) / scale))
            uy1 = max(0.0, min(float(orig_h), (by - pad_y) / scale))
            ux2 = max(0.0, min(float(orig_w), (bx + w - pad_x) / scale))
            uy2 = max(0.0, min(float(orig_h), (by + h - pad_y) / scale))
            dets.append((int(cls_ids[i]), float(scores[i]), ux1, uy1, ux2, uy2))
    return dets


class OnnxCpuRunner:
    def __init__(self, onnx_path: str):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.sess = ort.InferenceSession(onnx_path, sess_options=so, providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.out_name = self.sess.get_outputs()[0].name

    def infer(self, inp: np.ndarray):
        t0 = time.perf_counter_ns()
        out = self.sess.run([self.out_name], {self.in_name: inp})[0]
        t1 = time.perf_counter_ns()
        return out, (0.0, (t1 - t0) / 1e6, 0.0)


class TrtFp16Runner:
    def __init__(self, engine_path: str):
        import tensorrt as trt
        import torch
        self.torch = torch
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        with open(engine_path, "rb") as f:
            self.engine = self.runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Failed to deserialize TRT engine: {engine_path}")
        self.ctx = self.engine.create_execution_context()
        self.d_in = torch.empty((1, 3, 640, 640), dtype=torch.float32, device="cuda")
        self.d_out = torch.empty((1, 84, 8400), dtype=torch.float32, device="cuda")
        self.ctx.set_tensor_address("images", self.d_in.data_ptr())
        self.ctx.set_tensor_address("output0", self.d_out.data_ptr())
        self.stream = torch.cuda.current_stream()

    def infer(self, inp: np.ndarray):
        torch = self.torch
        t0 = time.perf_counter_ns()
        self.d_in.copy_(torch.from_numpy(inp), non_blocking=False)
        self.stream.synchronize()
        t1 = time.perf_counter_ns()
        ok = self.ctx.execute_async_v3(stream_handle=self.stream.cuda_stream)
        if not ok:
            raise RuntimeError("TensorRT execute_async_v3 failed")
        self.stream.synchronize()
        t2 = time.perf_counter_ns()
        out = self.d_out.cpu().numpy()
        t3 = time.perf_counter_ns()
        return out, ((t1 - t0) / 1e6, (t2 - t1) / 1e6, (t3 - t2) / 1e6)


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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pack", required=True)
    ap.add_argument("--backend", choices=["trt_fp16", "onnx_cpu"], required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--source", default="left_cam0")
    ap.add_argument("--fps", type=float, default=25.0)
    ap.add_argument("--queue-cap", type=int, default=2)
    ap.add_argument("--policy", choices=["drop_oldest", "drop_newest"], default="drop_oldest")
    ap.add_argument("--max-age-ms", type=float, default=150.0)
    ap.add_argument("--max-frames", type=int, default=135)
    ap.add_argument("--warmup", type=int, default=10)
    ap.add_argument("--conf-thr", type=float, default=0.25)
    ap.add_argument("--out-csv", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--save-vis", default="")
    args = ap.parse_args()

    frames, skipped_pack = load_valid_mjpgpack_frames(args.pack, max_frames=args.max_frames)
    if not frames:
        print("[ERROR] no valid frames loaded", file=sys.stderr)
        return 1

    runner = TrtFp16Runner(args.model) if args.backend == "trt_fp16" else OnnxCpuRunner(args.model)
    # Warmup using the first real decoded frame (not timed).
    warm_bgr = cv2.imdecode(np.frombuffer(frames[0]["payload"], dtype=np.uint8), cv2.IMREAD_COLOR)
    warm_inp, _, _, _ = letterbox(warm_bgr, 640)
    for _ in range(args.warmup):
        runner.infer(warm_inp)

    q = collections.deque()
    mu = threading.Lock()
    cv = threading.Condition(mu)
    state = {"closed": False, "max_depth": 0}
    records = []
    rec_mu = threading.Lock()
    saved_vis = {"done": False}
    vis_frame_data = {"bgr": None, "dets": [], "seq": -1}

    def add_record(r):
        with rec_mu:
            records.append(r)

    def consumer():
        while True:
            with cv:
                while not q and not state["closed"]:
                    cv.wait()
                if not q:
                    return
                item = q.popleft()
            dequeue_ns = time.perf_counter_ns()
            try:
                bgr = item["bgr"]
                h, w = bgr.shape[:2]
                inp, sc, px, py = letterbox(bgr, 640)
                preprocess_end_ns = time.perf_counter_ns()
                out, (h2d_ms, exec_ms, d2h_ms) = runner.infer(inp)
                infer_end_ns = time.perf_counter_ns()
                dets = postprocess_yolov8(out, sc, px, py, w, h, conf_thr=args.conf_thr)
                postprocess_end_ns = time.perf_counter_ns()
                publish_ns = postprocess_end_ns
                age_ms = (publish_ns - item["capture_ns"]) / 1e6
                outcome = "published_fresh" if age_ms <= args.max_age_ms else "expired_stale_output"
                if args.save_vis and not saved_vis["done"] and (dets or item["idx"] == len(frames) - 1):
                    saved_vis["done"] = True
                    vis_frame_data["bgr"] = bgr.copy()
                    vis_frame_data["dets"] = list(dets)
                    vis_frame_data["seq"] = item["sequence"]
                add_record({
                    "source": args.source,
                    "generation": item["generation"],
                    "sequence": item["sequence"],
                    "orig_dq_ns": item["orig_dq_ns"],
                    "outcome": outcome,
                    "num_detections": len(dets),
                    "decode_ms": (item["decode_end_ns"] - item["decode_start_ns"]) / 1e6,
                    "queue_wait_ms": (dequeue_ns - item["enqueue_ns"]) / 1e6,
                    "preprocess_ms": (preprocess_end_ns - dequeue_ns) / 1e6,
                    "infer_ms": (infer_end_ns - preprocess_end_ns) / 1e6,
                    "h2d_ms": h2d_ms,
                    "exec_ms": exec_ms,
                    "d2h_ms": d2h_ms,
                    "postprocess_ms": (postprocess_end_ns - infer_end_ns) / 1e6,
                    "e2e_age_ms": age_ms,
                    "capture_rel_s": item["capture_rel_s"],
                })
            except Exception:
                add_record({
                    "source": args.source,
                    "generation": item["generation"],
                    "sequence": item["sequence"],
                    "orig_dq_ns": item["orig_dq_ns"],
                    "outcome": "dropped_infer_error",
                    "num_detections": 0,
                    "decode_ms": (item["decode_end_ns"] - item["decode_start_ns"]) / 1e6,
                    "queue_wait_ms": (dequeue_ns - item["enqueue_ns"]) / 1e6,
                    "preprocess_ms": 0.0, "infer_ms": 0.0,
                    "h2d_ms": 0.0, "exec_ms": 0.0, "d2h_ms": 0.0,
                    "postprocess_ms": 0.0, "e2e_age_ms": 0.0,
                    "capture_rel_s": item["capture_rel_s"],
                })

    t_cons = threading.Thread(target=consumer, daemon=True)
    t_cons.start()

    period_ns = int(1e9 / args.fps)
    t0_ns = time.perf_counter_ns()
    next_release_ns = t0_ns

    for idx, fr in enumerate(frames):
        now_ns = time.perf_counter_ns()
        if now_ns < next_release_ns:
            time.sleep((next_release_ns - now_ns) / 1e9)
        capture_ns = time.perf_counter_ns()
        decode_start_ns = capture_ns
        bgr = cv2.imdecode(np.frombuffer(fr["payload"], dtype=np.uint8), cv2.IMREAD_COLOR)
        decode_end_ns = time.perf_counter_ns()
        next_release_ns += period_ns

        if bgr is None or bgr.shape[1] != fr["width"] or bgr.shape[0] != fr["height"]:
            add_record({
                "source": args.source, "generation": fr["generation"], "sequence": fr["sequence"],
                "orig_dq_ns": fr["orig_dq_ns"], "outcome": "dropped_invalid_frame", "num_detections": 0,
                "decode_ms": (decode_end_ns - decode_start_ns) / 1e6,
                "queue_wait_ms": 0.0, "preprocess_ms": 0.0, "infer_ms": 0.0,
                "h2d_ms": 0.0, "exec_ms": 0.0, "d2h_ms": 0.0,
                "postprocess_ms": 0.0, "e2e_age_ms": 0.0,
                "capture_rel_s": (capture_ns - t0_ns) / 1e9,
            })
            continue

        item = {
            "idx": idx,
            "generation": fr["generation"],
            "sequence": fr["sequence"],
            "orig_dq_ns": fr["orig_dq_ns"],
            "capture_ns": capture_ns,
            "capture_rel_s": (capture_ns - t0_ns) / 1e9,
            "decode_start_ns": decode_start_ns,
            "decode_end_ns": decode_end_ns,
            "enqueue_ns": time.perf_counter_ns(),
            "bgr": bgr,
        }
        evicted = None
        ev_reason = ""
        with cv:
            if len(q) >= args.queue_cap:
                if args.policy == "drop_newest":
                    evicted = item
                    ev_reason = "dropped_queue_newest"
                else:
                    evicted = q.popleft()
                    ev_reason = "dropped_queue_oldest"
                    q.append(item)
            else:
                q.append(item)
            if len(q) > state["max_depth"]:
                state["max_depth"] = len(q)
            cv.notify()
        if evicted is not None:
            add_record({
                "source": args.source, "generation": evicted["generation"], "sequence": evicted["sequence"],
                "orig_dq_ns": evicted["orig_dq_ns"], "outcome": ev_reason, "num_detections": 0,
                "decode_ms": (evicted["decode_end_ns"] - evicted["decode_start_ns"]) / 1e6,
                "queue_wait_ms": 0.0, "preprocess_ms": 0.0, "infer_ms": 0.0,
                "h2d_ms": 0.0, "exec_ms": 0.0, "d2h_ms": 0.0,
                "postprocess_ms": 0.0, "e2e_age_ms": 0.0,
                "capture_rel_s": evicted["capture_rel_s"],
            })

    # Wait briefly for in-flight draining only for already-queued items, then close.
    with cv:
        state["closed"] = True
        cv.notify_all()
    t_cons.join()
    wall_s = (time.perf_counter_ns() - t0_ns) / 1e9

    records.sort(key=lambda r: (r["generation"], r["sequence"]))
    counts = collections.Counter(r["outcome"] for r in records)
    completed = [r for r in records if r["outcome"] in ("published_fresh", "expired_stale_output")]
    assert len(records) == len(frames), f"Conservation error: {len(records)} != {len(frames)}"

    os.makedirs(os.path.dirname(os.path.abspath(args.out_csv)), exist_ok=True)
    fields = [
        "source", "generation", "sequence", "orig_dq_ns", "capture_rel_s", "outcome",
        "num_detections", "decode_ms", "queue_wait_ms", "preprocess_ms", "infer_ms",
        "h2d_ms", "exec_ms", "d2h_ms", "postprocess_ms", "e2e_age_ms",
    ]
    with open(args.out_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in records:
            w.writerow(r)

    if args.save_vis and vis_frame_data["bgr"] is not None:
        vis = vis_frame_data["bgr"]
        for cls_id, score, x1, y1, x2, y2 in vis_frame_data["dets"]:
            cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), (0, 220, 0), 2)
            cv2.putText(vis, f"c{cls_id}:{score:.2f}", (int(x1), max(14, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1)
        cv2.imwrite(args.save_vis, vis)

    summary = {
        "backend": args.backend,
        "pack": os.path.basename(os.path.dirname(args.pack)),
        "fps_target": args.fps,
        "queue_cap": args.queue_cap,
        "policy": args.policy,
        "max_age_ms": args.max_age_ms,
        "warmup_frames": args.warmup,
        "submitted": len(frames),
        "skipped_pack": skipped_pack,
        "wall_s": wall_s,
        "max_queue_depth": state["max_depth"],
        "counts": dict(counts),
        "conserved": len(records) == len(frames),
        "frames_with_detections": sum(1 for r in completed if r["num_detections"] > 0),
        "total_detections": sum(r["num_detections"] for r in completed),
        "fresh_ratio": counts.get("published_fresh", 0) / max(1, len(frames)),
        "completed_stale_ratio": counts.get("expired_stale_output", 0) / max(1, len(completed)),
        "stages": {
            "decode": summarize([r["decode_ms"] for r in completed]),
            "queue_wait": summarize([r["queue_wait_ms"] for r in completed]),
            "preprocess": summarize([r["preprocess_ms"] for r in completed]),
            "infer": summarize([r["infer_ms"] for r in completed]),
            "h2d": summarize([r["h2d_ms"] for r in completed]),
            "exec": summarize([r["exec_ms"] for r in completed]),
            "d2h": summarize([r["d2h_ms"] for r in completed]),
            "postprocess": summarize([r["postprocess_ms"] for r in completed]),
            "e2e_age": summarize([r["e2e_age_ms"] for r in completed]),
        },
    }
    with open(args.out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    ea = summary["stages"]["e2e_age"]
    inf = summary["stages"]["infer"]
    print(
        f"[W14] {args.backend} q={args.queue_cap} {args.policy} | "
        f"sub={len(frames)} fresh={counts.get('published_fresh',0)} "
        f"stale={counts.get('expired_stale_output',0)} "
        f"drop_old={counts.get('dropped_queue_oldest',0)} drop_new={counts.get('dropped_queue_newest',0)} | "
        f"infer p50={inf['p50_ms']:.2f} p99={inf['p99_ms']:.2f} ms | "
        f"age p50={ea['p50_ms']:.2f} p99={ea['p99_ms']:.2f} max={ea['max_ms']:.2f} ms (N={ea['count']}) | "
        f"dets={summary['total_detections']}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
