# W14｜左目 YOLOv8n 推理接入（有界队列、帧 ID 透传、逐段耗时与帧龄门禁）

> 对应主计划第 3 节 W14（03-29 至 04-04）：沿用 YOLOv8n，在可用 GPU 上先接左目，保留原始帧 ID，限制待推理帧数。验收：记录采集到发布的逐段耗时，CPU 回放可代替 GPU 接口联调。  
> 日期：2026-12-26 ｜ 模块：`stereo_imu_perception/perception/`

## 1. 实现与验证命令

- **核心 C++11 有界调度与新鲜度账本**：[infer_pipeline.hpp](file:///e:/job/stereo_imu_perception/perception/include/infer_pipeline.hpp)（无第三方依赖，兼容 ARMv7 Linaro GCC 4.9.4）
  - 原样透传 `(source, generation, sequence, capture_ns)`，队列丢帧与推理过程绝不重编号；
  - 有界队列 `BoundedInferQueue` 支持显式 `DROP_OLDEST` / `DROP_NEWEST` 策略与优雅 `close_and_drain()`；
  - `FreshnessLedger` 执行帧龄门禁（`max_age_ns`），区分 `published_fresh` 与 `expired_stale_output`，维护守恒等式：`submitted == fresh + stale + drop_old + drop_new + invalid + infer_err + shutdown_unconsumed`；
  - 精确最近邻 `sorted[ceil(p × N) - 1]` 统计 `decode / queue_wait / preprocess / infer / postprocess / e2e_age`。
- **单测与构建**：[test_infer_pipeline.cpp](file:///e:/job/stereo_imu_perception/perception/tests/test_infer_pipeline.cpp)、[perception/CMakeLists.txt](file:///e:/job/stereo_imu_perception/perception/CMakeLists.txt)、根 [CMakeLists.txt](file:///e:/job/stereo_imu_perception/CMakeLists.txt)。
- **真实回放双后端入口**：[w14_infer_replay.py](file:///e:/job/stereo_imu_perception/perception/scripts/w14_infer_replay.py)（WSL2 `trt_dev`：TensorRT `10.14.1.48.post1` / PyTorch `2.12.0+cu130` / ONNX Runtime `1.23.2` / OpenCV `4.13.0`）与绘图脚本 [w14_plot.py](file:///e:/job/stereo_imu_perception/bench/w14_plot.py)。
- **只读模型复用**（未修改 `~/program/` 下任何文件）：
  - GPU：`/home/zzwwxx/program/cuda/edge-infer-pipeline/artifacts/engine/yolov8n_fp16.engine`（本机 **RTX 5060 Laptop GPU, 8,151 MiB** 生成）
  - CPU：`/home/zzwwxx/program/cuda/edge-infer-pipeline/yolov8n.onnx`

已通过：
- CMake Release 零警告 + CTest **`4/4 Passed`**（`test_buffer_manager`、`test_frame_pairer`、`test_clock_mapper`、`test_infer_pipeline`，`0.07 s`）
- ASan + UBSan（`-std=c++11 -pthread -Wall -Wextra -Wpedantic -Wshadow -Wconversion`）零警告 **`3/3` 全过**
- ARMv7 Linaro GCC 4.9.4 `-std=c++11 -Wall -Wextra -fsyntax-only` 通过（`ARM_W14_OK`）

## 2. 真实 DV20 左目帧回放对比（`ab_mjpg_640x480_25fps/frames.mjpgpack`）

输入：`135` 帧真实亮光 `640×480` JPEG（CRC32 全过，`skipped_pack={}`），按 `25 FPS`（`40 ms` 周期）释放，新鲜度上限 `max_age_ms=150 ms`，`conf_thr=0.25`，`iou_thr=0.45`；`trt_fp16` 预热 `10` 帧，`onnx_cpu` 预热 `5` 帧。

| 后端与队列策略 | `submitted` | `fresh` | `stale` (`>150 ms`) | `drop_old` / `drop_new` | 守恒 | 检测框总数 | `e2e_age` P50 / P99 / Max (ms) |
|---|---:|---:|---:|---:|---|---:|---|
| **RTX 5060 TRT FP16** (`q=2, DROP_OLDEST`) | 135 | **135** (`100.0%`) | **0** | 0 / 0 | ✅ | 14 | **4.85 / 12.12 / 14.61** (`N=135`) |
| ONNX CPU (`q=1, DROP_OLDEST`) | 135 | **131** (`97.0%`) | **0** | 4 / 0 | ✅ | 13 | **64.58 / 83.30 / 85.39** (`N=131`) |
| ONNX CPU (`q=4, DROP_OLDEST`) | 135 | 33 (`24.4%`) | **86** (`72.3%`) | 16 / 0 | ✅ | 13 | 180.29 / **214.85** / 216.90 (`N=119`) |
| ONNX CPU (`q=4, DROP_NEWEST`) | 135 | 14 (`10.4%`) | **110** (`88.7%`) | 0 / 11 | ✅ | 12 | 196.42 / **222.10** / 223.54 (`N=124`) |

### 逐段均值耗时分解（ms，已完成帧 `N`）

| 配置 | `decode` | `queue_wait` | `preprocess` | `infer`（含传输） | `h2d` / `exec` / `d2h` | `postprocess` | `e2e_age` |
|---|---:|---:|---:|---:|---|---:|---:|
| TRT FP16 (`q=2, old`) | 0.97 | 0.08 | **1.30** | **2.69** (P50 `2.52`, P99 `5.52`) | **0.79 / 1.48 / 0.42** | 0.19 | **5.24** |
| ONNX CPU (`q=1, old`) | 1.23 | **20.31** | 2.18 | 39.01 (P50 `38.62`, P99 `46.52`) | — | 0.24 | 62.98 |
| ONNX CPU (`q=4, old`) | 1.39 | **115.93** | 1.88 | 44.40 (P50 `43.35`, P99 `57.33`) | — | 0.28 | 163.89 |
| ONNX CPU (`q=4, new`) | 1.36 | **141.67** | 1.85 | 42.71 (P50 `42.42`, P99 `48.16`) | — | 0.29 | 187.89 |

对比图已生成于本地 `data/runs/w14_infer/w14_infer_latency_age.png`（已 `.gitignore`），样例检测输出 `data/runs/w14_infer/trt_fp16_sample.jpg`。

## 3. 工程发现与 W15 优化指向

1. **队列深度比推理本身更决定帧龄**：当 CPU 单帧推理（~`39–44 ms`）紧贴或超过 `40 ms` 采集周期时，把队列从 `q=1` 加深到 `q=4` 并不会增加有效吞吐，反而让 `queue_wait` 从 `20.3 ms` 暴涨到 **`115.9–141.7 ms`**，导致 **`72.3%–88.7%` 的已完成检测过期**；`q=1 DROP_OLDEST` 则以仅丢 `4/135` 帧为代价实现了 **`0` 过期**（Sawtooth 锯齿波形封顶 `85.4 ms`）。
2. **`DROP_OLDEST` 优于 `DROP_NEWEST`（实时感知场景）**：同等 `q=4` 下，`DROP_OLDEST` 比 `DROP_NEWEST` 的过期率更低（`72.3%` vs `88.7%`）、P99 帧龄更小（`214.85 ms` vs `222.10 ms`）。
3. **RTX 5060 上非计算开销已反超 GPU 计算**：`preprocess`（CPU `1.30 ms`）+ `h2d`（`0.79 ms`）+ `d2h`（`0.42 ms`）= **`2.51 ms`**，已超过 `exec` GPU 前向计算本身（**`1.48 ms`**）——这直接构成下一步 **W15（CPU vs GPU CUDA 预处理 + 非默认 CUDA Stream / 锁页内存）** 的明确靶点（本轮 TRT 也提示使用默认流引入了额外 `cudaStreamSynchronize()`）。

## 4. 诚实边界
- 本轮为 **`.mjpgpack` 实时节拍回放**（未接实时双目 V4L2 采集进程）；检出框数量（`12–14`）仅证明前后处理与输出解析链路畅通，不代表 mAP 精度评估（需带标注数据集，且未混用 4090 历史结果）。
