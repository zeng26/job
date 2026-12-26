# stereo_imu_perception

2028 届机器人嵌入式求职路线独立实验仓库（对应 [机器人感知系统_24周学习与项目计划_笔记本适配版.md](../机器人感知系统_24周学习与项目计划_笔记本适配版.md)）。

本仓库与历史工程完全隔离，**不修改** `imx6ull_ota_bsp`、`from_workstation` 或 WSL `~/program/*` 中的任何原有代码。

## 目录结构

| 目录 | 说明 | 当前阶段 |
|---|---|---|
| `capture/` | C++11 V4L2 单路采集器（异步批量 CSV、有界队列 DropOldest、慢消费注入、可选 `.mjpgpack` 原始帧打包） | **W01 就绪** |
| `bench/` | 只读环境体检、W01 标准化运行脚本、离线双口径审计/绘图、CPU 离线自测 | **W01 就绪** |
| `reports/` | 实验记录模板、W01 逐日执行清单 | **W01 就绪** |
| `data/runs/` | 原始 CSV、`.mjpgpack`、`run_manifest.json`、图表（已 `.gitignore`，不入库） | 运行时生成 |
| `firmware/` | GD32 触发脉冲、输入捕获、IMU SPI+DMA（占位） | W06–W07 |
| `sync/` | 时钟拟合、双路配对、重启与乱序测试（占位） | W04, W08 |
| `calibration/` | 双目与相机–IMU 联标配置与验证（占位） | W10, W12 |
| `perception/` | 预处理、推理、测距与结果有效性检查（占位） | W14–W16 |
| `ros2_ws/src/` | ROS 2 节点、launch、QoS、诊断（占位） | W11 |

## 本机环境约定（WSL2 Ubuntu 22.04）

- 仓库 WSL 路径：`/mnt/e/job/stereo_imu_perception`
- Python 解释器：**务必使用 `/usr/bin/python3`（3.10.12）**。实测 `/usr/bin/python3` 已装 `numpy`、`matplotlib`、`cv2`、`PIL`；默认 `miniconda3/bin/python3`（base 3.13）缺少上述包。
- 构建目录：建议放 `/tmp/sip_build` 或 `build/`（已 gitignore）；`/tmp/sip_build` 在 Linux ext4 上编译更快。

## W01 快速开始（2026-12-28 开跑）

### 0. 离线自测（无需接相机，已验证）

```bash
cd /mnt/e/job/stereo_imu_perception
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
/usr/bin/python3 bench/w01_self_test.py
```

### 1. 挂载 USB 相机到 WSL2（在管理员 PowerShell 执行）

```powershell
usbipd list
usbipd attach --wsl --busid 6-2   # 以实际 DV20 busid 为准
```

### 2. 12/28 只读设备体检

```bash
cd /mnt/e/job/stereo_imu_perception
bash bench/w01_env_probe.sh /dev/video0
```

查看输出与 `data/runs/probe_*/` 下保存的设备能力、支持格式与控制项，确认实际采集节点（重连后 `/dev/video*` 可能变化）。

### 3. 跑 W01 实验（严格不吞错误）

```bash
# 10 秒冒烟（推荐先用已实测亮帧 100% 干净的 640x480@25 或 480x320@30；DV20 640x480@30 在 WSL usbipd 亮帧下会出现多帧粘连）
bash bench/w01_run.sh --profile smoke --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25

# 12/31: 10 分钟基线（无网络/无推理；默认 --save-every 1 保存全部原始帧做全量 OpenCV 解码）
# 若只想测纯零 I/O 基线，可加 --save-every 0；若想省盘，可加 --save-every 10
bash bench/w01_run.sh --profile baseline10m --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25

# 01/02: 慢消费对照（有界队列 DropOldest -> 预期出现 queue_drop_oldest，驱动缺口维持低位）
bash bench/w01_run.sh --profile slow-consumer --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25 --duration 60 --consumer-delay-ms 50

# 01/02: 采集线程阻塞对照（阻塞 DQBUF/QBUF -> 预期出现 driver_seq_missing，队列淘汰为 0）
bash bench/w01_run.sh --profile inline-stall --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25 --duration 60 --inline-delay-ms 50
```

> 若只想单独重跑分析/绘图：
> `/usr/bin/python3 bench/w01_analyze.py --csv data/runs/<run_id>/frames.csv --pack data/runs/<run_id>/frames.mjpgpack --out-dir data/runs/<run_id>/analysis --expected-width 640 --expected-height 480 --expected-fmt MJPG`

## 已知红线与审计口径（源自 `status_audit_20261123_frame_validity.md`）

1. **驱动出队帧 ≠ 有效解码帧**：必须分别报告 `raw_dequeued` 与 `valid_decoded`（SOI/EOI + 单帧无粘连 `multi_frame_buffers` + `cv2.imdecode` + 分辨率 + `V4L2_BUF_FLAG_ERROR` + `bytes_used <= buf_length`）。
2. **禁止仅用 4 KiB 阈值判坏帧**：极高压缩率合法帧可能小于 4 KiB，必须结合标记位与真实解码判定。
3. **禁止吞错或假返回 0**：连续 poll 超时、未达最小帧数、异常退出、解码率不达标、账本不闭合均返回非零退出码；脚本禁用 `|| true`。
4. **统计口径统一**：P99 使用排序后第 `ceil(0.99 × N)` 个样本并打印 `N`；`CLOCK_MONOTONIC` 与驱动时间戳分列记录。
5. **DV20 实测注意点**：默认先 `VIDIOC_G_FMT` 跳过重复 `S_FMT`；亮帧下 `640x480@30` 会出现多帧拼接，推荐基线用 `640x480@25` 或 `480x320@30`；详见 [w01_dv20_and_backpressure_20261226.md](reports/w01_dv20_and_backpressure_20261226.md)。

## 局限与后续

- `capture/w01_capture.cpp` 使用 C++11 无第三方依赖，已预留 ARMv7 Linaro GCC 4.9.4 兼容性；板端实机交叉编译留待 W01/W18 接板确认。
- 本仓当前仅覆盖 W01 单路采集与离线帧有效性审计，未包含双路配对（W04）、硬件触发（W06）、IMU（W07）与 ROS 2（W11）。
