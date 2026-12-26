# 实验记录：W01 预跑 — DV20 多帧粘连排查与慢消费/驱动阻塞实机对照

- **日期**：2026-12-26
- **代码版本**：`f3b110b`（`stereo_imu_perception` `main`）
- **环境**：
  - WSL2 `Ubuntu-22.04`，内核 `6.6.87.2-microsoft-standard-WSL2`
  - 相机：`DV20 USB CAMERA`（`4c4a:4a55`，`usbipd` busid `7-2` → `vhci_hcd.0-1` → `/dev/video0`）
  - 驱动参数：`uvcvideo`，`clock=CLOCK_MONOTONIC`，`hwtimestamps=0`，`nodrop=0`，`quirks=4294967295`，`timeout=5000`
  - 实际时间戳属性：`clock_id=monotonic`，`stamp_kind=driver_soe`（`v4l2_flags=0x12001`）
  - 分析器：`/usr/bin/python3`（3.10.12，`cv2`/`numpy`/`matplotlib`），P99 = `sorted[ceil(0.99 × N) - 1]`

## 实验一：DV20 模式与 `640x480 MJPG` 多帧粘连排查

### 问题与预期
首轮 10 s 冒烟（`w01_smoke_20261226_151107`，`MJPG 640x480 @ 30fps`，`auto_exposure=3`）中，内核报告 `driver_seq_missing=0`、`v4l2_error_flags=0`，但实测 147 个缓冲里只有 29 个是干净单帧（19.73%），115 个缓冲含多个拼接 JPEG（`multi_frame`）。子帧拆分检查证实 `seq=14`（`67,575 B` = `33,068 + 34,507`）、`seq=16`（`66,597 B` = `32,879 + 33,718`）、`seq=18`（`66,400 B` = `32,299 + 34,101`）均为**两张完整 `640x480` JPEG 首尾紧贴（`FF D9 FF D8`）**；`seq=15`（`163,818 B`）中首个 `32,035 B` 合法，后续 `131,783 B` 缺 SOI。

### 汇总表（含像素亮度核查，严禁暗帧与亮帧混比）

| run_id | 格式 / 帧率 | 曝光设置 | `lum@50` | 帧字节 `min/mean/max` | `raw_dq_fps` | `valid_single` / `records` | `multi_frame` | `bad_soi` | 结论 / 可比性 |
|---|---|---|---:|---:|---:|---:|---:|---:|---|
| `w01_smoke_20261226_151107` | `MJPG 640x480@30` | `auto=3` | **98.3** | 15,231 / 72,716 / 165,414 | 14.64 | 29 / 147 (19.73%) | **115** | 14 | **FAIL**（亮帧基线异常） |
| `diag_mjpg_480x320_5s` | `MJPG 480x320@30` | `auto=3` | **95.1** | 7,458 / 16,539 / 17,056 | 32.16 | 158 / 159 (99.37%) | 0 | 1 (`seq=0`) | **PASS**（可与亮帧横比） |
| `ab_mjpg_640x480_25fps` | `MJPG 640x480@25` | `auto=3` | **107.2** | 12,741 / 35,689 / 37,017 | 27.13 | **135 / 135 (100.00%)** | **0** | **0** | **PASS**（可与亮帧横比） |
| `ab_mjpg_640x480_30fps_exp80` | `MJPG 640x480@30` | `manual=80` | 7.7 | 6,713 / 7,216 / 13,813 | 31.07 | 153 / 154 (99.35%) | 0 | 1 (`seq=0`) | PASS（**暗帧，不可与亮帧横比**） |
| `ab_mjpg_640x480_30fps_exp300` | `MJPG 640x480@30` | `manual=300` | 7.5 | 6,712 / 7,232 / 8,655 | 31.01 | 153 / 154 (99.35%) | 0 | 1 (`seq=0`) | PASS（**暗帧，不可与亮帧横比**） |
| `ab_mjpg_720x480_30fps_exp80` | `MJPG 720x480@30` | `manual=80` | 7.7 | 7,462 / 8,082 / 8,614 | 31.33 | 155 / 156 (99.36%) | 0 | 1 (`seq=0`) | PASS（**暗帧，不可与亮帧横比**） |
| `ab_mjpg_1280x720_25fps` | `MJPG 1280x720@25` | `auto=3` | 12.9 | 18,832 / 21,492 / 21,792 | 27.40 | 136 / 137 (99.27%) | 0 | 1 (`seq=0`) | PASS（**暗帧**） |
| `ab_repro_640x480_30fps_auto` | `MJPG 640x480@30` | `auto=3` | 12.9 | 6,712 / 7,198 / 11,108 | 31.57 | 188 / 189 (99.47%) | 1 | 0 | PASS（**暗帧**，`seq=0` 残留 `1280x720`） |
| `diag_yuyv_640x480_5s` | `YUYV 640x480@22` | `auto=3` | - | - | 0.00 | 0 / 0 | 0 | 0 | **FAIL**（`poll_timeouts=2`, rc=5） |
| `diag_yuyv_320x240_5s` | `YUYV 320x240@30` | `auto=3` | - | - | 0.00 | 0 / 0 | 0 | 0 | **FAIL**（`poll_timeouts=2`, rc=5） |

### 结论与边界
- **已证实**：
  1. 在同亮度（`lum ~98–107`）条件下，**`MJPG 640x480 @ 25fps` 稳定 135/135（100%）无粘连**，单帧达 `35.7–37.0 KiB` 仍正常；而 `MJPG 640x480 @ 30fps` 发生 `115/147` 多帧拼接。
  2. `MJPG 480x320 @ 30fps`（`lum=95.1`）同样无粘连，仅 `seq=0` 缺 SOI（`158/159 = 99.37%`）。
  3. `manual_exposure=80/300` 后切回 `auto_exposure=3` 时，亮度停留在 `lum=12.9–13.0` 未回到 `~100`（可能需重插拔 USB 恢复 AE，或拍摄期间光照/遮挡变化，**待确认**）。
  4. 切换分辨率（`1280x720 → 640x480`）后，`ab_repro` 首帧 `seq=0` 出现 `wrong_dim(1280x720)`，说明 DV20/驱动链在跨轮切换格式时可能吐出上一轮残留帧。
- **不能声称**：
  - 尚未区分 `640x480@30` 粘连的根因是 **DV20 固件本身** 还是 **WSL2 `usbipd`（`vhci_hcd`）**（需换内置摄像头 `3-1` 或原生 Linux / 板端直连做对照）。
  - 暗帧组（`exp80/300`、`1280x720`、`repro`）字节数仅 `7–21 KiB`，**不能**用来宣称“手动曝光已修复 30fps 粘连”。
  - `YUYV` 5 s 无首帧的原因尚待排查。

## 实验二：慢消费 vs 驱动阻塞实机对照（W01 01/02 核心验证）

- **固定条件**：`MJPG 640x480 @ 25fps`，`duration=20 s`，`queue_cap=8`，`save_every=10`，`bufs=4`（**注**：两轮采样亮度 `lum@rec2 = 13.0`，帧字节 `~7.4 KiB`，仅用于验证背压与记账机制，不作为亮帧满带宽吞吐成绩）。
- **唯一改变量**：`consumer_delay_ms=50`（消费线程休眠，采集线程立即 `QBUF`） vs `inline_delay_ms=50`（采集线程 `QBUF` 前休眠）。

| run_id | `raw_dequeued` | `consumed` | `queue_drop_oldest` | `driver_seq_missing` | `max_seq_jump` | `raw_dq_fps` | `dq_interval` P50/P99 | `dq→publish` P50/P99 | `q_max` | `valid_single` | `fd` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `w01_live_slow_consumer_20s` | 530 | 406 | **124** | **0** | 1 | 26.54 | 31.83 / 64.19 ms | 329.61 / 382.77 ms | 8 | 39/40 (97.50%, 仅 `seq=0` bad_soi) | 7→7 |
| `w01_live_inline_stall_20s` | 397 | 397 | **0** | **124** | 2 | 19.93 | 50.16 / 50.44 ms | 0.07 / 0.60 ms | 1 | 39/40 (97.50%, 仅 `seq=0` bad_soi) | 7→7 |

- **结论**：
  - `slow-consumer` 下 `406 + 124 = 530`、`driver_seq_missing=0`，驱动正常吐帧，慢消费压力表现为有界队列主动淘汰（`queue_drop_oldest=124`）与排队延迟（`dq→publish` P50 `329.61 ms`）。
  - `inline-stall` 下 `397 + 0 = 397`、`queue_drop_oldest=0`，采集线程阻塞导致 VB2 队列饥饿，表现为驱动序号跳变（`driver_seq_missing=124`、`max_seq_jump=2`）与出队间隔锁死在 `~50.16 ms`。
  - 两轮均为 `logger_dropped=0`、`crc_bad=0`、`multi_frame=0`、退出码 `0 / 0`，`fd 7→7` 无泄漏。

## 下次只改哪一项
1. 重新确认光照/镜头（必要时 `usbipd detach/attach --busid 7-2`）使亮度恢复 `lum ~100` 后，用 `MJPG 640x480 @ 25fps` 跑满 **10 分钟基线（`baseline10m`）**（可再加一组 `save-every 0` 纯零 I/O 对照）。
2. 如需彻底归因 `640x480@30` 多帧粘连，把内置摄像头 `3-1` 挂进 WSL 做同条件对照，或在原生 Linux / i.MX6ULL 直连 USB 下复测 DV20。
