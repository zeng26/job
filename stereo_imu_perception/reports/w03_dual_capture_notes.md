# W03｜双路采集、稳定设备标识与独立队列隔离实验记录

> 对应主计划第 3 节 W03（01-11 至 01-17）：按稳定设备标识区分左右相机，比较单路与双路带宽，独立队列隔离慢路；缺设备用双流回放。  
> 日期：2026-12-26 ｜ 环境：WSL2 `Ubuntu-22.04`（`6.6.87.2-microsoft-standard-WSL2`）｜ 代码：`stereo_imu_perception/capture/src/w03_dual_capture.cpp`（直接复用 W02 `BufferManager` + `FrameLease`）

## 1. 稳定设备发现（`--list-devices`）

仅连接 DV20（`usbipd` busid `7-2`）时，`./build/capture/w03_dual_capture --list-devices` 准确区分了采集节点与 metadata 节点：

- 采集节点（`is_capture: true`）：`/dev/v4l/by-id/usb-Jieli_Technology_USB_Composite_Device-video-index0` → `/dev/video0`（`usb-vhci_hcd.0-1`）
- metadata 节点（`is_capture: false`）：`/dev/v4l/by-id/usb-Jieli_Technology_USB_Composite_Device-video-index1` → `/dev/video1`
- 防重保护：将同一真实 `/dev/videoN` 同时传给 `--left` 与 `--right` 会立即以退出码 `2` 拒绝。

## 2. 离线双流自测（`bench/w03_self_test.py`）

- **Test 1（防重复打开同一设备）**：返回退出码 `2` — PASS。
- **Test 2（双流合成回放正常）**：`total_mbps=3.344`，左右零丢帧、零缺口，生成 `dual_timeline.png` — PASS。
- **Test 3（双流回放右路慢消费 80 ms，`queue_cap=4`）**：`left q_drop=0, pub_p99=0.26 ms`；`right q_drop=34, q_max=4` — PASS。

## 3. 单路 live vs 双路 live+replay 实测对照（10 s，`MJPG 640x480 @ 25fps`）

> 因本机 WSL 当前仅挂载了 DV20 一台物理相机（内置摄像头 `3-1` 尚未 attach），右路采用 `w01_baseline10m_20261226/frames.mjpgpack` 实时回放；左路全程走真实 DV20 + W02 `BufferManager` / `FrameLease`。

| run_id | 流 | `raw` | `consumed` | `q_drop` | `drv_miss` | `q_max` | `fps` | 带宽（`w03_analyze`） | `dq_p99` | `pub_p99` | 总带宽 / CPU / `fd` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `w03_single_live_10s` | `left` (live) | 267 | 267 | 0 | 0 | 1 | 26.74 | 2.373 Mbps | 60.36 ms (`N=266`) | 0.16 ms (`N=267`) | 2.373 Mbps / 0.67% / 7→7 |
| `w03_dual_clean_10s` | `left` (live) | 267 | 267 | 0 | 0 | 1 | 26.81 | 2.368 Mbps | 60.24 ms (`N=266`) | 0.19 ms (`N=267`) | 4.439 Mbps / 1.25% / 7→7 |
|  | `right` (replay) | 251 | 251 | 0 | 0 | 1 | 25.00 | 2.070 Mbps | 40.93 ms (`N=250`) | 0.26 ms (`N=251`) | |
| `w03_dual_slow_right_10s`（`q_cap=4`, `right_delay=80ms`） | `left` (live) | 268 | 268 | **0** | **0** | **1** | 26.89 | 2.477 Mbps | 60.17 ms (`N=267`) | **0.12 ms** (`N=268`) | 4.547 Mbps / 0.92% / 7→7 |
|  | `right` (replay) | 251 | 129 | **122** | 0 | **4** | 25.00 | 2.071 Mbps | 40.41 ms (`N=250`) | 292.27 ms (`N=129`) | |

- 三组均满足 `logger_dropped=0`、`crc_bad=0`、`multi_frame=0`、`v4l2_error_flags=0`、`bytes_overflow=0`、`fd 7→7`、退出码 `0/0`；各路 `marker_bad=1` 均为启动首帧 `seq=0`（`bad_soi`）。
- 账本严格闭合：`267=267`、`267+251=518`、`268+(129+122)=519`。
- **单路 vs 双路对比**：进程总带宽从 `2.373 Mbps` 翻至 `4.439 Mbps`（CPU `0.67% → 1.25%`），左路实机 live 的 FPS（`26.74 → 26.81`）、`drv_miss`（`0 → 0`）、`pub_p99`（`0.16 → 0.19 ms`）无退化。
- **独立队列隔离实证**：右路注入 `80 ms` 慢消费后，`right` 饱和淘汰 `122` 帧且发布延迟飙升至 `292.27 ms`，而左路 live 保持 `q_max=1`、`q_drop=0`、`drv_miss=0`、`pub_p99=0.12 ms`。

## 验证边界与待办
- **已验证**：`by-id` 稳定标识解析与元数据过滤、防重复设备打开、W02 `BufferManager`+`FrameLease` 在真实 DV20 上的稳定性、双路并发架构与独立队列隔离（CPU + live/replay）。
- **尚未验证（不能声称）**：
  - **两台真实 USB 相机的总线竞争**（需在管理员 PowerShell 挂载内置摄像头 `usbipd attach --wsl --busid 3-1` 后用两路 `v4l2:/dev/v4l/by-id/...` 复测）；
  - 双目硬件同步与几何视差（DV20 与内置摄像头规格不同，不能当双目硬件）。
- **构建与兼容**：Release CMake 零警告、CTest `test_buffer_manager` 1/1、ARMv7 Linaro GCC 4.9.4 `-std=c++11 -fsyntax-only` 通过（`ARM_W03_OK`）。
