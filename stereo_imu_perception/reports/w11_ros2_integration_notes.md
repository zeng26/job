# W11｜ROS 2 Humble 集成与 rosbag2 回放一致性验证

> 对应主计划第 3 节 W11（03-08 至 03-14）：发布 `Image`、`CameraInfo`、`Imu`、诊断和 `TF`，写明 `frame_id` 和时间转换规则；验收：录包回放后重现相同输入序号与配对统计。  
> 日期：2026-12-26 ｜ 环境：WSL2 Ubuntu 22.04 + ROS 2 Humble（`ROS_DOMAIN_ID=42`, `ROS_LOCALHOST_ONLY=1`）｜ 存储：`sqlite3`

## 1. 工程结构与核心文件

保持 `capture/`、`sync/`、`perception/include/` 零第三方依赖 C++11 不变；ROS 2 集成独立放在 `ros2_ws/src/`，并直接复用 `sync/include/frame_pairer.hpp`（零重复配对逻辑）：

- [FrameMeta.msg](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_msgs/msg/FrameMeta.msg)：自定义无损溯源消息（携带 `source`、`generation`、`sequence`、`trigger_id`、`clock_id`、`stamp_kind`、`driver_ns`、`dq_ns`、`ros_epoch_offset_ns`、`bytes_used`、`marker_ok`、`drop_reason`、`image_source_kind`），避免污染 REP-103 `frame_id`。
- [ros2_common.hpp](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_ros2/include/stereo_imu_ros2/ros2_common.hpp)：统一 `frame_id` 常量、时间转换函数、名义 `CameraInfo` 与 `/tf_static` 构造、QoS 工厂与 nearest-rank 百分位。
- [dataset_publisher_node.cpp](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_ros2/src/dataset_publisher_node.cpp)：支持 `pack_clone`（CRC32 校验 + OpenCV 解码真实 DV20 `640×480` `bgr8`）与 `dual_csv`（`w03_dual_clean_10s` 真实双路时间戳 + 显式标记 `csv_placeholder` `64×48` `mono8`），同步发布 50 Hz 合成 IMU、`CameraInfo`、`FrameMeta`、`/tf_static` 与 `/diagnostics`。
- [pair_diagnostics_node.cpp](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_ros2/src/pair_diagnostics_node.cpp)：按 `(side, ros_stamp_ns)` 三队列（保留重复帧）对齐 `Image` + `CameraInfo` + `FrameMeta`，核验尺寸/`frame_id`/时间戳往返与 TF 连通性，支持 `ordering_mode=online`（实时）和 `deterministic_stamp_merge`（离线录包确定性归并），统计 `cross_side_max_skew_ms` 并直接调用 `sip::FramePairer`。
- [qos_reliable_record.yaml](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_ros2/config/qos_reliable_record.yaml)：传感器话题 `keep_last(512)` + `reliable` + `volatile`；`/tf_static` `keep_last(1)` + `reliable` + `transient_local`（`BEST_EFFORT` 与浅队列对比留给 W17）。
- [w11_replay.launch.py](file:///e:/job/stereo_imu_perception/ros2_ws/src/stereo_imu_ros2/launch/w11_replay.launch.py) 与校验脚本 [w11_verify_bag.py](file:///e:/job/stereo_imu_perception/bench/w11_verify_bag.py)。

## 2. 话题、`frame_id` 与时间转换规则

### 2.1 话题表

| 话题 | 类型 | 频率/时机 | 说明 |
|---|---|---|---|
| `/stereo/left/image_raw` | `sensor_msgs/msg/Image` | 随源流 | `cam_left_optical_frame`；Exp 1 为真实 `640×480 bgr8` |
| `/stereo/left/camera_info` | `sensor_msgs/msg/CameraInfo` | 与图像同 `stamp` | 名义未标定针孔内参（待 W10 替换） |
| `/stereo/left/meta` | `stereo_imu_msgs/msg/FrameMeta` | 与图像同 `stamp` | 原始 `(generation, sequence, dq_ns, ...)` 溯源 |
| `/stereo/right/*` | 同上 | 随源流 | `cam_right_optical_frame`；`Tx = -fx * 0.060` 占位 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 50 Hz（20 ms） | `imu_link`；`orientation_covariance[0] = -1.0`（6 轴无姿态） |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `TRANSIENT_LOCAL` | 5 条名义静态变换（待 W10/W12 标定替换） |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 2 Hz + 结束 | 节点健康度、配对率、偏斜与往返误差 |

### 2.2 TF 坐标系约定（REP-103 / REP-105，名义未标定占位）

```mermaid
flowchart LR
  B["base_link (X前 Y左 Z上)"] -->|"t=(0,0,0) q=(0,0,0,1)"| I["imu_link"]
  B -->|"t=(+0.050,+0.030,+0.020)"| LL["cam_left_link"]
  LL -->|"q=(-0.5,0.5,-0.5,0.5)"| LO["cam_left_optical_frame (Z前 X右 Y下)"]
  B -->|"t=(+0.050,-0.030,+0.020)"| RL["cam_right_link"]
  RL -->|"q=(-0.5,0.5,-0.5,0.5)"| RO["cam_right_optical_frame (Z前 X右 Y下)"]
```

- 严格禁止把 `sequence`、`generation`、`run_id` 等元数据拼进 `header.frame_id`。
- 光学系四元数 `q = (-0.5, 0.5, -0.5, 0.5)` 将光学系 `Z` 对齐 `base_link +X`（前）、`X` 对齐 `-Y`（右）、`Y` 对齐 `-Z`（下）。

### 2.3 `CLOCK_MONOTONIC` ↔ ROS 时间转换规则

$$t_{\text{ros\_ns}} = t_{\text{mono\_ns}} + \Delta_{\text{epoch\_ns}}, \qquad t_{\text{mono\_ns}}^{\text{recovered}} = t_{\text{ros\_ns}} - \Delta_{\text{epoch\_ns}}$$

- **`monotonic_passthrough`（默认，`ros_epoch_offset_ns = 0`）**：确定性零跳变、跨机器可复现，适合离线对账与回放测试；缺点是绝对日期停留在 `1970-01-03`（单调时钟开机秒数）。
- **`anchored_realtime`（`anchor_to_realtime = true`）**：启动时一次性锚定 `wall_now_ns - min_mono_ns`，并将该 `ros_epoch_offset_ns` 写入每条 `FrameMeta` 与 `/diagnostics`；订阅端逐帧反向核验 `stamp_roundtrip_errors`。
- 同一帧的 `Image`、`CameraInfo`、`FrameMeta` 三者共用**完全相同的 `header.stamp` 与 `header.frame_id`**。

## 3. 录包与回放排障实录（两项真实 ROS 2 Humble 根因）

1. **默认 `100 MiB` 缓存溢出丢消息**：首轮录 `bag_exp1_pack`（`218.5 MiB` 未压缩 `640×480 bgr8`）直写 `/mnt/e` DrvFS sqlite3，触发 `rosbag2_cpp` 告警 `Total lost: 77`（`left/right` 各丢 10 帧，`imu` 丢 17 条），且 `metadata.yaml` 默认保存 `history: 3`（`SYSTEM_DEFAULT = KEEP_LAST(10)`），配合 WSL `net.core.rmem_max=212992` 在 `1.5×` 回放时仅收到 `69/128` 张左图。  
   **修复**：`--max-cache-size 536870912`（`512 MiB`）+ `qos_reliable_record.yaml`（`keep_last(512)`/`reliable`）+ `--read-ahead-queue-size 5000 --wait-for-all-acked 5000`，先写 Linux `/tmp` 再持久化至 `data/runs/w11_ros2/` → **录包 0 丢失（`1,099` / `2,109` 条全收齐）**。
2. **大图跨话题 DDS 偏斜击穿 `max_wait=60 ms`**：`bag_exp1_pack`（`236.15 MiB`）零丢包回放时，`/stereo/left/image_raw` 与 `/stereo/right/image_raw` 两条独立 `921 KB` 话题出现 **`298.58 ms`** 跨话题到达偏斜（直连仅 `64.06 ms`），导致严格按实时到达顺序喂给 `FramePairer`（`max_wait=60 ms`）时把 `140` 帧合法淘汰为 `wait_timeout`（只剩 `55` 对）。  
   **修复**：不静默放宽 `max_wait=60 ms`，而在 `pair_diagnostics_node` 增加 `cross_side_max_skew_ms` 遥测并区分 `ordering_mode=online`（暴露真实 DDS 偏斜风险）与 `deterministic_stamp_merge`（按 `(stamp_ns, side)` 稳定归并后再用同一 `max_wait=60 ms` 喂给 `FramePairer`）。

## 4. 实测验证结果（`w11_verify_bag.py`: `verdict=PASS`, `failures=0`）

编译状态：`stereo_imu_msgs` 与 `stereo_imu_ros2` Release 构建零代码警告（`-Wall -Wextra -Wpedantic`；仅 DrvFS 出现 `0.4–0.6 s` `gmake` 时钟偏斜提示）。

### 4.1 实验一：真实 DV20 `640×480 bgr8` 解码克隆包（`bag_exp1_pack` = `236.15 MiB`，`1,099` msgs）

输入：`ab_mjpg_640x480_25fps/frames.mjpgpack`（`135` 帧，`crc_bad=0`），注入 `offset_right=+5.0 ms`、`drop_every_right=25`、`dup_every_left=40`、`inject_restart_at=70`（`gen 1→2`）；`L=138, R=130, IMU=248`。

| 路径 | `ordering_mode` | `max_skew_ms` | `pairs` | `pair_rate` | `win_drop` | `timeout` | `dup` | `gen_flush` | `\|Δt\|` P50/P99/Max |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| ROS 2 直连 | `online` | 64.06 | **129** | **0.93478** | 0 | 5 | 3 | 2 | 5.000 / 5.000 / 5.000 ms（`N=129`） |
| rosbag2 回放 | `online`（raw） | **298.58** | 55 | 0.39855 | 11 | 140 | 3 | 4 | 5.000 / 5.000 / 5.000 ms（`N=55`） |
| rosbag2 回放 | `deterministic_stamp_merge` | 298.58（rx） | **129** | **0.93478** | 0 | 5 | 3 | 2 | 5.000 / 5.000 / 5.000 ms（`N=129`） |

- 守恒校验：直连/归并 `2×129 + 5 + 3 + 2 = 268`；原始在线 `2×55 + 11 + 140 + 3 + 4 = 268`（`= 138 + 130`）。
- 逐路 `(generation, sequence, dq_ns)` 有序序列在全部 3 路径 **100% 相同**；直连与 `stamp_merge` 的 **129 对配对元组逐条完全一致**；`orphan=0`、`dim/fid_mismatch=0`、`stamp_roundtrip_errors=0`、`tf_ok=true`、`IMU dt P50/P99/Max = 20.000/20.000/20.000 ms`。

### 4.2 实验二：`w03_dual_clean_10s` 双路自由运行对账（`bag_exp2_dual` = `2.20 MiB`，`2,109` msgs）

输入：真实 DV20 左路 `267` 帧 + 回放右路 `251` 帧（共 `518` 帧，保留 `bad_jpeg_soi=2` 原始 `drop_reason`），`IMU=501`；全部在 **`ordering_mode=online`** 下与 W04 `w04_pair_replay` 直跑对比（包回放 `max_skew = 57.07–58.97 ms < 60 ms`）：

| 窗口 | `W04 C++` / `rosbag2 online` `pairs` | `pair_rate` | `win_drop` | `timeout` | `\|Δt\|` Mean / P50 / P99 / Max |
|---|---:|---:|---:|---:|---|
| `1 ms` | **11 / 11** | **0.04120** | 483 | 13 | 0.524 / 0.575 / 0.921 / 0.921 ms（`N=11`） |
| `5 ms` | **65 / 65** | **0.24345** | 321 | 67 | 2.598 / 2.642 / 4.863 / 4.863 ms（`N=65`） |
| `15 ms` | **202 / 202** | **0.75655** | 47 | 67 | 7.572 / 7.112 / 14.837 / 14.927 ms（`N=202`） |

- 守恒校验：`2×11+483+13 = 2×65+321+67 = 2×202+47+67 = 518 = 267+251`。
- `ROS 2 Live (5 ms)` 与 `rosbag2 online (5 ms)` 的 **65 对配对元组逐条一致**，三个窗口与 W04 C++ 基线差异均为 **0**。

验证图表（已 `.gitignore`）：`data/runs/w11_ros2/w11_rosbag_parity.png`（汇总 JSON：`data/runs/w11_ros2/w11_verify.json`）。

## 5. 结论边界与未验证项

- **已证实**：ROS 2 Humble 发布/订阅、REP-103 `frame_id`/静态 TF、可逆单调时间转换、`Image+CameraInfo+FrameMeta` 精确对齐、`/diagnostics`、真实 `640×480 bgr8` 录包零丢失回放，以及与 W04 `FramePairer` 逐帧/逐对完全一致。
- **工程限制与显式标注**：
  1. 本次 rosbag 内 IMU 为 **`synthetic_static_50hz`**（与图像同 `CLOCK_MONOTONIC` 域，非实机采集；板端 ATK-ALPHA `ICM-20608` 正在 50 Hz 运行，目标地址指向未连接的 `以太网 2`）；
  2. `CameraInfo` 与 `/tf_static` 为名义未标定占位值（待 W10 双目标定与 W12 联标替换）；
  3. 实验二使用 `64×48 mono8` `csv_placeholder`（因 `w03_dual_clean_10s` 未落盘双路 `.mjpgpack`）；实验一使用真实解码 DV20 `640×480 bgr8` 克隆图像；
  4. 无硬件外触发或物理曝光同步结论；`BEST_EFFORT`、浅队列、进程内通信与周期阻塞压测见下一步 **W17**。
