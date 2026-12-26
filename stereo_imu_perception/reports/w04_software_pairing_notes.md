# W04｜软件配对（最近邻一对一、`1/5/15 ms` 窗口对照与异常测试）

> 对应主计划第 3 节 W04（01-18 至 01-24）：按同一时钟域最近邻一对一匹配，设置等待上限，记录丢弃原因；对 `1、5、15 ms` 窗口做对照，重复帧和乱序测试通过。  
> 日期：2026-12-26 ｜ 模块：`stereo_imu_perception/sync/`（C++11 无第三方依赖，兼容 ARMv7 Linaro GCC 4.9.4）

## 1. 实现与验证命令

- 核心头文件：[frame_pairer.hpp](file:///e:/job/stereo_imu_perception/sync/include/frame_pairer.hpp)（`trigger_id` 优先、`stamp_ns` 排序 + `reorder_hold_ns` 乱序保持、全局最近邻一对一匹配、`(generation, sequence)` 滑动去重、时钟域一致性检查、`generation` 递增清队、等待超时/超窗分类丢弃与有界缓冲溢出淘汰）。
- 单元测试：[test_frame_pairer.cpp](file:///e:/job/stereo_imu_perception/sync/tests/test_frame_pairer.cpp)（5 组测试：1/5/15 ms 窗口、重复帧与乱序优选、代次重启与错时钟域、等待超时与 `trigger_id` 优先、缓冲溢出）。
- 回放对照与绘图：[w04_pair_replay.cpp](file:///e:/job/stereo_imu_perception/sync/src/w04_pair_replay.cpp)、[w04_plot.py](file:///e:/job/stereo_imu_perception/bench/w04_plot.py)。

已通过：
- CMake Release 编译（零警告）+ CTest `2/2 Passed`（`test_buffer_manager` + `test_frame_pairer`）
- ASan + UBSan 跑通 `test_frame_pairer` 全部 5 组用例（零内存错误/零 UB）
- ARMv7 Linaro GCC 4.9.4 `-std=c++11 -Wall -Wextra -fsyntax-only` 通过（`ARM_W04_OK`）

## 2. 实验一：第 5 节受控克隆回放（真实 `w01_baseline10m_20261226` 前 2,000 帧）

注入条件：`offset_right=+5.0 ms`、`drop_every_right=100`（丢 19 帧）、`dup_every_left=250`（重 7 帧）、`reorder_every_right=50`（相邻交换）、`inject_restart_at=1000`（`generation 1→2`）、`max_wait=60 ms`、`reorder_hold=10 ms`。  
`left_received=2,007`（`left_seq_gap=0`），`right_received=1,981`（`right_seq_gap=94`，含 19 处注入丢帧与乱序交换引起的序列回跳）。

| 窗口 | `valid_pairs` | 配对率 `pairs/max(L,R)` | `window_exceeded` | `wait_timeout` | `duplicate` | `gen_flush` | `|Δt|` P50/P99/Max |
|---|---:|---:|---:|---:|---:|---:|---|
| `1 ms` | 0 | **0.00%** | 3,964 | 15 | 7 | 2 | - |
| `5 ms` | **1,971** | **98.21%** | 0 | 37 | 7 | 2 | **5.000 / 5.000 / 5.000 ms**（`N=1,971`） |
| `15 ms` | **1,971** | **98.21%** | 0 | 37 | 7 | 2 | **5.000 / 5.000 / 5.000 ms**（`N=1,971`） |

- 守恒校验：`2 × 1,971 + 37 + 7 + 2 = 3,988 = 2,007 + 1,981`。
- `7/7` 重复帧全部拦截；重启边界 `generation 1→2` 立即清空 `2` 帧旧代待配对帧；`1,971` 对全部精确配准（`|Δt| = 5.0000 ms`，无一错配）。
- 注：`37` 个 `wait_timeout` = `19` 处右路注入丢帧导致的单边孤帧 + `9` 对在 `baseline10m` 真实 `63–98 ms` 间隔处叠加强制乱序交换、超过 `max_wait=60 ms` 的晚到帧。工程启示：`max_wait` 必须大于实测最大帧间隔 + 乱序延迟，否则晚到帧会被主动淘汰。

## 3. 实验二：真实无同步双路自由运行（`w03_dual_clean_10s/frames.csv`）

`left` 为真实 DV20（~26.8 FPS，267 帧），`right` 为 25.0 FPS 回放（251 帧），无硬件同步，`max_wait=60 ms`、`reorder_hold=10 ms`、`left_seq_gap=0`、`right_seq_gap=0`。

| 窗口 | `valid_pairs` | 配对率 `pairs/max(L,R)` | `window_exceeded` | `wait_timeout` | `|Δt|` Mean / P50 / P99 / Max |
|---|---:|---:|---:|---:|---|
| `1 ms` | 11 | **4.12%** | 483 | 13 | 0.524 / 0.575 / 0.921 / 0.921 ms（`N=11`） |
| `5 ms` | 65 | **24.34%** | 321 | 67 | 2.598 / 2.642 / 4.863 / 4.863 ms（`N=65`） |
| `15 ms` | 202 | **75.66%** | 47 | 67 | 7.572 / 7.112 / 14.837 / 14.927 ms（`N=202`） |

对比图已生成于本地 `data/runs/w04_pairing/w04_window_compare.png`（已 `.gitignore`）。

## 结论与边界
- **已证实**：软配对器在 `1/5/15 ms` 窗口、重复帧、乱序到达、时钟域错配、`generation` 重启清队、等待超时和 `trigger_id` 优先路径上行为精确且无内存错误。
- **工程权衡**：无硬件触发同步时，把窗口从 `1 ms` 放宽到 `15 ms` 可将配对率从 `4.12%` 提至 `75.66%`，但会放行高达 `14.84 ms` 的双目时间差，且仍有约 `24%` 未配对——这正是后续需要硬件外触发（W06/W09）的直接动机。
- **不能声称**：以上实验均为回放/模拟及非同步流软件配对，不代表物理曝光同步精度。
