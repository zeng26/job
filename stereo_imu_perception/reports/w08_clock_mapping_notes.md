# W08｜跨时钟线性拟合（`host ≈ a × mcu + b`、长 RTT 剔除与复位重拟合）

> 对应主计划第 3 节 W08（02-15 至 02-21）：估计主机时间 ≈ `a × MCU 时间 + b`，剔除长往返异常值，复位后重新拟合。验收：固定偏移和线性拟合在独立测试段的残差图。  
> 日期：2026-12-26 ｜ 模块：`stereo_imu_perception/sync/`（C++11 无第三方依赖，兼容 ARMv7 Linaro GCC 4.9.4）

## 1. 实现与工程要点

- 核心头文件：[clock_mapper.hpp](file:///e:/job/stereo_imu_perception/sync/include/clock_mapper.hpp)
  - **中心化高精度回归**：以窗口锚点 `(mcu_anchor_ns, host_anchor_ns)` 平移并用 `long double` 累加中心化最小二乘 `Sxx`/`Sxy`，消除运行数千秒（`10^12–10^13 ns`）下朴素 OLS 的灾难性有效数字抵消。
  - **三级异常值剔除**：
    1. 硬上限过滤：`rtt_ns > max_rtt_ns`（默认 `5 ms`）直接拒收（`rtt_exceeds_max`）；
    2. 自适应 RTT 尖峰过滤：`rtt_ns > min(max_rtt_ns, median(rtt) + max(0.2 ms, 4.0 × 1.4826 × MAD))`（`rtt_outlier_spike`）；
    3. 两阶段残差稳健回归：初拟合后剔除 `|r - med(r)| > max(0.15 ms, 4.5 × 1.4826 × MAD)` 的非对称单向延迟离群点再重拟合（`residual_outlier`）。
  - **严格复位与防混代语义**：检测到 `generation` 递增，或同代内 `mcu_ts_ns` 向后跳变（`detect_backward_mcu_reset=true`）时，立即清空滚动窗口并失效旧模型（`valid=false`），拒绝旧代 `generation` 查询与样本（`stale_generation`），绝不混用复位前后数据。
  - **公平对照基线**：在同一组内点上同时计算 `fixed_offset_median_ns` 与 `fixed_offset_mean_ns`，在独立留出测试段冻结模型评估，零数据泄漏。
  - **通用统计口径**：`summarize_abs_errors()` 统一采用精确 `sorted[ceil(p × N) - 1]` 并附带样本量 `N`。
- 单元测试：[test_clock_mapper.cpp](file:///e:/job/stereo_imu_perception/sync/tests/test_clock_mapper.cpp)（6 组测试）
- 回放与绘图工具：[w08_clock_replay.cpp](file:///e:/job/stereo_imu_perception/sync/src/w08_clock_replay.cpp)（支持 `--simulate` 与真实采集 `--input-csv` 双模式）、[w08_plot.py](file:///e:/job/stereo_imu_perception/bench/w08_plot.py)

## 2. 验证结果

- **CMake Release 编译**：零警告；`ctest --output-on-failure` **`3/3 Passed`**（`test_buffer_manager`、`test_frame_pairer`、`test_clock_mapper`，总耗时 `0.06 s`）。
- **ASan + UBSan**：`-std=c++11 -Wall -Wextra -Wpedantic -Wshadow -Wconversion` 零警告，`6/6` 用例全过：
  - `test_exact_linear_and_drift_ppm`（`10,000 s` 基线、`+50 ppm`）：`drift=50 ppm, err=0 ns`
  - `test_long_rtt_and_asymmetric_outlier_rejection`：硬上限 / 软 RTT 尖峰 / 非对称 `1.2 ms` 偏差全部拦截，`drift=35 ppm`
  - `test_fixed_offset_vs_linear_heldout`：`fixed_max=11.9795 ms` vs `lin_p99=4.48e-07 ms`
  - `test_generation_reset_and_stale_rejection`：`gen 1→2` 复位清空并拒收旧代，`gen2 drift=-25 ppm`
  - `test_backward_mcu_jump_auto_reset`：未递增 `generation` 的时间回跳自动触发重拟合（`fit_epoch=2`）
  - `test_invalid_order_insufficient_span_and_window_cap`：逆序拒收、跨度不足保持 `!is_fitted()`、滚动窗口上限 `8` 生效
- **ARMv7 Linaro GCC 4.9.4**：`-std=c++11 -Wall -Wextra -fsyntax-only` 通过（`ARM_W08_OK`）。

## 3. 受控仿真实验（模拟数据，冻结模型独立留出测试）

> **明确标注**：当前无 GD32 外触发板，且尚未从板端 `ICM-20608` 抓取双端 RTT 探测流；以下为**受控仿真**（`--simulate`，种子 `20261226`，`1,080` 条 `2 Hz` 探测，基线主机运行时间 `1,000 s`，标称 RTT `800 ± 55 μs`，叠加硬 RTT 尖峰 `8–35 ms`、软尖峰 `1.2–3.8 ms` 和非对称单向延迟）。`w08_clock_replay --input-csv` 已就绪，后续接入真实板端或 GD32 RTT 日志即可直接复跑。

- **Gen 1（`0–120 s` 训练 `240` 点 → 冻结模型 → `120–360 s` 独立测试 `480` 点）**
  - 注入频偏 `+45.00 ppm` → 拟合斜率 `1.000044984189`（**`+44.98 ppm`**），训练窗口内点 `220/227`（硬上限剔除 `13` 点，自适应 MAD 剔除 `7` 点），RTT 自适应阈值 `1.033 ms`（中位数 `804.8 μs`）。
  - 独立测试段被 RTT 过滤器拦下 `61` 点，接受 **`N=419`**：
- **Gen 2（`t=360 s` 模拟 MCU 复位，`generation 1→2`、`mcu_ts` 归零 → `40 s` 重拟合 `80` 点 → `140 s` 独立测试 `280` 点）**
  - 注入频偏 `-32.00 ppm` → 拟合斜率 `0.999967817824`（**`-32.18 ppm`**），训练窗口内点 `75/78`（硬上限剔除 `2` 点，自适应 MAD 剔除 `3` 点）。
  - 独立测试段被 RTT 过滤器拦下 `36` 点，接受 **`N=244`**：

| 测试段 | 拟合方法 | `N` | Mean (ms) | RMSE (ms) | P50 (ms) | P95 (ms) | **P99 (ms)** | **Max (ms)** |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Gen 1 留出段 | 固定偏移（训练集中位数） | 419 | 8.0460 | 8.6237 | 8.0035 | 12.9660 | **13.4081** | **13.5097** |
| Gen 1 留出段 | **线性拟合（`a × mcu + b`）** | 419 | 0.0103 | 0.0130 | 0.0086 | 0.0275 | **0.0329** | **0.0420** |
| Gen 2 复位留出段 | 固定偏移（训练集中位数） | 244 | 2.9337 | 3.2089 | 2.9132 | 4.9128 | **5.0862** | **5.1039** |
| Gen 2 复位留出段 | **线性拟合（`a × mcu + b`）** | 244 | 0.0201 | 0.0237 | 0.0193 | 0.0441 | **0.0549** | **0.0595** |

- 统计汇总：`generation_resets=1`、`backward_mcu_resets=0`、训练期 `rejected_rtt_max=15`、`rejected_rtt_outlier=10`、`rejected_residual_outlier=0`（对称/单向非对称长 RTT 均已被自适应 RTT 阈值前置拦下）；`gen1_test_rtt_rejected=61`、`gen2_test_rtt_rejected=36`。
- 残差对比图已生成于本地 `data/runs/w08_clock/w08_clock_residuals.png`（已 `.gitignore`），包含 Gen 1 留出残差、Gen 2 复位重拟合与留出残差、以及全时段 RTT 过滤散点图（对数轴）。

## 4. 实机实验：Windows 主机 QPC ↔ ATK-ALPHA i.MX6ULL `CLOCK_MONOTONIC`（180 s 以太网 UDP）

- 新增轻量级板端回显端 [w08_udp_ts_echo.c](file:///e:/job/stereo_imu_perception/sync/src/w08_udp_ts_echo.c)（Linaro GCC 4.9.4 `-std=c99 -O2 -Wall -Wextra -Werror` 零警告，`13,143 B`）与主机端探测脚本 [w08_udp_clock_probe.py](file:///e:/job/stereo_imu_perception/bench/w08_udp_clock_probe.py)。
- **工程避坑与安全边界**：
  - 探测脚本先自测时钟粒度：Windows Python 3.12 下 `time.monotonic_ns()` 粒度粗糙（`2,000` 次循环未跳变，`min_step=-1`），改用 **`time.perf_counter_ns()`（QPC，`min_step=100 ns`）**；
  - `w08_udp_ts_echo` 仅部署到开发板纯内存 `/tmp`（只读根文件系统与 Flash 零写入），运行结束后自动停止并清理 `/tmp` 临时文件，未触碰 `edge_ota_gateway` / `edge_av_terminal`。
- **实机采样**：`180 s` @ `5 Hz`（`900/900` 零超时，以太网 `100 Mbps` 直连，`169.254.63.36 ↔ 169.254.213.175:9208`）：
  - RTT 实测：`min=368.6 μs`、`P50=471.7 μs`、`P99=792.5 μs`、`max=1,235.4 μs`。
- **冻结模型独立留出评估**（前 `40%` = `360` 点 / `~72 s` 训练 → 冻结模型 → 后 `60%` = `540` 点 / `~108 s` 独立测试，`w08_clock_replay.cpp` 同步修复了 Windows CSV 末尾 `\r` 剥离）：
  - 拟合斜率 **`1.000061016092`**（相对频偏 **`+61.02 ppm`**，训练内点 `353/360`，自适应 RTT 阈值 `679.85 μs`，训练 RTT 中位数 `479.85 μs`）。
  - 测试段拦下 `17` 个 RTT 尖峰，接受 **`N=523`**（`gen1_test_rtt_rejected=17`，训练期 `rejected_rtt_outlier=7`）：

| 测试段 | 拟合方法 | `N` | Mean (ms) | RMSE (ms) | P50 (ms) | P95 (ms) | **P99 (ms)** | **Max (ms)** |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 实机留出段（`72–180 s`） | 固定偏移（训练集中位数） | 523 | 5.4164 | 5.7370 | 5.4375 | 8.3730 | **8.6463** | **8.7193** |
| 实机留出段（`72–180 s`） | **线性拟合（`a × board + b`）** | 523 | 0.0221 | 0.0273 | 0.0202 | 0.0472 | **0.0728** | **0.1197** |

- **实机物理意义**：两台物理机器的相对频偏达 **`+61.02 ppm`（约 `3.66 ms/min`）**——若只用固定偏移，仅 **`~82 s`** 就会漂出 `5 ms` 配对窗口；线性拟合将独立留出段 P99 残差压至 **`0.0728 ms`**（较固定偏移降低约 **118.8 倍**）。
- 实机残差对比图已生成于本地 `data/runs/w08_clock/w08_live_imx6ull_residuals.png`（已 `.gitignore`）。

## 5. 结论与诚实边界

- **已证实**：中心化 `long double` 线性映射在**受控仿真**（双代复位 + 大幅长 RTT + 非对称延迟）和**实机以太网 UDP**（主机 QPC ↔ ATK-ALPHA i.MX6ULL `CLOCK_MONOTONIC`，`+61.02 ppm` 相对晶振频偏）两条链路上均能稳定拟合斜率并显著消除线性漂移。
- **尚未验证**：本轮实机测试覆盖的是主机与 i.MX6ULL Linux 间 UDP 跨时钟映射（未包含板端 `gen 1→2` 物理重启重拟合、UART/SPI 路径或 GD32 外触发脉冲），也不代表相机物理曝光同步精度。
- 注：`live_summary.json` 中 `drift1_injected_ppm`/`drift2_injected_ppm` 为 CLI 默认占位字段，在 `replay_csv` 模式下不代表实机真值。
