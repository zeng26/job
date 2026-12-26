# W01 逐日执行清单（2026-12-28 至 2027-01-03）

> 对应主计划第 2 节与第 1.4 节。每周预算 16 小时，每项完成后勾选并填写 `data/runs/<run_id>/` 证据路径。

## 开跑前必读红线

- 先读 [status_audit_20261123_frame_validity.md](../../from_workstation/imx6ull_edge_node/docs/status_audit_20261123_frame_validity.md)：旧 C 组 29.71 FPS 含大量极小/无效 JPEG，不能当有效解码帧率。
- 本机 Python 分析脚本**必须**用 `/usr/bin/python3`（带 `cv2`/`numpy`/`matplotlib`），不要误用 conda base。
- 本仓只记录**亲自复现**且退出码为 `0` 的实验结果；失败轮次保留原始日志，不覆盖、不吞错。

## 逐日任务

- [x] **12/28（2h）｜环境与设备体检**（已于 2026-12-26 提前完成）  
  执行 `usbipd attach --wsl --busid <id>`（如用 DV20）和 `bash bench/w01_env_probe.sh /dev/video0`。  
  完成标志：保存 `data/runs/probe_*/` 设备清单、支持格式、控制项与实际协商格式。  
  证据路径：`data/runs/probe_20261226_150822/probe.txt`（DV20 busid `7-2` → `/dev/video0`）

- [x] **12/29（2h）｜源码跟读与生命周期图**（已于 2026-12-26 整理完成；口述复练仍建议过一遍）  
  跟读 `capture/src/w01_capture.cpp` 从 `open` → `QUERYCAP` → `G_FMT`/`S_FMT` → `REQBUFS`/`QUERYBUF`/`mmap` → `QBUF` → `STREAMON` → `poll`/`DQBUF`/`QBUF` → `STREAMOFF` → `munmap`/`REQBUFS(0)`/`close`。  
  完成标志：画出一张缓冲区所有权（驱动 ↔ 应用）生命周期图。  
  证据路径：`reports/w01_v4l2_lifecycle_walkthrough.md`

- [x] **12/30（2h）｜时间戳与标志位手查**（已于 2026-12-26 提前验证，`clock_id=monotonic`、`stamp_kind=driver_soe`、`v4l2_flags=0x12001`）  
  运行短采集：`bash bench/w01_run.sh --profile smoke --dev /dev/video0 --duration 5`（至少 100 帧）。  
  手查 `frames.csv` 首尾 5 帧及任意异常行的 `clock_id`、`stamp_kind`、`driver_ns`、`dq_ns`、`v4l2_flags_hex`、`sequence`、`bytes_used`。  
  完成标志：能解释 `driver_ns` 与 `dq_ns` 的差值以及驱动时间戳来源（SOE/EOF/COPY）。  
  证据路径：`data/runs/ab_mjpg_640x480_25fps/`、`data/runs/w01_smoke_20261226_151107/`、`reports/w01_dv20_and_backpressure_20261226.md`

- [x] **12/31（2h）｜10 分钟单路采集基线**（低照度 `lum~22` 已于 2026-12-26 完成；亮帧 `lum~100` 与 `save-every 0` 纯零 I/O 对照待补）  
  关闭网络转发与推理，执行：`bash bench/w01_run.sh --profile baseline10m --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25`。  
  （可选补一组纯零 I/O：`--save-every 0`，用于对比异步存盘开销。）  
  完成标志：原始 CSV、`.mjpgpack`、`run_manifest.json`、退出码齐全，`raw_dequeued` 与 `valid_decoded` 双口径对账完成。  
  证据路径：`data/runs/w01_baseline10m_20261226/`（`15,972/15,973 = 99.99%`、`drv_miss=0`、`q_drop=0`、`rc=0/0`）、`reports/w01_baseline10m_20261226.md`

- [x] **01/01（2h）｜间隔分布与跳号统计**（已于 2026-12-26 基于 `w01_baseline10m_20261226` 完成）  
  检查 `w01_analyze.py` 生成的 `analysis/summary.json`、`analysis/summary.md`、`analysis/dq_interval_hist.png` 与 `analysis/timeline.png`。  
  完成标志：得到相邻出队间隔分布图、平均 FPS、P50/P95/P99（明确 `N`）、序号跳变次数。  
  证据路径：`data/runs/w01_baseline10m_20261226/analysis/`（`N=15,972`、`raw_dq_fps=26.62`、`P50=30.39 ms`、`P95=63.48 ms`、`P99=63.84 ms`、`Max=98.82 ms`）

- [ ] **01/02（4h）｜慢消费 vs 驱动阻塞对照 + C++ 练习**（20 s 暗帧实机对照已完成，亮帧 60 s 与 RAII/移动语义练习待补）  
  1. `bash bench/w01_run.sh --profile slow-consumer --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25 --duration 60 --consumer-delay-ms 50`  
  2. `bash bench/w01_run.sh --profile inline-stall --dev /dev/video0 --fmt MJPG --width 640 --height 480 --fps 25 --duration 60 --inline-delay-ms 50`  
  3. 练习 RAII 与移动语义（为 W02 缓冲区封装做准备）。  
  完成标志：用两份 CSV 实证区分**驱动序号缺口**（`driver_seq_missing`）与**有界队列主动淘汰**（`queue_drop_oldest`）。  
  证据路径：`data/runs/w01_live_slow_consumer_20s/`（`drv_miss=0, q_drop=124`）、`data/runs/w01_live_inline_stall_20s/`（`drv_miss=124, q_drop=0`）、`reports/w01_dv20_and_backpressure_20261226.md`

- [ ] **01/03（2h）｜干净复跑、复盘与口述**  
  从头复跑一次关键命令，用 `reports/experiment_template.md` 写一页复盘，口述一次 MMAP 与缓冲池复制的关系。  
  完成标志：`README.md` 与复盘记录更新完毕，含命令、结果、局限和 W02 下一步。  
  证据路径：

## W01 验收自检

- [x] 10 分钟原始 CSV 与 `run_manifest.json` 齐全，退出码为 0。（注：`lum~22` 条件，亮帧待补）
- [x] 同时报告 `raw_dequeued` 与 `valid_decoded`（非仅凭文件字节数）。
- [x] 有一张间隔分布图与明确 sample 数 `N` 的 P99。
- [x] 有一次慢消费 / 断流复盘，能区分 `driver_seq_missing` 与 `queue_drop_oldest`。（`slow-consumer` vs `inline-stall` 20 s 实机对照已完成）
- [x] 记录清楚哪些是在 WSL2 UVC 上测得的，哪些尚未在 i.MX6ULL 上复核。
