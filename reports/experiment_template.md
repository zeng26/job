# 实验记录：<run_id / 实验名称>

> 复制自 `reports/experiment_template.md`，每次实验保留一份独立记录。原始 CSV、`.mjpgpack` 与图表放在 `data/runs/<run_id>/`。

- **日期**：YYYY-MM-DD
- **问题与预期**：
- **硬件、系统、依赖、提交号**：
  - 宿主机 / 板端：
  - 内核版本（`uname -a`）：
  - 相机型号 / USB busid / `/dev/video*`：
  - 仓库 commit（`git rev-parse --short HEAD`）：
- **输入数据、固定条件、唯一改变量**：
  - 分辨率 / 格式 / 目标 FPS / 曝光与增益设置：
  - 固定负载（网络、推理、后台进程）：
  - 唯一改变量：
- **运行命令和原始日志路径**：
  - 命令：
  - 原始目录：`data/runs/<run_id>/`
  - `run_manifest.json` 退出码：`capture_rc=` / `analyze_rc=`
- **双口径计数与基线对照**：
  - `raw_dequeued` / `valid_decoded` / `invalid_or_error` / `driver_seq_missing` / `queue_drop_oldest` / `logger_dropped`：
  - 间隔分布（样本数 `N=`，P99 = 排序第 `ceil(0.99 × N)` 项）：
    - 基线组：P50 / P95 / P99 / Max (ms)
    - 改动组：P50 / P95 / P99 / Max (ms)
- **失败次数、丢弃原因、资源开销**：
  - 断流 / poll 超时 / `V4L2_BUF_FLAG_ERROR` / 损坏帧详情：
  - `drop_reason` 分布：
  - CPU / RSS / fd 变化：
- **结论能覆盖的范围（边界）**：
  - 本次证据实际证明了什么：
  - 本次**不能**声称什么（如硬件曝光同步、跨时钟精度、板端性能等）：
- **下次只改哪一项**：
