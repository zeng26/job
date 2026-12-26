# W01 12/29｜V4L2 缓冲区生命周期、所有权与时间戳走读

> 对应主计划第 2 节 `12/29`（跟读 `open` → `STREAMOFF`，画出缓冲区生命周期图，口述 MMAP 与缓冲池复制关系）。  
> 全部行号均对应 [w01_capture.cpp](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp)（当前 `main` 提交 `efc9c10`）。

## 1. 全链路调用与缓冲区所有权流转图

```mermaid
flowchart TD
    A["open(O_RDWR | O_NONBLOCK)\n+ VIDIOC_QUERYCAP (L177-L206)"] --> B["VIDIOC_G_FMT -> 匹配则跳过\n否则 VIDIOC_S_FMT 重试3次 (L208-L261)"]
    B --> C["VIDIOC_S_PARM / G_PARM\n协商帧率 (L263-L283)"]
    C --> D["VIDIOC_REQBUFS(count=4, MMAP)\n-> QUERYBUF -> mmap() (L285-L325)"]
    D --> E["初始 4 次 VIDIOC_QBUF\nowner: DRIVER (L335-L350)"]
    E --> F["VIDIOC_STREAMON\n启动采集 (L351-L358)"]

    F --> G["poll(POLLIN | POLLPRI)\n(L360-L379)"]
    G -->|READY| H["VIDIOC_DQBUF + 立即读 CLOCK_MONOTONIC\nowner: DRIVER -> APPLICATION (L381-L409)"]
    G -->|TIMEOUT| T["累计连续超时; >=6 退出码3\n(不假返回0)"]
    G -->|POLLERR/POLLHUP/POLLNVAL| ERR["记录致命错误; 退出码4"]

    H --> V["validate_frame()\nERROR标志 / bytes<=length / SOI+EOI\n(L506-L554)"]
    V --> Q{"是否启用消费队列\n(save_pack 或 consumer_delay>0)"}
    Q -->|是| P["memcpy 到 BoundedFramePool\n(满则 DropOldest 淘汰最旧槽) (L740-L788)"]
    Q -->|否| D0["直接投递 FrameRecord\n到 AsyncCsvWriter (零载荷拷贝)"]
    P --> R["可选 inline_delay_ms (阻塞对照)\n-> VIDIOC_QBUF\nowner: APPLICATION -> DRIVER (L411-L430)"]
    D0 --> R
    R --> G

    P -.-> CS["Consumer 线程 cv_.wait()\n可选 consumer_delay_ms\n写 .mjpgpack (CRC32) -> AsyncCsvWriter (L791-L809, L1037-L1070)"]

    T --> S["VIDIOC_STREAMOFF (L432-L443)"]
    ERR --> S
    G -->|到达duration/max_frames/信号| S
    S --> CL["munmap -> REQBUFS(0) -> close(fd)\n(L445-L466)"]
    CL --> J["request_stop() -> consumer.join()\n-> flush pack & AsyncCsvWriter\n-> 校验账本不变量与 fd 泄漏"]
```

## 2. 分阶段源码对照与关键防坑点

| 阶段 | 代码位置 | 关键 `ioctl` / 系统调用 | 为什么这样做（踩坑来源） |
|---|---|---|---|
| 打开与能力校验 | `V4l2Device::open_device` [w01_capture.cpp#L177-L206](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L177-L206) | `open(..., O_RDWR \| O_NONBLOCK)`、`VIDIOC_QUERYCAP` | 用 `V4L2_CAP_DEVICE_CAPS` 判定节点本身是否具备 `VIDEO_CAPTURE` 与 `STREAMING`，避免误开 `/dev/video1` metadata 节点 |
| 格式协商保护 | `V4l2Device::set_format` [w01_capture.cpp#L208-L261](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L208-L261) | `VIDIOC_G_FMT`、`VIDIOC_S_FMT` | 先读当前格式，已匹配则跳过重复 `S_FMT`，避免杰理 DV20 UVC Probe 控制死锁；失败最多重试 3 次（250 ms 退避），并打印驱动改写后的实际宽高/格式 |
| 申请与零拷贝映射 | `V4l2Device::request_and_mmap` [w01_capture.cpp#L285-L325](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L285-L325) | `VIDIOC_REQBUFS`、`VIDIOC_QUERYBUF`、`mmap` | 拒绝 `< 2` 个缓冲；逐个记录真实 `buf.length`（后续用于 `bytes_used <= buf_length` 越界保护）；`mmap` 映射内核 VB2 缓冲到用户态虚拟地址，消除内核→用户态的第一份拷贝 |
| 入队与启流 | `V4l2Device::start_streaming` [w01_capture.cpp#L335-L358](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L335-L358) | `VIDIOC_QBUF` × 4、`VIDIOC_STREAMON` | 先把所有缓冲交回驱动队列（`owner=DRIVER`），再启流；若先启流后无空缓冲，驱动会立刻丢首帧 |
| 等待与出队 | `poll_frame` [w01_capture.cpp#L360-L379](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L360-L379) / `dequeue_frame` [w01_capture.cpp#L381-L409](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L381-L409) | `poll`、`VIDIOC_DQBUF`、`clock_gettime(CLOCK_MONOTONIC)` | `poll` 返回三态（`READY`/`TIMEOUT`/`FATAL_ERROR`），区分超时与掉线（`POLLHUP`/`POLLERR`）；`DQBUF` 一返回立即采 `dq_ns`，并将所有权转为 `APPLICATION` |
| 帧校验 | `validate_frame` [w01_capture.cpp#L506-L554](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L506-L554) | 读取 `v4l2_flags`、`bytes_used`、SOI/EOI | 优先查 `V4L2_BUF_FLAG_ERROR` 和 `bytes_used <= buf_length`（防越界解引用）；SOI/EOI 容忍尾随 `0x00`，**不设** 4 KiB 硬下限（避免误拒高压缩合法帧） |
| 归还与防重复入队 | `V4l2Device::requeue_frame` [w01_capture.cpp#L411-L430](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L411-L430) | `VIDIOC_QBUF` | 若 `owner != APPLICATION` 直接报错拒绝，从源头杜绝 double-QBUF |
| 安全停流与析构 | `stop_streaming` / `close_device` [w01_capture.cpp#L432-L466](file:///e:/job/stereo_imu_perception/capture/src/w01_capture.cpp#L432-L466) | `VIDIOC_STREAMOFF`、`munmap`、`REQBUFS(0)`、`close` | 严格逆序释放，并用 `fd_before == fd_after` 实证零 FD 泄漏 |

## 3. MMAP 与用户态缓冲池复制关系（面试口述要点）

1. **`MMAP` 消除了哪一次拷贝？**  
   消除了 `VIDIOC_DQBUF` 时从 **内核 VB2 缓冲区 → 用户态** 的拷贝。`mmap()` 把同一组物理内存页映射到进程虚拟地址空间，`DQBUF` 只交还缓冲索引（`buf.index`）和元数据（`sequence`/`timestamp`/`bytesused`/`flags`），**不会搬运图像像素**。
2. **那为什么初版 `BoundedFramePool` 还要 `memcpy` 一次？**  
   因为内核缓冲只有 **4 个**（`bufs=4`），且驱动在 `QBUF` 之前不能再往该槽填新帧。如果慢消费者（磁盘写、JPEG 解码、GPU 推理、网络发送）直接握住 `MMAP` 指针不归还，4 个槽很快耗尽，驱动被迫丢帧（表现即 `w01_live_inline_stall_20s` 中的 `driver_seq_missing=124`）。  
   因此 W01 初版选择：**`DQBUF` → `memcpy` 到用户态固定容量 `BoundedFramePool`（8 槽，满则 `DropOldest`）→ 立刻 `QBUF`**。用一次可控的小内存拷贝换取驱动队列零饥饿（`w01_live_slow_consumer_20s` 中 `driver_seq_missing=0`）。
3. **W02 / W16 的零拷贝演进方向**：  
   - **W02**：用引用计数 / RAII 令牌封装 `MMAP` 归还，只有最后一个消费者释放令牌时才调用 `QBUF`；必须配“最大在途帧数上限”，防止慢消费者耗尽全部驱动缓冲。  
   - **W16**：进一步验证 `DMA-BUF`（`VIDIOC_EXPBUF`）导出/导入到 GPU 或编码器，真正消除 CPU `memcpy`。

## 4. 本机 DV20 时间戳语义实测（`v4l2_flags=0x12001`）

对 `0x12001` 按 Linux `videodev2.h` 拆位：
- `0x00001`：`V4L2_BUF_FLAG_MAPPED`（已 `mmap` 映射）
- `0x02000`：`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC`（`clock_id=monotonic`，与 `CLOCK_MONOTONIC` 同源，不受 NTP 校时跳变影响）
- `0x10000`：`V4L2_BUF_FLAG_TSTAMP_SRC_SOE`（`stamp_kind=driver_soe`，帧起始/Start-of-Exposure 标记）

**实测现象（见 `w01_smoke_20261226_151107/frames.csv`）**：
- `seq=0`：`dq_ns - driver_ns ≈ 271.5 ms`（启流首帧等待）
- `seq=1+`：`driver_ns[i]` 与 `dq_ns[i-1]` 仅差 `~0.1–0.2 ms`（`uvcvideo` 在上一帧收尾、下一帧首个 USB 包到达时打 `SOE` 戳），因此 `dq_ns[i] - driver_ns[i]` 主要代表**USB 传输 + 帧周期时间**，**不是**真实的传感器物理曝光起点，也不能据此声称硬件曝光同步。

## 5. 异步记账与已知坑点备忘

- **线程模型**：采集线程（`DQBUF`→校验→入池/直推→`QBUF`） ↔ 消费线程（`cv_.wait()` 阻塞等待，**不能**用 `wait_for` 超时即退线程！） ↔ `AsyncCsvWriter` 线程（65,536 槽定长环形缓冲，批量最多 1024 行写入，每 1 s `flush`）。
- **闭合不变量**：退出前必须满足 `consumed + queue_drop_oldest + shutdown_unconsumed == raw_dequeued` 且 `csv_rows_written == raw_dequeued` 且 `logger_dropped == 0`。
- **DV20 跨格式切换注意**：`ab_repro_640x480_30fps_auto` 观测到从 `1280x720` 切换到 `640x480` 后，`seq=0` 仍可能残留上一轮分辨率帧（`wrong_dim`），W02/W04 配对或采集热身应丢弃首帧或按格式校验隔离。
