# W05｜Camera 驱动源码走读（`uvcvideo` vs `ov5640_mipi` + `mx6s_capture`）

> 对应主计划第 3 节 W05（01-25 至 01-31）：读 `uvcvideo` 与一个 MIPI Sensor 驱动，沿 `probe`、供电、模式表、启流追踪到 `VB2`；产出两张调用图，解释 USB 与板载 CSI 的差异。  
> 日期：2026-12-26 ｜ 源码树：WSL `~/imx6ull/src/kernel/drivers/media/`（**Linux 4.1.15-imx**，含本机 `uvc_driver.c` 补丁）

> 说明：本篇为**源码走读与静态核验**（未在板端挂载 MIPI 相机实物，也未在本次重编内核模块）。

## 1. 调用图 A：USB UVC（`drivers/media/usb/uvc/`）

```mermaid
flowchart TD
    A["USB 枚举匹配\nuvc_probe() (uvc_driver.c:1859)"] --> B["uvc_parse_control() (L1219)\n解析 VC 描述符与终端拓扑"]
    B --> QK["本机补丁 (uvc_driver.c:1101-1110)\nJieLi DV20 (4c4a:4a55) OT 5\nbaSourceID: 4 -> 3"]
    QK --> C["uvc_scan_device() (L1593)\n构建 IT->PU->XU->OT 实体链"]
    C --> D["uvc_register_chains() (L1833)\n-> uvc_register_video() (L1742)"]
    D --> E["uvc_queue_init() (uvc_queue.c:190)\nVB2_MMAP|USERPTR|DMABUF\nvb2_vmalloc_memops\nTIMESTAMP_MONOTONIC | TSTAMP_SRC_SOE"]
    E --> F["uvc_video_init() (uvc_video.c:1761)\n+ video_register_device(VFL_TYPE_GRABBER)"]

    U1["用户态 VIDIOC_S_FMT"] --> P1["uvc_probe_video() (uvc_video.c:292)\nVS_PROBE_CONTROL / VS_COMMIT_CONTROL"]
    U2["用户态 VIDIOC_STREAMON"] --> S1["uvc_ioctl_streamon() (uvc_v4l2.c:752)\n-> uvc_queue_streamon() -> vb2_streamon()"]
    S1 --> S2["uvc_start_streaming() (uvc_queue.c:146)\n-> uvc_video_enable(1) (uvc_video.c:1857)"]
    S2 --> S3["uvc_init_video() (L1591)\n选择 isoc/bulk 并提交 URB\nstream->decode = isoc/bulk"]
    S3 --> I1["URB 完成回调 uvc_video_complete()\n(uvc_video.c:1312)\n(-ENOENT/-ECONNRESET=-104 -> cancel)"]
    I1 --> I2["uvc_video_decode_start() (L958)\n检查 UVC_STREAM_FID 翻转 / UVC_STREAM_ERR\n递增 stream->sequence"]
    I2 --> I3["uvc_video_decode_data() (L1061)\nCPU 拷贝负载至 VB2 vmalloc 缓冲"]
    I3 --> I4["uvc_queue_next_buffer() (uvc_queue.c:379)\n-> vb2_buffer_done(VB2_BUF_STATE_DONE)"]
    I4 --> I1
```

### 源码与 W01 实测现象的直接对应
1. **本机 `uvc_driver.c` 补丁（`diff -u uvc_driver.c.orig uvc_driver.c`）**：杰理 DV20（`4c4a:4a55`）的输出终端 OT 5 错误上报了不存在的 `source ID 4`（真实链为 `IT 1 -> PU 2 -> XU 3 -> OT 5`），补丁在 `uvc_driver.c:1101-1110` 强制改写为 `3`，避免扫描拓扑失败。
2. **时间戳标志 `0x12001`**：来自 `uvc_queue.c:202-203` 设置的 `V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE`（`0x2000 | 0x10000`），加上 `V4L2_BUF_FLAG_MAPPED`（`0x1`）。
3. **多帧拼接（`FF D9 FF D8`）的内核机理**：`uvc_video_decode_start()`（`uvc_video.c:973-1010`）依赖载荷头 `data[1] & UVC_STREAM_FID` 在相邻帧之间翻转来推进 `stream->sequence` 并触发上一帧完成；若相机固件/USB 链路未正确翻转 `FID` 或漏掉包界，内核会把两帧拼进同一个 VB2 缓冲，用户态看到的 `driver_seq_missing` 与 `v4l2_error_flags` 仍为 `0`（与 W01 `640x480@30` 亮帧实测现象一致）。
4. **`STREAMOFF` 后的 `urb->status -104`**：对应 `uvc_video_complete()` 中 `-ECONNRESET`（`usb_unlink_urb()` 主动取消在途 URB），属正常停流路径。

## 2. 调用图 B：板载 MIPI CSI + OV5640（`drivers/media/platform/mxc/subdev/`）

```mermaid
flowchart TD
    subgraph DT["设备树描述（无总线自动枚举）"]
        N1["ov5640_mipi.c:1502 ov5640_probe()\npinctrl / pwn-gpios / rst-gpios\ndevm_clk_get(csi_mclk)"]
        N2["mxc_mipi_csi.c:1037 mipi_csis_probe()\nCSI-2 D-PHY 接收器\nv4l2_async_register_subdev (L1030)"]
        N3["mx6s_capture.c:1804 mx6s_csi_probe()\ndevm_request_irq(mx6s_csi_irq_handler)\nvideo_register_device(VFL_TYPE_GRABBER)\nv4l2_async_notifier_register (L1795)"]
    end

    N1 --> P1["ov5640_regulator_enable() (L460)\n-> ov5640_reset() (L436)\n-> ov5640_power_down(0) (L423)"]
    P1 --> P2["I2C 读取芯片 ID 0x56 / 0x40 (L1591-1603)\n-> init_device()\n-> v4l2_i2c_subdev_init()\n-> v4l2_async_register_subdev() (L1616)"]
    P2 -.异步绑定.-> N3
    N2 -.异步绑定.-> N3

    O1["用户态 open() -> mx6s_csi_open() (L1161)"] --> O2["vb2_dma_contig_init_ctx()\nVB2_MMAP | VB2_USERPTR (无 VB2_DMABUF!)\nvb2_dma_contig_memops\nTIMESTAMP_MONOTONIC"]
    O2 --> O3["v4l2_subdev_call(sd, core, s_power, 1)\nov5640_s_power() (L1127) 开四路 regulator\n+ mx6s_csi_init() (L711)"]

    F1["用户态 VIDIOC_S_FMT"] --> F2["v4l2_subdev_call(sd, video, s_mbus_fmt)\n-> ov5640_s_fmt() (L1307)\n-> ov5640_init_mode() (L1055)\n查表 ov5640_mode_info_data[fps][mode] 写 I2C 寄存器"]

    S1["用户态 VIDIOC_STREAMON\nmx6s_vidioc_streamon() (L1517)"] --> S2["vb2_streamon() -> mx6s_start_streaming() (L871)\ncount >= 2; dma_alloc_coherent(discard_buffer)\n取物理地址 vb2_dma_contig_plane_dma_addr() 填入双缓冲槽\n-> mx6s_csi_enable() (L727)"]
    S2 --> S3["v4l2_subdev_call(sd, video, s_stream, 1)\n-> OV5640_stream_on() (L567)\nI2C 写 0x4202 = 0x00"]
    S3 --> IRQ["硬件帧完成中断 mx6s_csi_irq_handler() (L1066)\n-> mx6s_csi_frame_done() (L984)\n-> vb2_buffer_done(VB2_BUF_STATE_DONE) (L1027)"]
    IRQ --> S3
```

停流逆序（`mx6s_vidioc_streamoff()`, `L1525-1544`）：`vb2_streamoff()`（回调 `mx6s_stop_streaming()`）→ `v4l2_subdev_call(sd, video, s_stream, 0)` → `OV5640_stream_off()`（写 `0x4202 = 0x0f` 与 `0x3008 = 0x42`）。

## 3. USB UVC 与板载 MIPI CSI 关键差异对比

| 维度 | USB UVC（`uvcvideo`） | 板载 MIPI CSI（`ov5640_mipi` + `mx6s_capture`） |
|---|---|---|
| **设备发现与拓扑** | USB 总线热插拔自动枚举，解析描述符（`uvc_parse_control`）；无需 DTS | 依赖设备树 `pinctrl`/GPIO/时钟/endpoint；Host 与 Sensor/CSI 通过 `v4l2_async_notifier` 异步绑定 |
| **供电与复位** | USB VBUS 总线供电，主机不控 Sensor 内部电源域 | 显式控制四路 regulator（`io`/`core`/`gpo`/`analog`）、`pwn-gpios`、`rst-gpios` 与 `csi_mclk` |
| **控制与模式表** | 标准化 UVC 请求（`VS_PROBE_CONTROL`/`VS_COMMIT_CONTROL`），驱动通用 | 私有 I2C 寄存器大表 `ov5640_mode_info_data[fps][mode]`，每颗 Sensor 需单独适配 |
| **数据传输路径** | USB 协议栈 → `urb` → `uvc_video_complete()` → **CPU 拷贝进 VB2 缓冲** | CSI D-PHY → CSI 接收器 → **DMA 直写连续物理内存**（帧完成中断 `mx6s_csi_irq_handler`） |
| **VB2 `mem_ops`** | `vb2_vmalloc_memops`（虚拟连续即可） | `vb2_dma_contig_memops`（物理连续 DMA） |
| **VB2 `io_modes`** | `VB2_MMAP \| VB2_USERPTR \| VB2_DMABUF` | **`VB2_MMAP \| VB2_USERPTR`（本版 Linux 4.1.15 驱动无 `VB2_DMABUF`！）** |
| **时间戳标志** | `TIMESTAMP_MONOTONIC \| TSTAMP_SRC_SOE`（`0x12001`） | 仅 `TIMESTAMP_MONOTONIC`（无 `SOE` 源标志） |
| **缓冲欠载行为** | 帧包被丢弃，`uvc_queue_next_buffer` 仅对就绪槽回调 | `mx6s_start_streaming` 预分配 `discard_buffer`，无用户缓冲时 DMA 写入丢弃槽防总线挂死 |
| **典型故障排查点** | 描述符拓扑异常（如 DV20 OT5 补丁）、`FID` 未翻转粘连、USB 带宽/供电 | I2C 读不到 ID（供电/MCLK/复位/引脚复用）、模式表 lane/时钟不匹配、DMA 连续内存不足 |

## 4. 对后续周次的直接影响
- **W16（DMA-BUF 零拷贝）**：本树 `mx6s_capture.c:1177` 仅声明 `VB2_MMAP | VB2_USERPTR`，**不支持 `VB2_DMABUF`**，届时在 i.MX6ULL 侧必须如实注明，不能假设可直接 `VIDIOC_EXPBUF`。
- **W19/W20（MIPI/GMSL2 专题）**：可直接使用本篇 `v4l2_async_notifier` + `ov5640_mipi` + `mxc_mipi_csi` 作为骨架，向上扩展 SerDes、VC 与 I2C 地址别名。
