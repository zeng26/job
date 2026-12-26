# W16｜内存路径审计（所有者、复制次数、同步点、释放条件与 DMA-BUF 核查）

> 对应主计划第 3 节 W16（04-12 至 04-18）：标出每个缓冲区的所有者、复制、同步点和释放条件，再试 DMA-BUF 导入。验收：一张内存流向图，实测复制次数和 CPU 占用，注明不支持的环节。  
> 日期：2026-12-26 ｜ 平台：RTX 5060 Laptop GPU（WSL2 DXG, CUDA `12.8`, TRT `10.14.1`）+ i.MX6ULL `4.1.15-g3` 源码核查

## 1. 全链路内存流向图（所有者 / 复制 / 同步点 / 释放条件）

```mermaid
flowchart LR
    subgraph CAP["采集层 (Linux Kernel / V4L2)"]
        A["V4L2 MMAP 缓冲 x4\n所有者: uvcvideo (vmalloc)\n或 mx6s_capture (dma_contig)"]
    end

    subgraph USER["用户态池 (W02 BufferManager / 解码)"]
        B["FrameLease (引用计数)\n所有者: BufferManager\n释放: 末次 release() -> QBUF"]
        C["有界推理队列 (BGR uint8)\n0.88 MiB @ 640x480\n所有者: InferPipeline"]
        D["锁页暂存/预注册池 (Pinned)\n0.88 MiB uint8 BGR\n所有者: Host CUDA Pool"]
    end

    subgraph GPU["RTX 5060 显存 (VRAM, 离散GPU)"]
        E["d_bgr (uint8 BGR)\n0.88 MiB\n所有者: CUDA Runtime"]
        F["d_in (float32 NCHW)\n4.69 MiB (640x640)\n所有者: TRT Input Binding"]
        G["d_out (float32)\n2.69 MiB (1x84x8400)\n所有者: TRT Output Binding"]
    end

    subgraph POST["后处理与发布"]
        H["h_out_pin (Pinned)\n2.69 MiB\n所有者: Host CUDA Pool"]
        I["NMS 检测框 + FrameIdMeta\n所有者: Downstream"]
    end

    A -->|"DQBUF 零拷贝 mmap 视图\n同步: poll/DQBUF 完成"| B
    B -->|"1) JPEG 解码 (imdecode)\nCPU 写 0.88 MiB"| C
    C -->|"W15: 2) np.copyto 0.88 MiB\nW16 prereg: 0 拷贝直接入池\n[DMA-BUF 在 WSL2/mx6s 不支持]"| D
    D -->|"3) PCIe H2D DMA (0.88 MiB)\n同步: custom cudaStream"| E
    E -->|"融合 CUDA 核 (0 额外全局读写)\n写入 4.69 MiB VRAM"| F
    F -->|"TRT execute_async_v3\n同步: 同流顺序执行"| G
    G -->|"4) PCIe D2H DMA (2.69 MiB)\n同步: stream.synchronize()"| H
    H -->|"CPU NMS + 框坐标还原\n释放: 槽位回收到池"| I
```

| 缓冲区 | 所有者 | 生命周期与释放条件 | 同步点 | 本机 DMA-BUF 状态 |
|---|---|---|---|---|
| V4L2 MMAP 槽位 | 内核 `vb2_queue` | `REQBUFS` 分配；`FrameLease` 末次引用释放触发 `VIDIOC_QBUF` 归还驱动；`STREAMOFF` + `munmap` 销毁 | `poll()` + `VIDIOC_DQBUF` / `QBUF` | `uvcvideo`: 有 `VB2_DMABUF`（但为 `vmalloc` 非连续）；`mx6s_capture`: **无 `VB2_DMABUF`** |
| `d_bgr` / `d_in` / `d_out` | 推理线程 CUDA 上下文 | 启动时一次性预分配并复用，进程退出释放 | 同一非默认 `cudaStream` 顺序依赖 + 帧末 `stream.synchronize()` | WSL2 CUDA **`DMA_BUF_SUPPORTED=0`**，无法直接导入 V4L2 fd |
| `h_bgr_pin` / `h_out_pin` | 主机锁页缓冲池 | 启动时 `pin_memory()` 一次性锁定，避免逐帧 `cudaHostRegister` 系统调用 | H2D 完成前禁止覆写 `h_bgr_pin`；`stream.synchronize()` 后才读 `h_out_pin` | 可用 `HOST_REGISTER_SUPPORTED=1` 锁定用户态页 |

## 2. DMA-BUF 支持实机核查（逐项实测，非推测）

| 检查项 | 来源 / 实测值 | 结论 |
|---|---|---|
| WSL2 `/dev/dri` | `MISSING` | ❌ 无 Linux DRM/GEM render node |
| WSL2 `/dev/dma_heap` | `MISSING` | ❌ 无 dma-heap 分配器 |
| WSL2 `/dev/dxg` | `EXISTS` | ℹ️ WSL2 GPU 经 Hyper-V DXG 半虚拟化暴露 |
| WSL2 `/dev/video0` | `MISSING`（当前未挂载 `6-2` DV20） | ℹ️ 本轮未对活体设备发 `VIDIOC_EXPBUF` |
| `CU_DEVICE_ATTRIBUTE_INTEGRATED` (`18`) | `0` | ℹ️ 离散 GPU（非 SoC 统一内存） |
| **`CU_DEVICE_ATTRIBUTE_DMA_BUF_SUPPORTED` (`124`)** | **`0`**（ID 取自 `/usr/local/cuda-12.8/include/cuda.h`） | **❌ WSL2 RTX 5060 不支持 CUDA `dma-buf` 导入** |
| `CU_DEVICE_ATTRIBUTE_MEMPOOL_SUPPORTED_HANDLE_TYPES` (`119`) | `0` | ❌ 不支持 mempool 外部句柄导出 |
| `CU_DEVICE_ATTRIBUTE_HOST_REGISTER_SUPPORTED` (`99`) | **`1`**（`cudaHostRegister/Unregister` 实测 `rc=0`） | **✅ 支持锁页注册直连 DMA** |
| `CU_DEVICE_ATTRIBUTE_READ_ONLY_HOST_REGISTER_SUPPORTED` (`113`) | `1` | ✅ 支持只读注册 |
| `CU_DEVICE_ATTRIBUTE_ASYNC_ENGINE_COUNT` (`40`) | `5` | ✅ 支持多异步 DMA 引擎 |
| `uvc_queue.c:196`（Linux `4.1.15-imx`） | `VB2_MMAP \| VB2_USERPTR \| VB2_DMABUF` | ⚠️ 含标志位，但后端是 `vb2_vmalloc_memops` |
| **`mx6s_capture.c:1178`（Linux `4.1.15-imx`）** | **`VB2_MMAP \| VB2_USERPTR`** | **❌ i.MX6ULL CSI 不支持 `VB2_DMABUF`** |

> 关键核实记录：最初盲猜 `attr=123` 返回 `1`，对照 `cuda.h` 后修正为真正的 `CU_DEVICE_ATTRIBUTE_DMA_BUF_SUPPORTED = 124`，实测返回 **`0`**——避免了一次错误结论。

## 3. 五路内存路径实测（复制次数、字节数、CPU 占用、延迟与吞吐）

测试脚本：[w16_mem_path_bench.py](file:///e:/job/stereo_imu_perception/perception/scripts/w16_mem_path_bench.py) ｜ 绘图脚本：[w16_plot.py](file:///e:/job/stereo_imu_perception/bench/w16_plot.py)  
条件：真实亮光 DV20 `640×480`（`135` 帧 × `6` 轮 = **`N=810` 次/路**，`warmup=20`，单位统一为 `MiB`：`u8 BGR=0.88 MiB`，`pad=1.17 MiB`，`f32 NCHW=4.69 MiB`，`out=2.69 MiB`；均在 JPEG 解码后计时；进程 CPU% 按 `resource.getrusage(RUSAGE_SELF)` 的 `(Δutime+Δstime)/Δwall × 100%` 统计，`100%` = 1 核满载）。

| 内存路径 | 显式 CPU 拷贝（次数 / `MiB`） | PCIe H2D+D2H（次数 / `MiB`） | 驱动隐式 bounce（估算 `MiB`） | 进程 CPU% | 总耗时 P50 / P99 / Max (ms) | 单线程持续 FPS |
|---|---:|---:|---:|---:|---|---:|
| `cpu_pageable`（W14 基线） | 2 / `5.86` | 2 / `7.38` | `7.38` | **`223.0%`** | `2.99 / 4.30 / 4.82` | `313.2` |
| `cpu_pinned_stage` | 3 / `10.55` | 2 / `7.38` | `0.00` | `230.7%` | `2.97 / 4.01 / 4.67` | `326.5` |
| `gpu_u8_pinned_stage`（W15） | 1 / `0.88` | **2 / `3.57`** | `0.00` | **`109.2%`** | `1.68 /` **`2.49`** `/ 3.05` | `552.6` (`1.76×`) |
| `gpu_u8_host_reg`（逐帧 register） | **0 / `0.00`** | **2 / `3.57`** | `0.00` | **`84.8%`** | `2.47 / 3.37 / 3.65` | `392.7` (`1.25×`) |
| **`gpu_u8_prereg_ring`**（预注册池） | **0 / `0.00`** | **2 / `3.57`** | `0.00` | **`109.1%`** | **`1.63`** `/ 2.62 /` **`2.79`** | **`580.7` (`1.85×`)** |

四联对比图已生成并目检无遮挡：[w16_memory_path_audit.png](file:///e:/job/stereo_imu_perception/data/runs/w16_mem_path/w16_memory_path_audit.png)（本地 `.gitignore`）。

## 4. 关键结论与诚实边界

1. **搬上 GPU + 缩减 H2D 体积把 CPU 占用直接砍半**：`cpu_pageable`（OpenCV 多线程预处理）占用 `223.0%`（2.2 核）；切到 `gpu_u8_pinned_stage` / `gpu_u8_prereg_ring` 后降至 **`109.1%`**（**↓51.1%**），PCIe 传输从 `7.38` 降至 **`3.57 MiB`/帧（↓51.6%）**，单线程持续吞吐提升至 **`580.7 FPS`（`1.85×`）**。
2. **逐帧 `cudaHostRegister` 的系统调用陷阱**：虽把 CPU 暂存拷贝归零、CPU% 压至 `84.8%`，但每帧锁页/解锁页引入约 **`0.79 ms`** 固定开销（`1.68 → 2.47 ms`，FPS 从 `553` 掉至 `393`），反而不如 `0.88 MiB` `memcpy` 到常驻锁页缓冲——这直接证明工程中必须采用**启动期一次性预注册环形池**。
3. **不支持环节与诚实边界**：
   - 本机 WSL2 RTX 5060（`DMA_BUF_SUPPORTED=0`、无 `/dev/dri`）与 i.MX6ULL CSI（`mx6s_capture.c` 无 `VB2_DMABUF`）**均不支持真正的 V4L2 `DMA-BUF` → GPU 零拷贝导入**；若需真正端到端 `0` 拷贝，需在原生 Linux/Jetson 等具备 DRM/NVMM/CUDA `dmabuf` 的平台上复用相同架构验证。
   - `gpu_u8_prereg_ring` 使用预填充锁页槽位隔离传输/计算/后处理开销；接活体 MJPEG 摄像头时仍需 JPEG 解码（实测 `~0.9–1.3 ms`，W14）——要彻底省去 CPU 解码需上 `nvJPEG`/硬解或直接输出未压缩帧。
   - `driver pageable bounce` 为 CUDA 驱动内部处理可分页内存的理论估算值，非 Nsight 硬件计数器实测。
