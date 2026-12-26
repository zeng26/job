# W02｜C++ RAII 缓冲区管理与引用计数归还说明

> 对应主计划第 3 节 W02（01-04 至 01-10）：用 RAII 封装 `fd`、映射与帧归还，明确只有最后一个消费者释放后才能重新 `QBUF`；正常退出、超时和异常退出均可重启，无重复归还。

## 关键文件
- [v4l2_buffer_manager.hpp](file:///e:/job/stereo_imu_perception/capture/include/v4l2_buffer_manager.hpp)（纯 C++11 头文件，无第三方依赖）
- [test_buffer_manager.cpp](file:///e:/job/stereo_imu_perception/capture/tests/test_buffer_manager.cpp)（基于 `IV4l2Ops` Fake 后端的确定性单测）

## 所有权设计
1. **`OwnedFd` / `MmapRegion`**：仅允许移动（禁拷贝），析构或移动赋值时自动释放，杜绝 double-close 与 double-munmap。
2. **`SharedPoolState` + `FrameLease`**：
   - `BufferManager` 与所有存活 `FrameLease` 共同持有 `std::shared_ptr<SharedPoolState>`。
   - `FrameLease` 支持拷贝/移动（引用计数）；`QBUF` 仅在**最后一个消费者释放/析构**时触发一次，`release()` 幂等。
   - 每个租约携带 `generation` 代次；`stop_streaming()` 递增代次，`close()` 清空槽位并置 `fd=-1`。即使旧租约跨重启或跨 `~BufferManager()` 存活，释放时也会被安全丢弃（计入 `stale_drop_count`），不会 UAF 或误入新流队列。
3. **`max_in_flight` 与越界保护**：
   - 达在途上限返回 `LeaseStatus::IN_FLIGHT_LIMIT`，避免慢消费者无声耗尽驱动缓冲。
   - 若驱动返回 `bytesused > mmap_length`，立即安全归还并返回 `BYTES_OVERFLOW`，不向消费者暴露越界指针。

## 验证边界
- **已验证**：Host GCC 11.4 CTest（Release + ASan/UBSan）确定性单测覆盖正常启停重启、多消费者引用计数、超时、异常栈展开重启、跨代/跨析构旧租约、在途上限与越界保护；ARMv7 Linaro GCC 4.9.4 `-std=c++11 -fsyntax-only` 兼容检查。
- **待验证**：尚未接入实机 `w01_capture.cpp` / DV20 多消费者压力跑测（按 W01 隔离原则，保持 `w01_capture.cpp` 不变，待 W03 双路采集时集成）。
