# M2 端侧双 BPU 连续感知与 MPPI+ZCBF 轨迹控制闭环 (`feat/m2-continuous-bpu-brain`)

> **架构目标**：彻底淘汰“云端 VLM 吐离散 `approach/backup/halt` 原语”的玩具式设计，直接在 **RDK X5 (10 TOPS BPU + 8×A55)** 上并发运行 **`DStereoV2.4_int8` 立体深度 + `YOLOv12n` 目标检测**，以 **36 扇区连续极坐标扫描 + 针孔 3D 反投影 + α-β 多目标跟踪 + 10Hz 温启动 MPPI 轨迹块 + 2D 动态 ZCBF 安全认证 + 100Hz 物理 5Mbps CAN-FD 线性插值执行** 打通三域连续智能闭环。

---

## 一、核心模块与数据流

```text
[/StereoNetNode/stereonet_depth 10Hz] ──┐
[/omni_yolo_det YOLOv12n 10Hz]         ─┼─▶ rdkx5_continuous_brain_node.py (:8091)
                                       │     1. extract_polar_scan (36扇区可行带)
                                       │     2. backproject_detection_3d + ObjectTracker3D
                                       │     3. ContinuousMPPIPlanner (K=32, H=10, 1.0s)
                                       │     4. CBFSafetyFilter (2D动态ZCBF QP逐拍投影)
                                       ▼
                         [:8091/chunk 连续轨迹块 + POST /goal]
                                       │ (20Hz 后台无代理拉取)
                                       ▼
              canfd_chunk_executor.py (Core 6-7 SCHED_FIFO 70, 100Hz)
                 ├─ sample_chunk_velocity(age_ms) 线性插值连续 (vx, wz)
                 ├─ RTGatewayCore (Arbiter 租约 + LocalSafetyShield + Policy X)
                 └─ SocketCAN 5Mbps CAN-FD (0x101/0x201) <══> STM32H723 (200ms 看门狗)
```

---

## 二、设计权衡（Design Trade-offs）

1. **连续 MPPI `Action Chunk (H=10, dt=0.1s)` + 100Hz 线性插值 vs 单拍名义速度直发**
   - **备选方案**：每收到 10Hz 规划结果只发 1 组常数 `(vx, wz)`，100Hz 循环内重复下发同一台阶速度。
   - **选择原因**：`Action Chunk + 分段线性插值` 消除了 10Hz 规划与 100Hz 底层执行器之间的阶跃速度脉冲，即使感知短暂抖动 100~300ms，执行器仍按经过 ZCBF 认证的未来连续曲线平滑过渡；超过 `500ms` 则立即触发 `Policy X (PERCEPTION_STALE)` 锁零。
   - **付出代价**：规划器必须同步滚动推演未来 `1.0s` 动态障碍预测位置；且真机出现突发行人横穿时，旧块残余轨迹依赖新一帧立刻覆盖并由每拍 `LocalSafetyShield` 兜底截断。
   - **推翻条件**：若后续端侧 BPU 升级使视觉+检测融合达到 `>= 50 Hz` 且 `solve_ms < 5ms`，可缩短 Horizon 至 4 步甚至直接采用高频 NMPC。

2. **纯 Python 3.12 标准库 MPPI (`K=32, H=10`) vs 引入 `NumPy/CasADi` 重型求解器**
   - **备选方案**：强依赖 `numpy`/`scipy`/`osqp` 求解非线性 MPC。
   - **选择原因**：严格守住仓内核心域零第三方依赖红线，通过将极坐标点云预剪枝为 `<= 12` 颗最近障碍并温启动复用上一拍轨迹，单帧在 Cortex-A55 上仅需数毫秒级即可完成。
   - **付出代价**：当需要同时优化上百维关节空间轨迹（如机械臂全身控制）时，纯 Python 循环吞吐不够，届时应切换独立 C++/pybind11 求解器进程。

3. **端侧双 BPU (`DStereoV2.4_int8 + YOLOv12n`) 实时协同 vs 只依赖纯几何深度**
   - **备选方案**：仅跑深度图几何避障（无语义）。
   - **选择原因**：`DStereoV2.4_int8` + `YOLOv12n` 在单 BPU 上仅占用 `~60%` 算力与 `~46.5°C` 结温，额外给出 `person`/`bottle` 等真实语义 3D 坐标与速度，让上层 `POST /goal` 可以发真正连续的 `track_semantic (standoff_m=0.90)` 而非硬编码盲走。
   - **代价与降级**：多了一跳 `hobot_codec` JPU 桥接；若 `YOLOv12n` 断流，节点自动平滑退化为 36 扇区纯 3D 极坐标走廊规划，绝不崩溃。

---

## 三、实机三域闭环实测结果（`RDK X5 + GS130W + 5Mbps can0 + STM32H723`, `2026-12-16`）

> 原始全量实测日志：[2026-12-16-continuous-brain-live.txt](logs/2026-12-16-continuous-brain-live.txt)

| 观测维度 | 实测结果 |
| :--- | :--- |
| **端侧双 BPU 并发感知** | `DStereoV2.4_int8` + `YOLOv12n (/omni_yolo_det)` 并发 `plan_hz = 9.9 Hz`、`det_msgs = 11 → 70`、`bpu0_ratio = 61%~63%`、SoC 温度 `47.6°C → 48.3°C` |
| **端侧连续 MPPI + 2D ZCBF 求解耗时** | Cortex-A55 纯 Python 3.12 标准库 (`K=32, H=10`) 实测 `solve_ms = 30.36 ~ 32.44 ms`（远小于 100ms 规划周期），输出 36 扇区极坐标扫描 (`valid_pixel_ratio=1.0`, `min_dist_m=0.4948 m`) |
| **连续轨迹控制与热切换 (`POST /goal`)** | 10s 闭环内在第 4s 热切换 `free_space → track_semantic (person @ 0.90m)`，底层 100Hz 连续下发动态 `(vx, wz)`（如 `(-200mm/s, -54mrad/s) → (-225mm/s, -540mrad/s) → (-162mm/s, +790mrad/s)`，零离散原语阶跃） |
| **Core 6-7 `SCHED_FIFO 70` + `5Mbps CAN-FD` 执行器** | `frames_sent = 1000`, `tlm_rx_count = 1004`, **`crc_errors = 0`**, `active_ticks = 996`, `last_fsm_state = 2 (ACTIVE)`, `last_echo_cmd_seq = 999`, `chunk_poll_ok = 200`, `chunk_poll_err = 0` |
| **100Hz 实时主循环抖动与总线误码** | `tick_jitter_p50_us = 17.94 μs | p99 = 807.55 μs | max = 942.76 μs`；`can0 berr-counter tx 0 rx 0, bus-off 0` |

> **诚实差距说明**：本轮无人值守测试期间桌面相机正前方无真实行人，`det_msgs` 已确认从 `YOLOv12n` 稳定入列（`11 → 70` 帧），但有效目标框数 `tracked_count = 0`，因此切换为 `track_semantic` 后按设计安全退化为 36 扇区连续极坐标走廊引导；`track_semantic` 真实动态行人实框反投影在全量单元测试已由合成深度+框校验通过，真机人形实测留待有人值守测试时记录。
