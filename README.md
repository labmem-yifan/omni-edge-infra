# `omni-edge-infra`

面向端-边异构具身机器人的轻量实时软件底座。核心想法是通过统一跨核契约与在线自探索，让同一套“大脑”能够即插即用地驱动不同物理形态的身体；当前首版物理载体是一条肌腱驱动的柔体触手。

## 项目目标

- **三层解耦架构**
  - **System 0（实时安全域）**：`STM32H723 + Zephyr RTOS`，负责硬实时执行、200ms 看门狗与安全否决，新身体通过极薄的 `body_adapter` 接口接入。
  - **System 1（感知与控制域）**：`RDK X5 + Linux`，独立 C++20 实时网关配合视觉、触觉与在线动力学辨识，提供低抖动闭环与故障隔离。
  - **System 2（任务编排域）**：高层任务规划、执行前动力学预检与黑匣子取证自恢复。
- **减少人工标定**：尽量不依赖手工测量和写死参数，依靠动作-视觉相关性发现与在线辨识，让系统自主理解自身形态与物理边界。
- **以真机实测为准**：优先验证真实总线、传感器与故障边界，不堆砌纯软演示。

## 当前完成状况

### 已在真机跑通

- `RDK X5` 上的 Linux 实时调度隔离（`cpuset` + `SCHED_FIFO` + `mlockall`）与三容器 `cgroup` OOM 硬隔离。
- `RDK X5 ↔ STM32H723` 物理 `1M/5Mbps CAN-FD` 通信、200ms 看门狗安全接管与触发式防断电黑匣子（独立于实时网关落盘）。
- 双目深度（`DStereo`）与目标检测（`YOLOv12n`）双 BPU 并发运行，以及 C++20 实时网关的满载延迟验证。

### 软件已就绪，待物理样机合装实测

- 基于单一契约 [protocol.json](docs/contracts/protocol.json) 四端生成的 `v0.2.0` 通用跨核协议（C11 / Python / C++20 / DBC），支持 16 自由度扩展与版本握手。
- 柔体触手三层软件栈已完成并通过本地仿真与边界单元测试：
  - `ST3215` 舵机与 `BMI160` IMU 的 M 核适配及单轴标定工具；
  - `SEN0705` 触觉皮肤驱动、无标记视觉身体发现、防滑缠绕抓取与 `Recursive Koopman-MPC` 在线控制；
  - 面向触手形态的 System 2 任务编排器，内置执行前预检拦截与错误熔断。
- 触手 3D 打印件、舵机、触觉皮肤与传感器物料均已备齐/在途。

### 下一步

1. 完成触手样机机械组装与单轴上电标定。
2. 烧录 `v0.2.0` 固件，实机探测并打通触觉皮肤通信。
3. 联调“视觉 + 触觉 + IMU + 舵机”四模态闭环与故障注入自恢复。

## 硬件平台

- **主控与计算**：`D-Robotics RDK X5 (8GB)`、`STM32H723`（`NUCLEO-H723ZG`）
- **感知与执行**：`GS130W` 双目相机、`DFRobot SEN0705` 触觉皮肤（4×8）、`BMI160` 6 轴 IMU、3× `ST3215` 总线舵机（`12V 30kg·cm`）与 TPU 95A 柔体触手结构

## 文档导航

- [三域整体架构](docs/architecture.md)
- [通用受肉规范](docs/rfc-002-incarnation.md)
- [柔体触手受肉与在线控制设计](docs/rfc-003-agentic-continuum-tentacle.md)
- [触手首版 BOM 与接线说明](docs/hardware/tentacle-v1-bom-and-wiring.md)
- [RDK X5 全栈并发实测记录](docs/profiling/case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md)

## 本地校验

```bash
python -B tools/check_all.py
```
