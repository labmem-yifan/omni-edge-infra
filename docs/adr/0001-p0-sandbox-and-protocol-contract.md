# ADR-0001: P0 沙盒架构与单一契约代码生成

## 状态
Accepted (P0 Sandbox)

## 背景
1. 系统横跨 **M-core (C / Zephyr RTOS)** 与 **A-core (Python / C++ / ROS 2)**。人工分别维护双端二进制结构体极易出现字节序、对齐、字段长度错位。
2. 在无硬件、无独立开发板采购前，需要在本地实现“纯软件沙盒验证”与“Docker Linux (`vcan0` + `native_sim`) 全链路仿真”。

## 决策
1. **单一真理源契约 (`docs/contracts/protocol.json`)**：
   - 选用标准 JSON 描述 CAN-FD 帧（<= 64 字节）、枚举与位图，保证 `tools/gen_protocol.py` 在**零第三方依赖的纯 Python 3.12 标准库**下即可确定性生成 C 头文件 (`omni_proto.h`) 和 Python 编解码模块 (`proto.py`)。
   - 所有帧尾部强制携带 `CRC-16/CCITT-FALSE`，C 端在编译期通过 `_Static_assert` 校验帧长不超过 64 字节。
2. **M-core 事件解耦 (`Zephyr Zbus`)**：
   - 使用 Zephyr 原生 `Zbus` 将高频控制循环、CAN 总线收发、电源监控、扩展传感器与安全否决位图 (`Safety Veto`) 解耦，为后续接入 IMU、抗倾覆及机械手预留零耦合扩展口。
3. **双层沙盒执行模式**：
   - **Mode A (本地 Python 沙盒)**：通过内存队列模拟总线与 M-core 200ms 看门狗状态机，零依赖验证契约、RTT 统计及 Harness SLO 门禁。
   - **Mode B (Docker Linux 沙盒)**：通过 `vcan0` + Zephyr `native_sim` + ROS 2 Humble 容器运行真实跨进程 SocketCAN 通信。

## 后果
- 任何协议变更必须先改 `protocol.json` 并运行 `python tools/gen_protocol.py`，禁止手改生成文件。
- 所有性能调优实验均通过 `harness/bench_ipc.py` 输出标准化 JSON 报告。
