# `omni-edge-infra` 当前模块实现文档索引（P0 基线）

本目录用于逐模块拆解当前仓库中**已经写下并可运行的代码与配置**，方便你在不啃源码细节的前提下，快速看懂每个文件夹里有什么、代码怎么串联、用到了哪些嵌入式/Linux 机制，以及哪些能力**当前已实现**、哪些留待**后续阶段（P1–P5）**补齐。

> **如何用这组文档练架构直觉？** 每份模块文档都专门配有 **“设计权衡（Design Trade-offs）”** 章节，完整记录“当时还有哪些备选方案、为什么选当前写法、付出了什么代价、以后什么条件下要推翻重选”。建议按下方推荐顺序，结合 Trade-offs 一起读。

---

## 一、P0 模块联动全景图

```text
  [docs/contracts/protocol.json]  <--- 唯一真理源协议契约 (CAN-FD 帧/枚举/位图)
                 │
                 ▼ 运行 python tools/gen_protocol.py
      ┌──────────┴──────────┐
      ▼                     ▼
[firmware-zephyr/]    [edge-ros2/omni_gateway/]
  include/omni_proto.h      proto.py (编解码 dataclasses + CRC16)
  src/main.c (M核固件)       ▲          ▲
  prj.conf / overlay        │          │ 导入复用
      │                     │          │
      │ Mode B: vcan0       │          ├── [harness/bench_ipc.py]
      │ (Docker 容器联调)    │          │    ├── Mode A: MockMCoreSimulator (纯Python闭环)
      └────────► [docker/] ◄┘          │    └── Mode B: SocketCanTransport (AF_CAN vcan0)
                                       │
                                       └── [tests/test_p0_sandbox.py]
                                            └── 4 项零依赖单元测试 (校验契约/CRC/SLO)
```

---

## 二、模块现状总表

| 模块 / 目录 | 角色定位 | 当前 P0 完成度 | 详细文档 |
| :--- | :--- | :--- | :--- |
| `docs/contracts/` + `tools/` | 单一真理源协议契约与 C/Python 双端代码生成器 | **已完备**：5 帧 CAN-FD 契约 + 零依赖生成器 | [protocol-and-codegen.md](./protocol-and-codegen.md) |
| `firmware-zephyr/` | Domain A（M-core）Zephyr RTOS 安全控制固件 | **真机已点亮（M1.2 第 1 拍）**：`NUCLEO-H723ZG` 100Hz/FDCAN1/LED 已在真板跑通，待物理联调 `can0` 与 `MCUboot` | [firmware-zephyr.md](./firmware-zephyr.md) · [zephyr-bringup-sop.md](./zephyr-bringup-sop.md) |
| `edge-ros2/` | Domain B（A-core）边缘网关与协议编解码包 | **核心神经中枢已落地**：`proto.py` + `ServiceRegistry` + `MotionArbiter` + `LocalSafetyShield` + `RTGatewayCore` | [edge-ros2.md](./edge-ros2.md) · [rt-gateway-core.md](./rt-gateway-core.md) |
| `harness/` | AI-Native 压测与白盒调参门禁 | **白盒升级完成**：`bench_ipc.py` + `glassbox_harness.py`（白名单旋钮、灵敏度反证、自动回滚） | [harness.md](./harness.md) · [glassbox-harness.md](./glassbox-harness.md) |
| `ops-agent/` | Container 3 黑匣子与运维代理 | **核心引擎已落地**：`TriggeredBlackboxRecorder`（64MB 环缓冲 + 前30s/后10s 原子落盘） | [ops-blackbox.md](./ops-blackbox.md) |
| `docker/` | Mode B 仿真与 RDK X5 生产容器编排 | **双配置就绪**：`docker-compose.sandbox.yml` + `docker-compose.rdkx5.yml` | [docker-sandbox.md](./docker-sandbox.md) · [rdkx5-gs130w-stereonet-bringup-sop.md](./rdkx5-gs130w-stereonet-bringup-sop.md) |
| `tests/` | 零依赖本地单元测试与负面边界守卫 | **全量扩展**：覆盖契约、门禁、Gateway 并发、黑匣子、白盒 Harness、解码器与控制面 | [tests.md](./tests.md) |
| `infra-platform/` | Domain C Web 实时运维控制台骨架 | **可离线体验**：`ControlPlaneService` + 薄 FastAPI/WS + 单页暗黑前端 | [control_service.py](../../infra-platform/backend/control_service.py) |

---

## 三、推荐阅读顺序（按你的车载 MCU + 全栈背景定制）

1. **先看契约与生成机制**：[protocol-and-codegen.md](./protocol-and-codegen.md) —— 理解我们如何替代车企手写 DBC/ARXML 信号表，用一份 JSON 锁死跨核二进制格式。
2. **再看 M 核实时固件**：[firmware-zephyr.md](./firmware-zephyr.md) —— 对照你熟悉的车企 MCU（MCAL / BSW / Task），理解 Zephyr 的 `.overlay`、`Kconfig`、`Zbus` 和 100Hz 看门狗是怎么写出来的。
3. **接着看 A 核 Python 网关包**：[edge-ros2.md](./edge-ros2.md) —— 看懂生成后的 Python 帧类长什么样，以及后续 P2/P3 会如何往上挂 ROS 2 节点和 SOA 服务。
4. **看懂压测与判定逻辑**：[harness.md](./harness.md) —— 理解为什么不用硬件就能在本地跑出 `rtt_p99_ms` 和 `200ms` 看门狗触发报告，以及它和真 Linux `SocketCAN` 是怎么共用同一套测试逻辑的。
5. **看测试防线**：[tests.md](./tests.md) —— 了解 4 个单元测试分别守住哪几条工程铁律。
6. **最后看容器仿真**：[docker-sandbox.md](./docker-sandbox.md) —— 准备启用 WSL2 + Docker 时对照操作与排查。
