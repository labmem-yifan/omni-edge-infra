# A-core 边缘网关与编解码模块（`edge-ros2/`）

> **对应文件**：
> - Python 包入口：[__init__.py](file:///D:/Projects/omni-edge-infra/edge-ros2/omni_gateway/__init__.py)（1 行）
> - 自动生成编解码器：[proto.py](file:///D:/Projects/omni-edge-infra/edge-ros2/omni_gateway/proto.py)（307 行，**严禁手改**）

---

## 一、模块定位与当前实现现状

按 RFC-001 架构，`edge-ros2/` 未来将承载 RDK X5（Domain B）上的 ROS 2 节点，包括 `can_gateway_node`、SOA `Service Registry`、Lifecycle 编排器、`motion_arbiter` 与 `local_safety_shield`。

在**当前 P0 阶段**，为了保证在没有安装 ROS 2 的 Windows 电脑上也能零依赖跑通协议测试和压测，本模块仅落地了**纯 Python 标准库编写的 `omni_gateway.proto` 协议编解码子包**（由 [gen_protocol.py](file:///D:/Projects/omni-edge-infra/tools/gen_protocol.py) 自动生成）。

---

## 二、`omni_gateway/proto.py` 暴露的核心 API

任何 A 核脚本只要把 `edge-ros2/` 加入 `PYTHONPATH`（或 `sys.path`），即可直接导入使用：

### 1. 常量与 CRC 工具
- `CAN_MTU_BYTES = 64`
- `WATCHDOG_TIMEOUT_MS = 200`
- `crc16_ccitt(data: bytes) -> int`：与 C 端 `omni_crc16_ccitt()` 算法参数完全一致的 CRC-16/CCITT-FALSE 实现。

### 2. 枚举与位图（全部继承自 `IntEnum`）
- `FsmState`：`BOOT_PENDING(0)`、`IDLE_LOCKED(1)`、`ACTIVE(2)`、`DEGRADED_LOW_PWR(3)`、`SAFE_STOP(4)`、`SHUTDOWN_WAIT(5)`、`LOW_POWER_SLEEP(6)`
- `ExecMode`：`NONE(0)`、`MANUAL(1)`、`SCRIPT(2)`、`VLA(3)`
- `MgmtMsgType`：`CLEAR_FAULT(1)`、`PRE_SHUTDOWN(2)`、`SHUTDOWN_ACK(3)`、`TIME_SYNC(4)`、`CAPABILITY_QUERY(5)`、`CAPABILITY_REPORT(6)`、`OTA_BEGIN(16)`、`OTA_CHUNK(17)`、`OTA_COMMIT(18)`
- `SafetyVeto`：位掩码枚举（`1 << 0` 到 `1 << 5`）
- `Capability`：能力位掩码枚举（`1 << 0` 到 `1 << 3`）
- `CAN_IDS`：帧名到 CAN ID 的字典映射。

### 3. 5 个帧数据类（`@dataclass`）
- `CmdMotionHb`（`CAN_ID = 0x101`, `STRUCT_FMT = '<HIhhBBBBH'`, `FRAME_SIZE = 16`）
- `TlmChassisFast`（`CAN_ID = 0x201`, `STRUCT_FMT = '<HIHhhiiBBHH'`, `FRAME_SIZE = 26`）
- `TlmPowerHealth`（`CAN_ID = 0x202`, `STRUCT_FMT = '<HhIhHBBH'`, `FRAME_SIZE = 16`）
- `SysMgmtReq`（`CAN_ID = 0x301`, `STRUCT_FMT = '<BBHI48sH'`, `FRAME_SIZE = 58`）
- `SysMgmtRsp`（`CAN_ID = 0x302`, `STRUCT_FMT = '<BBHI48sH'`, `FRAME_SIZE = 58`）

每个类均提供：
- **`pack() -> bytes`**：按小端 `STRUCT_FMT` 打包主体字段，自动计算并回填 `self.crc16`，返回精确字节串；
- **`unpack(data: bytes)`**：先检查 `len(data) >= cls.FRAME_SIZE`（不足抛 `ValueError`），再按 `FRAME_SIZE` 切片解包并验算 `crc16`（CRC 错误抛 `ValueError`）。

---

## 三、设计权衡（Design Trade-offs）

### Trade-off 1：P0 先做纯 Python 零 ROS 2 依赖的 `omni_gateway.proto` vs 直接建完整 `colcon` ROS 2 包
- **备选方案**：一开始就在 `edge-ros2/` 写满 `package.xml`、`setup.py`、`rclpy` 节点和 launch 文件。
- **为何先做纯 Python 子包**：Windows 宿主机通常没有原生 ROS 2 Humble 环境。把协议编解码拆成纯标准库子包 `omni_gateway.proto`，就能让 `harness/bench_ipc.py` 和 `tests/test_p0_sandbox.py` **第一天在 Windows 零环境门槛跑通**，不被 `colcon` 编译和容器环境卡住启动节奏。
- **付出代价**：到了 P2 接入真实 ROS 2 Topic/Service 时，需要补一层 `package.xml`、`setup.py` 和 ROS 2 节点包装外壳。
- **何时推翻**：P2 在 RDK X5 或 Docker ROS 2 容器正式落地网关节点时，直接补全包结构，原有 `proto.py` 无需重写即可被 `rclpy` 节点直接 import。

### Trade-off 2：A 核网关先用 Python (`struct` + `@dataclass`) vs 直接用 C++ `rclcpp`
- **备选方案**：A 核 `can_gateway_node` 从一开始就用 C++ `rclcpp` + `omni_proto.h` 实现。
- **为何先用 Python**：在 `100Hz`（每 10ms 仅收发 1–2 帧 16B/26B 报文）的吞吐量下，Python 的 `struct` 编解码耗时在几十微秒量级，且**可以和 `harness/bench_ipc.py` 共享同一份 `proto.py`**，研发与迭代速度远高于 C++。
- **付出代价**：Python 受限于 GIL 与 GC 垃圾回收，在 CPU 极度受压时可能出现毫秒级尾部延迟抖动（P99 恶化）。
- **何时推翻**：这正好也是后续 **`Stress-Lab`** 的观测点——如果在 P3 压测中发现即便绑核后 Python 网关仍无法满足真机 `ctrl_rtt_p99_ms <= 5.0ms` 硬门禁，可利用早已自动生成好的 [omni_proto.h](file:///D:/Projects/omni-edge-infra/firmware-zephyr/include/omni_proto.h)，**零契约改动地把核心 `can_gateway_node` 重写为 C++ `rclcpp` 节点**。

### Trade-off 3：保持“薄协议翻译网关” vs 将 `Arbiter`/业务逻辑揉进网关进程
- **备选方案**：在读取 `can0` 的同一个进程里直接写完租约仲裁和本地避障逻辑。
- **为何坚持薄网关拆分**：遵循 SOA 与故障隔离原则——网关只做“二进制 CAN-FD ↔ 标准 ROS 2 Topic/Service 翻译”，不掺杂传感器几何计算或任务策略，边界最清晰、最容易单独替换传输后端或做单元测试。
- **付出代价**：在跨节点通信时会多出一次 ROS 2 IPC 跳数（几十到数百微秒开销），后续需要通过 ROS 2 Composable Nodes（进程内零拷贝组件）抵消。

---

## 四、当前“尚未实现”的后续内容（P2–P3 规划）

目前 `edge-ros2/` 下**还没有** `package.xml`、`setup.py` 以及 ROS 2 运行时节点，以下能力将在 P2/P3 阶段陆续添加：
- `can_gateway_node`（把 `SocketCAN` 与 ROS 2 `/cmd_vel_safe`、`/odom_fast`、`/power_health` 桥接起来）；
- SOA `Service Registry`（接收 M 核 `CAPABILITY_REPORT` 动态注册原子服务）；
- `Lifecycle Orchestrator`、`motion_arbiter`（`SCRIPT` vs `VLA` 租约仲裁）与 `local_safety_shield`；
- `power_sequencer`（配合 `PRE_SHUTDOWN`/`SHUTDOWN_ACK` 安全关机）；
- `zenoh-bridge-ros2dds` 与 `TROS.B` 视觉容器编排配置。
