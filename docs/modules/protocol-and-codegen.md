# 协议契约与双端代码生成模块（`docs/contracts/` + `tools/`）

> **对应文件**：
> - 契约定义：[protocol.json](file:///D:/Projects/omni-edge-infra/docs/contracts/protocol.json)（`v0.1.0`）
> - 生成器脚本：[gen_protocol.py](file:///D:/Projects/omni-edge-infra/tools/gen_protocol.py)（251 行，纯 Python 3.12 标准库）
> - 生成产物 C 端：[omni_proto.h](file:///D:/Projects/omni-edge-infra/firmware-zephyr/include/omni_proto.h)（145 行，**严禁手改**）
> - 生成产物 Python 端：[proto.py](file:///D:/Projects/omni-edge-infra/edge-ros2/omni_gateway/proto.py)（307 行，**严禁手改**）

---

## 一、这个模块解决什么问题？

在传统车载/嵌入式开发里，M 核（C 语言）和上位机（Python/C++）各自手写一遍报文结构体，最容易出现**大小端错位、结构体内存对齐多塞了填充字节、或者一端改了字段另一端忘了改**的隐蔽 Bug。

本模块采用**单一真理源（Single Source of Truth）**：
- 把所有跨核 CAN-FD 帧、枚举和位图集中定义在 [protocol.json](file:///D:/Projects/omni-edge-infra/docs/contracts/protocol.json)；
- 每次改动协议后运行一次 `python tools/gen_protocol.py`，同时生成 C 头文件和 Python 编解码类；
- C 端自动加上 `__attribute__((packed))` 与编译期 `_Static_assert` 尺寸检查，Python 端使用小端紧凑 `struct`（`<`），从根上保证双端二进制字节流 100% 对齐。

---

## 二、`protocol.json` 结构拆解

当前契约（`v0.1.0`）包含 4 个顶层字段：

### 1. `bus`（总线与看门狗参数）
- `name`: `"can0"`
- `mtu_bytes`: `64`（CAN-FD 单帧最大载荷 64 字节）
- `nominal_bitrate`: `1000000`（仲裁段 1 Mbps）、`data_bitrate`: `5000000`（数据段 5 Mbps）
- `watchdog_timeout_ms`: `200`（M 核 200ms 看门狗超时阈值）

### 2. `enums`（全局状态与命令枚举）
- `fsm_state`：`BOOT_PENDING(0)`、`IDLE_LOCKED(1)`、`ACTIVE(2)`、`DEGRADED_LOW_PWR(3)`、`SAFE_STOP(4)`、`SHUTDOWN_WAIT(5)`、`LOW_POWER_SLEEP(6)`
- `exec_mode`：`NONE(0)`、`MANUAL(1)`、`SCRIPT(2)`、`VLA(3)`（标识当前持有运动租约的执行通道）
- `mgmt_msg_type`：`CLEAR_FAULT(1)`、`PRE_SHUTDOWN(2)`、`SHUTDOWN_ACK(3)`、`TIME_SYNC(4)`、`CAPABILITY_QUERY(5)`、`CAPABILITY_REPORT(6)`、`OTA_BEGIN(16)`、`OTA_CHUNK(17)`、`OTA_COMMIT(18)`

### 3. `bitmasks`（位图定义，生成器自动转为 `1U << bit`）
- `safety_veto_bits`：bit0 `HEARTBEAT_TIMEOUT`、bit1 `OVERCURRENT`、bit2 `UNDERVOLTAGE`、bit3 `TIPOVER`、bit4 `ESTOP_HW`、bit5 `CRC_ERROR_BURST`
- `capability_bits`：bit0 `CHASSIS_DIFF`、bit1 `IMU_6DOF`、bit2 `POWER_INA260`、bit3 `ARM_EXTENSION`

### 4. `frames`（5 条核心 CAN-FD 帧）

| CAN ID | 帧名 | 方向 | 周期 | 字节数 | 用途说明 |
| :--- | :--- | :--- | :--- | :---: | :--- |
| `0x101` | `CMD_MOTION_HB` | `A_TO_M` | 100Hz | **16B** | 运动目标速度 `(vx_mm_s, wz_mrad_s)`、请求状态、当前 `exec_mode` + 上位机心跳 |
| `0x201` | `TLM_CHASSIS_FAST` | `M_TO_A` | 100Hz | **26B** | 实测速度、左右编码器累计脉冲 `ticks_l/r`、`echo_cmd_seq`（供算 RTT）、状态与故障位图 |
| `0x202` | `TLM_POWER_HEALTH` | `M_TO_A` | 10Hz | **16B** | INA260 电压/电流/功率、MCU 温度、Zephyr 最低剩余栈水位 `min_stack_free`、CPU 占用 |
| `0x301` | `SYS_MGMT_REQ` | `A_TO_M` | 事件 | **58B** | 管理指令请求（清故障、软关机通知、OTA 分片，含 `bytes[48]` 载荷） |
| `0x302` | `SYS_MGMT_RSP` | `M_TO_A` | 事件 | **58B** | M 核对管理指令的应答帧（含 `status`、`arg_u32`、`bytes[48]`） |

> **校验机制**：每帧最后 2 字节固定为 `crc16`（`CRC-16/CCITT-FALSE`，初始值 `0xFFFF`，多项式 `0x1021`），覆盖前面所有字节。

---

## 三、`tools/gen_protocol.py` 内部实现逻辑

脚本完全不依赖 `PyYAML` 等第三方库，内部由 4 个函数构成：

1. **`parse_field_type(ftype)`**（第 29–38 行）：
   - 通过 `TYPE_MAP` 映射基础整数类型（`uint8`/`int8`/`uint16`/`int16`/`uint32`/`int32`）；
   - 通过正则 `BYTES_RE = ^bytes\[(\d+)\]$` 解析定长字节数组（例如 `bytes[48]`）。
2. **`render_c_header(contract)`**（第 41–121 行）：
   - 生成 `OMNI_CAN_MTU_BYTES`、`OMNI_WATCHDOG_TIMEOUT_MS`、`enum omni_*`、`#define OMNI_*` 位掩码与 CAN ID 宏；
   - 为每帧生成 `typedef struct __attribute__((packed)) { ... } omni_<name>_t;`（取消编译器字节填充）；
   - 生成两条编译期断言 `_Static_assert`（验证结构大小精确等于字段之和且 `<= 64U`）；
   - 内联写入 C 版 `omni_crc16_ccitt()` 算法。
3. **`render_python_codec(contract)`**（第 124–233 行）：
   - 生成 Python 版 `crc16_ccitt()` 与 5 个 `IntEnum`（注意：对 `bitmasks` 会去掉 `_bits` 后缀，例如 `safety_veto_bits` 生成 `class SafetyVeto(IntEnum)`）；
   - 为每帧生成 `@dataclass`，小端格式串如 `CmdMotionHb.STRUCT_FMT = '<HIhhBBBBH'`；
   - `pack()` 自动打包除最后字段外的所有字节、计算 CRC 并拼接；`unpack()` 校验最小字节长度与 CRC，不匹配直接抛 `ValueError`。
4. **`main()`**（第 236–247 行）：
   - 读取 `docs/contracts/protocol.json`，用统一 `\n` 换行符写出 `omni_proto.h` 和 `proto.py`。

---

## 四、设计权衡（Design Trade-offs）

### Trade-off 1：契约描述格式选 `JSON` vs `YAML` / `Protobuf` / `CAN DBC`
- **备选方案**：① `YAML`（可读性好、支持注释）；② `Protobuf`（成熟跨语言序列化）；③ 车企传统 `CAN DBC`（Vector 工具链生态）。
- **为何选 `JSON`**：Python 3.12 标准库自带 `json` 模块，**零第三方依赖**就能在任何裸机直接跑通生成器；而 `Protobuf` 偏重变长编码（varint）与动态分配，不适合直接映射到 64B 定长 CAN-FD 帧；`DBC` 则偏向底层信号位拼接，表达枚举状态机和业务语义不够直观。
- **付出代价**：JSON 不支持行内注释（只能用 `"desc"` 字段代替），人工编辑不如 YAML 清爽。
- **何时推翻/扩展**：当后续需要用 CANalyzer / Canalyst 等商业 CAN 工具直接解析 `can0` 抓包时，**无需推翻 JSON 真理源**，只需在 `tools/gen_protocol.py` 增加一个导出 `.dbc` 的输出函数即可。

### Trade-off 2：C 端 `__attribute__((packed))` 直接映射 vs 手动逐字节位移序列化
- **备选方案**：手写类似 `buf[0] = val & 0xFF; buf[1] = (val >> 8) & 0xFF;` 的逐字节编解码函数。
- **为何选 `__attribute__((packed))` + `_Static_assert`**：代码极简、零序列化循环开销，编译期就能锁死“C 结构体字节数 == 契约字节数 <= 64”。
- **付出代价**：① 隐含了 **A 核（ARM64/x86_64）与 M 核（Cortex-M7）同为小端序（Little-Endian）** 的前提；② 在严格要求字节对齐的 MCU 上，禁止直接将未对齐的接收缓冲区指针强转为 `omni_*_t *` 访问，必须像 `main.c` 中那样先 `memcpy(&pkt, rx_frame.data, sizeof(pkt))` 到栈上局部变量。
- **何时推翻**：如果未来接入大端序（Big-Endian）外设芯片，必须改为显式字节序转换或逐字节位移编码。

### Trade-off 3：软件尾字节 `CRC-16/CCITT-FALSE` vs 仅用 CAN-FD 硬件 CRC vs P0 一步上完整 AUTOSAR E2E
- **备选方案**：① 认为 CAN-FD 物理层自带硬件 CRC 就够了；② P0 就直接加上车规 `E2E`（`Alive Counter` + `Data ID`）。
- **为何选软件尾字节 `CRC16`**：CAN-FD 硬件 CRC 只保护“物理收发器之间的总线传输”，无法发现**软件打包越界、SocketCAN/队列截断、内存踩踏或双端协议版本不一致**；同时在 P0 先不上完整 E2E，是为了把首日验证聚焦在 RTT 与看门狗主干，避免过早把状态机复杂化。
- **付出代价**：当前单凭 `CRC16` 能查出字节损坏，但查不出“帧冻结重复发送（Replay/Stuck）”。
- **何时推翻**：进入 P1/P2 车规扩展插件化阶段时，在契约字段与校验函数上叠加 `Alive Counter`（0–15）与 `Data ID` 参与 CRC 即可平滑升级为 E2E。

### Trade-off 4：`SYS_MGMT` 固定 58B 帧（含 48B 静态载荷）vs 按 `payload_len` 变长发送
- **备选方案**：按每条管理指令实际 `payload_len` 动态截断 CAN-FD 发送长度。
- **为何选定长 58B**：消除变长切片边界校验复杂度和缓冲区越界风险，生成器的 `unpack()` 可以对每类帧使用同一固定 `FRAME_SIZE` 校验。
- **付出代价**：即便发送无载荷的 `CLEAR_FAULT`，物理总线上仍按 CAN-FD 64B（DLC=15）发满。但在 `5Mbps` 数据段速率下，1 帧仅占约 `~120µs` 且管理帧为低频事件触发，带宽代价可忽略。
- **何时推翻**：只有当需要通过管理通道高频持续流式传输大数据时，才需要拆分成紧凑短帧。

---

## 五、如何安全修改协议 + 当前实现局限

### 标准改协议流程
1. 修改 [protocol.json](file:///D:/Projects/omni-edge-infra/docs/contracts/protocol.json)（注意新帧最后一个字段必须仍为 `uint16` 类型的 `crc16`，总长 `<= 64` 字节）。
2. 在仓库根目录执行：
   ```powershell
   python tools/gen_protocol.py
   python -B -m unittest discover -s tests -v
   ```
3. 确认 [test_p0_sandbox.py](file:///D:/Projects/omni-edge-infra/tests/test_p0_sandbox.py) 中的 `test_protocol_files_in_sync` 和 `test_frame_sizes_within_can_fd_mtu` 通过。

### 当前实现现状与局限
- **已实现**：完整的 P0 协议定义、双端代码生成、CRC16 校验与编解码同步测试。
- **尚未实现（后续阶段）**：
  - 生成器目前强假定每帧**最后一个字段固定为 2 字节 `crc16`**（代码中硬编码了 `STRUCT_FMT[:-1]` 与 `sliced[:-2]`）；
  - 尚未包含车规扩展所需的 `E2E`（`Alive Counter` + `Data ID`）校验包装与 `SecOC` 鉴权字段（预留到后期插件化阶段扩展）。
