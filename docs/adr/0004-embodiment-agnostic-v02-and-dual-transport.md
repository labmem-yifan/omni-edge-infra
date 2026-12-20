# ADR-0004: 通用受肉协议 `v0.2`、双传输层抽象与 AI 生成适配安全铁笼

## 状态
Proposed（待第 1~4 关全量复盘完成、并进入白板先手设计评审后转为 Accepted 并排期改造；当前 `protocol.json` v0.1.0 与 `firmware-zephyr/src/main.c` 保持冻结不动）

## 背景
在第 1 关（A↔M 跨核通信与安全裁判）复盘中，识别出当前 `protocol.json` v0.1.0 面向“可交付通用具身底座”（见 [RFC-002](../rfc-002-incarnation.md)）存在以下结构性债务：
1. 高频控制/遥测帧 `0x101 / 0x201` 仍写死了轮式底盘字段 `vx_mm_s / wz_mrad_s`，无法直接承载 6-DOF 机械臂、绳驱柔性触手、16-DOF 灵巧手或多足本体；
2. 物理传输层仅绑定 `CAN-FD (64B)`，高自由度 + 触觉阵列 + 1kHz 力控会撞上有效吞吐与分包延迟天花板；
3. 尚未向外部汽车/机器人工具链导出标准 `.dbc`，也缺少上电协议版本号硬握手；
4. 通用数组 `cmd_vec[N]` 降低直接抓包可读性，需自描述观测与 Profiling 机制兜底；
5. 若未来借助大模型快速生成不同身体的 `body_adapter.c`，必须先建立窄接口与自动化安全铁笼，严禁把安全权威交给生成代码。

---

## 决策点 1：`protocol.json v0.2` 解耦为「不变安全信封 + 通用 `N-DOF` 通道数组」

- **对标工业实践**：`CiA 402 / EtherCAT` 通道模型、`ros2_control` `cmd[0..N-1] / state[0..N-1]`、宇树 `LowCmd / LowState`。
- **设计方案**：
  1. **安全信封层（全身体共享不变）**：`seq_id`、`ts_ms`、`echo_cmd_seq`、`fsm_state`、`exec_mode`、`veto_bits`、`crc16/crc32`；
  2. **通用执行器数组层（删除写死的 `vx / wz`）**：`embodiment_id`（1B）、`ctrl_space`（1B：速度/位置/力矩/混合）、`dof_count`（1B）、`int16 cmd_vec[N]`；
  3. **开机自报家门 `BODY_MANIFEST`（走 `0x301/0x302`）**：M 核上电上报身体类型、自由度个数 `N`、各通道物理含义、单位、上下限与过流/过压保护阈值；上层运动学换算与策略插件全部按 `embodiment_id` 动态挂载。
- **Design Trade-off**：
  - *备选方案*：为每种身体单独维护一份 `protocol_car.json` / `protocol_arm.json` / `protocol_tentacle.json`。
  - *为何不选*：会导致 A 核网关、M 核看门狗、黑匣子与单测分裂成多套代码，违背通用底座初衷。
  - *付出代价*：总线裸帧不再直接出现 `vx=300`，且 M 核需挂载极薄的 `body_adapter.c` 做通道映射。
  - *何时推翻*：仅当某一极端身体需要特殊硬件闭环帧格式（无法压入 `int16` 数组）且与其余本体无复用价值时，允许单独走私有扩展通道。

---

## 决策点 2：语义负载与物理传输层解耦（`CAN-FD` + `Ethernet` 双传输插件）

- **硬件前提**：`RDK X5` 与 `NUCLEO-H723ZG` 均自带原生 RJ45 网口，一根网线即可直连验证。
- **带宽账本**：
  - **`CAN-FD (5Mbps, <= 64B)`**：扣头与 CRC 后单帧可装 ~20~24 路 `int16` 指令；硬件非破坏仲裁、抗电机强干扰、零协议栈开销，适合 `<= 20 DOF` 本体或作为“末端灵巧手/分布式小关节”子总线；
  - **`Ethernet (100M/1G, <= 1472B UDP/Raw L2)`**：有效带宽提升 20~200 倍，单帧直塞 64+ DOF 与百通道触觉矩阵，并支持后续演进 `EtherCAT / PTP`。
- **架构落地**：控制状态机、`Zbus`、200ms 看门狗与安全护栏保持不变，仅在两端抽象统一 `Transport` 插件（`CanFdTransport` / `EthUdpTransport`）。
- **Design Trade-off & M1.2 联动**：
  - *代价*：在 `STM32H723` 开启 `ETH DMA` 后，将直面 Cortex-M7 最经典的 **DMA + L1 D-Cache 内存一致性问题**（DMA 描述符与缓冲区须放置于 `D2 SRAM` 并配 `MPU Non-Cacheable` 或严格 32B 对齐 `Clean/Invalidate`）；同时需评估协议栈内存占用是否逼近 MCUboot `swap-move` `~252KB` 镜像上限。
  - *为何值得*：既突破了 CAN-FD 自由度天花板，又把 M1.2 Case #2 的 `D-Cache` 排障从人工构造实验升级为真实网卡驱动实战。

---

## 决策点 3：对外可交付补丁（`.dbc` 自动导出 + 开机版本硬握手）

- **问题**：纯私有 JSON 虽适合仓内零依赖维护，但车企/第三方测试工具（CANoe、SavvyCAN、Foxglove）默认认 `.dbc`；且 `version: "0.1.0"` 尚未做运行时跨核校验。
- **改造方案**：
  1. 在 `tools/gen_protocol.py` 增加 `--emit-dbc` 子命令，从同一份 `protocol.json` 同步导出标准 `.dbc` 文件（`check_all.py` 一并校验同步）；
  2. 在 `0x301/0x302` 增加开机 `PROTOCOL_VERSION_HASH` 握手（由 `protocol.json` 内容哈希生成），A/M 核版本不一致时硬锁 `IDLE_LOCKED / VERSION_MISMATCH`，严禁进入 `ACTIVE`。
- **Design Trade-off**：多维护约 80 行纯标准库 `.dbc` 渲染代码；换来外部工业工具链即插即用，以及杜绝“只刷 A 核忘刷 M 核”的灾难性现场错位。

---

## 决策点 4：自描述观测与通道级 Profiling 层（化解通用数组可读性下降）

- **设计方案**：
  1. **实时解码增强**：`tools/candecode.py` 在握手阶段缓存 `BodyManifest`，实时把 `cmd_vec[0]=420` 翻译为人类可读名称+单位（如 `tendon_north=420 mN`），并顺带统计每通道饱和率、变化率毛刺与通信抖动；
  2. **离线黑匣子自解释**：在 `.mcap` / `.meta.json` 文件头中固化本次连接的 `BodyManifest` 快照，保证数月后回放任意历史事故包均可精确还原通道语义。
- **Design Trade-off**：握手包与黑匣子头多出几百字节元数据；高频 100Hz 线上载荷保持零膨胀。

---

## 决策点 5：大模型生成 `body_adapter.c` 的安全铁笼（AI-Native 硬件适配 Harness）

- **定位**：新接入舵机、FOC 电机或气泵时，允许用 Prompt + Datasheet 由 LLM 生成底层的寄存器/协议映射样板代码，但**安全最终裁决权绝对禁止下放给生成代码**。
- **四道硬约束**：
  1. **极窄 4 函数契约**：生成模块仅允许实现 `body_init()`、`body_apply_cmd(const int16_t safe_vec[], uint8_t n)`、`body_read_state(int16_t out_vec[], uint8_t n)`、`body_emergency_stop()`；
  2. **权威前置在冻结核**：`ctrl_tid`（人工审核）在调用 `body_apply_cmd()` 前强制完成 200ms 看门狗检查与 `BodyManifest` 物理上下限裁剪；一旦触发 `SAFE_STOP`，直接旁路业务调用 `body_emergency_stop()` 断能；
  3. **静态安全门禁（纳入 `check_all.py`）**：禁止 `body_adapter.c` 出现动态内存分配（`malloc/calloc`）、`K_FOREVER` 无超时阻塞或 `can_send(..., NULL, ...)` 同步阻塞调用；
  4. **仿真准入**：必须先在 `native_sim` 通过越界输入裁剪、急停归零与异常返回码 3 类测试，才允许编译烧录真机。
- **Design Trade-off**：限制了生成代码自由度（不能自行开线程或修改状态机）；换来在高频更换测试身体时依然守住“绝不因 AI 幻觉导致失控窜车或烧电机”的底线。

---

## 待落地改造清单（排期至第 4 关复盘完毕后白板先手推进）

- [ ] 补齐 `tools/gen_protocol.py --emit-dbc` 导出标准 `.dbc` 并接入 `check_all.py`
- [ ] 设计 `protocol.json v0.2`（安全信封 + `N-DOF` 数组 + `BODY_MANIFEST` + `PROTOCOL_VERSION_HASH` 握手）
- [ ] 在 A/M 双端抽象 `CanFdTransport` 与 `EthUdpTransport`（直连网口实测 M7 `D-Cache` 一致性）
- [ ] 升级 `tools/candecode.py` 与黑匣子元数据头支持 `BodyManifest` 自描述翻译与通道 Profiling
- [ ] 制定 `firmware-zephyr/include/body_adapter.h` 4 函数接口与 `check_all.py` 静态禁令门禁
