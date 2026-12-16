# M1.2 真机点火与排障实战全案：`STM32H723` (`FDCAN1` + `MCUboot` + `DMA/D-Cache`)

> **归属里程碑**：`M1.2`（见 [docs/roadmap.md](../roadmap.md)）  
> **前置基线**：`NUCLEO-H723ZG` 已于 `2026-12-12` 完成单板首启（见 [zephyr-bringup-sop.md](../modules/zephyr-bringup-sop.md)）：`COM3 @ 115200` 正常、`PLL2_Q = 80MHz`、`PD0/PD1` 引脚定义、`FLASH: 44368 B`、`RAM: 14592 B`、`ctrl_tid` 栈水位 `504 / 2048 B`、`100Hz` 节拍零漂移。  
> **状态说明**：`Phase A`（物理 `1M/5Mbps CAN-FD` 互联、200ms 看门狗 `SAFE_STOP`、`CLEAR_FAULT` 恢复、Policy X/Y 全链路闭环）已于 `2026-12-16` 在真机实测完成；`Phase B`（`MCUboot` 双区签名回滚烧录）与 `Phase C`（`D-Cache`/24MHz 逻辑分析仪波形）仍标 `[待 ST-Link 实板烧录实测填入]`，**严禁预填未实测波形或延迟数字**。

---

## 一、物理接线与上电前电气红线检查（CAN-FD 1M / 5Mbps）

`NUCLEO-H723ZG` 只有 FDCAN 控制器（数字逻辑 `3.3V`），**板载无物理差分收发器**；而 `RDK X5` 板载了 `TCAN4550`（自带硬件级 `120Ω` 终端电阻开关与 `SH1.0 3P` 座子）。

### 1.1 物理连线拓扑

```text
[NUCLEO-H723ZG (3.3V IO)]                 [3.3V CAN-FD 收发器]              [RDK X5 (can0)]
  PD1 (FDCAN1_TX)  ---------------------->  TXD (注意确认丝印方向!)          板载 TCAN4550
  PD0 (FDCAN1_RX)  <----------------------  RXD                       <====>  SH1.0 3P 座子
  3V3 / GND        ---------------------->  VCC(3.3V) / GND   CANH <----------> CANH
                                                              CANL <----------> CANL
                                                              GND  <----------> GND (必接共地!)
```

### 1.2 上电前 5 项万用表 / 目视硬检（缺一不可）
1. **收发器型号核验**：必须为支持 CAN-FD 5Mbps BRS 高速段的 `3.3V` 收发器（`TJA1044` / `TCAN1044` / `TJA1051T/3` 且确认支持 3.3V IO `VIO` 或单 3.3V 供电）。**严禁使用 `TJA1050`（仅 5V 且不支持 FD）或 `SN65HVD230`（经典 CAN 1Mbps 上限，一开 5Mbps BRS 直接 Bus-Off）**。
2. **`TXD / RXD` 丝印核验**：多数成品 CAN 模块为“直连命名”（MCU `TX → 模块 TXD`、`MCU RX → 模块 RXD`），少数模块按“交叉命名”。接完后第一步先不接总线，用逻辑分析仪夹 `PD1` 和收发器 `CANH/L` 确认信号透传。
3. **共地（GND）与 3.3V 供电**：`NUCLEO`、收发器、`RDK X5` 三方必须共地，否则差分共模电压漂移会导致 5Mbps 段大量 CRC/Bit Error。
4. **断电测总线终端阻值（最关键）**：
   - CAN-FD 1M/5Mbps 要求总线物理两端各挂一个 `120Ω` 终端电阻，断电用万用表电阻档测量 `CANH` 与 `CANL` 之间阻值应为 **`55Ω ~ 65Ω`（两颗 120Ω 并联 ≈ 60Ω）**；
   - 若测得 `120Ω`，说明少开了一端终端电阻（检查 `RDK X5` 拨码开关与外接模块跳线帽）；若测得 `40Ω` 左右，说明误挂了 3 颗 `120Ω`；若开路（`∞`），5Mbps 数据段必丢包。
5. **24MHz 逻辑分析仪 4 通道接入建议**：
   - `CH0`：`PD1`（`FDCAN1_TX` TTL 逻辑电平，验证 M7 发出帧与采样点）；
   - `CH1`：`PD0`（`FDCAN1_RX` TTL 逻辑电平，对比 RX/TX 验证应答 ACK）；
   - `CH2`：空闲 GPIO 引脚（专供 `Thread_Ctrl` 100Hz 每周期翻转一次，抓脉冲周期实测真机抖动）；
   - `CH3`：红灯/紧急状态引脚 `PB14`（抓取拔线后 `Thread_Ctrl` 进入 `SAFE_STOP` 的毫秒级绝对时刻，与总线最后一帧比对看门狗真实响应耗时）。
   - **PulseView 解码提示**：由于入门级 24MHz 逻辑分析仪在 5Mbps 数据段仅有 ~4.8x 过采样，建议先在 `1M / 2M` 验通仲裁与应答，再切 `1M / 5M` 重点抓取 `100Hz` GPIO 与 `SAFE_STOP` 边沿；CAN-FD 总线抓包直接以 `RDK X5` 上 `candump -ta -x can0` 为准。

---

## 二、Phase A：物理 `CAN-FD (1M/5Mbps)` 闭环与看门狗急停验证

### 2.1 RDK X5 侧 `can0` 拉起与基线命令
```bash
# 1. 在 RDK X5 上关闭旧接口并以 1Mbps/5Mbps CAN-FD 模式重拉 can0
sudo ip link set can0 down || true
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on sample-point 0.875 dsample-point 0.75
sudo ip link set can0 txqueuelen 1024 up
ip -details -statistics link show can0

# 2. 终端 A：十六进制 + 协议人类可读解码同步监听
candump -ta can0 | python3 tools/candecode.py

# 3. 终端 B：运行 100Hz 真实总线闭环与 200ms 看门狗测试
python3 -B harness/bench_ipc.py --transport socketcan --iface can0 --frames 500 --rate-hz 100
```

### 2.2 必测对抗用例（含物理断线验证）
1. **正常 100Hz 闭环**：确认 `M7` 串口日志 `rx_filters=0/1` 正常收到 `0x101`，`bench_ipc.py` 输出 `drop_count == 0`、`rtt_p99_ms <= 5.0`、`slo_passed == true`。
2. **物理拔线看门狗测试**：在正常 `ACTIVE` 巡航下，手动拔掉杜邦线或执行 `sudo ip link set can0 down`：
   - **预期现象**：`NUCLEO-H723ZG` 板载红灯 `PB14` 在 **`200ms ~ 215ms`** 内立刻点亮，串口打出 `Watchdog timeout (>200ms): entering SAFE_STOP`；
   - 重新插回并运行 `CLEAR_FAULT`，红灯熄灭、状态回到 `IDLE_LOCKED`、速度保持 `0`（不窜车）。
3. **CAN Bus-Off / 错误帧观测**：`ip -s -d link show can0` 检查 `berr-counter tx 0 rx 0` 与 `bus-off` 计数必须为 `0`。

---

## 二·续、已实测现场排障实证 #2A：无 ACK 总线下 `can_send()` 同步阻塞致 100Hz 安全控制线程假死（2026-12-13）

> **发现背景**：在 `RDK X5` 尚未接入总线时，率先将 `NUCLEO-H723ZG`（`PD0/PD1` + `CN8 5V/GND`）接通红色 `CAN/CANFD` 收发器（`VIO=3.3V`、`120Ω=ON`、`STBY` 使能）并上电验证，意外通过 `COM3 @ 115200` 实时线程监控捕获了一起此前所有纯软测试与静态代码审查均未发现的 **致命级 RTOS 真机 Bug**。

### 1. 现场故障现象
- **硬件指示灯**：红板 `PWR` 常亮、`TX` 绿灯常亮（持续在差分总线发帧）；白板 `NUCLEO` 绿灯 `LD1` 停止 1Hz 闪烁，串口不再打印 `ctrl 100Hz alive`。
- **`COM3` 实时抓证（连续 60 秒 / 6 轮 `Thread analyze` 快照）**：
  - `ctrl_tid`（最高应用优先级 `prio=2`，负责 100Hz 控制闭环、200ms 看门狗与 `LD1` 闪烁）`Total CPU cycles used` 永久冻结在 **`19914`**（连续 6 轮零增长），`idle` 占 `97%`。

### 2. 根因机理（Zephyr API 语义陷阱 + ISO 11898 协议行为）
1. **Zephyr `can_send()` 参数误用（注释反催眠典型案例）**：[main.c](../../firmware-zephyr/src/main.c) 原代码写了 `(void)can_send(can_dev, &tx_frame, K_NO_WAIT, NULL, NULL);` 且注释声称“已做非阻塞保护”。实际上在 Zephyr CAN 子系统语义中，`timeout = K_NO_WAIT` **仅限制等待空闲硬件 TX 邮箱的时间**；一旦第 4 参数 `callback == NULL`，驱动在拿到第 1 个空邮箱后就会切入**同步阻塞模式**，在内部信号量上 `K_FOREVER` 挂起死等总线 ACK。
2. **ISO 11898 Error Passive 无限重传放大器**：
   - 此前未接红板时，`PD0/PD1` 悬空触发控制器直接报错；
   - 接通红板且无对端 `RDK X5` 应答时，发送帧经收发器完整回环，显性/隐性位监测全部通过，仅在帧尾 **ACK 槽收到隐性位（ACK Error）**；
   - 按 ISO 11898 规范，纯 **ACK Error** 最多将发端推入 **Error Passive（TEC 停在 128 上限，永不进 Bus-Off）** 并无限自动重传该帧——红板 `TX` 灯持续点亮，而 `ctrl_tid` 永久死等在 `can_send()` 内部信号量上，**彻底丧失触发 200ms 看门狗与 `SAFE_STOP` 的能力**！

### 3. 修复方案、Trade-off 与修复后实测对比
- **修复方式**：在 `firmware-zephyr/src/main.c` 新增 `can_tx_async_cb()` 非空异步回调及原子计数 `m_can_tx_drop_cnt` / `m_can_tx_err_cnt`，将 `send_chassis_tlm()` 与 `send_mgmt_rsp()` 全部改为 `can_send(can_dev, &tx_frame, K_NO_WAIT, can_tx_async_cb, NULL)`，并在 [test_p0_sandbox.py](../../tests/test_p0_sandbox.py) 新增静态回归守卫单测 `test_firmware_can_send_uses_async_callback`。
- **Design Trade-off**：
  - **备选方案**：开启 `CAN_MODE_ONE_SHOT`（单次发送不重传，无 ACK 立刻丢弃）。
  - **为何选择“保持正常自动重传 + 非空异步回调丢弃满邮箱遥测”**：`ONE_SHOT` 会在多节点正常仲裁失败时直接丢帧；采用异步回调既保留总线正常时的硬件级零丢失重传，又在物理断线/对端未上线时在占满 **3 个 FDCAN 硬件 TX 邮箱** 后立刻以 `-EAGAIN` 返回，零阻塞放行 100Hz 看门狗。（代价：断线期间前 3 个邮箱中的旧帧会在硬件层持续重传直到对端上线或软件 `can_stop`。）
- **修复后真机实测对照（2026-12-13 `COM3 @ 115200`，仍仅接红板无对端 ACK）**：

| 观测维度 | 修复前（`callback=NULL`） | 修复后（`can_tx_async_cb`） |
| :--- | :--- | :--- |
| **编译内存占用 (`west build`)** | `FLASH: 44368 B`, `RAM: 14592 B` | `FLASH: 44508 B (4.24%)`, `RAM: 14656 B (4.47%)` |
| **`ctrl_tid` CPU 周期变化** | 永久冻结在 **`19914`**（60s 零增长） | 启动 `70490` → 10s 后 **`33197625`**（正常持续增长） |
| **100Hz 心跳与绿灯 `LD1`** | 彻底卡死停闪 | `00.990s`~`09.990s` 连续 `ticks=100..1000` 零漂移，`LD1` 恢复 1Hz 闪烁 |
| **硬件 TX 邮箱满行为验证** | 死锁无法统计 | 精确观测 `tx_seq=100` 时 `tx_drop=97`（3 个 FDCAN 邮箱占满后其余 97 帧零阻塞返回） |
| **`ctrl_tid` / `bus_tid` 栈水位** | `ctrl: 384/2048 (18%)`, `bus: 472/2048 (23%)` | `ctrl: 512/2048 (25%)`, `bus: 472/2048 (23%)` |

### 2.3 Phase A 真机物理 `1M / 5Mbps CAN-FD` 实测结果（2026-12-16 实板验证）

> **真实硬件链路**：`RDK X5 (can0 TCAN4550 @ spi5.0, clock 20MHz)` ↔ 物理 `CANH/L/GND` 线束 ↔ `TJA1051T/3` 收发器（`120Ω=ON, VIO=3.3V`）↔ `NUCLEO-H723ZG (PD0/PD1)`；`NUCLEO` 经 `/dev/ttyACM0` 直连 `RDK X5` USB。

1. **`TCAN4550` 硬件时钟与采样点适配**：
   - `ip -details link show can0` 查出板载 `TCAN4550` 参考时钟为 **`clock 20000000` (20 MHz)**；因此 `1M / 5Mbps` 参数为 `bitrate 1000000 sample-point 0.850`（20 TQ）、`dbitrate 5000000 dsample-point 0.750`（4 TQ, `fd on`, `txqueuelen 1024`）。
   - 物理总线稳态捕获 `0x201` BRS 5Mbps 遥测严格 **`10.0 ms`** 周期，`berr-counter tx 0 rx 0`、`bus-off 0`，`STM32` 串口 **`tx_err=0`、`tx_drop=15607` 冻结零增长**。
2. **`bench_ipc.py` 基准实测（`--transport socketcan --iface can0 --frames 300 --rate-hz 100`）**：
   - `rtt_p50_ms = 6.768 ms`（`chrt -f 70` 下 **`6.366 ms`**）、`rtt_p99_ms = 10.737 ms`、**`watchdog_trip_ms = 204.43 ms`**、**`fault_cleared = True`**；
   - `STM32 /dev/ttyACM0` 精确记录：`fsm=2 (ACTIVE)` → `Watchdog timeout (>200ms): entering SAFE_STOP` → `Fault cleared via SYS_MGMT` (`fsm=4, veto=0x0001`)；
   - **拍频误差定位（诚实差距）**：尽管物理线 `berr-counter=0`，未先排空 RX 队列的 `bench_ipc.py` 在单拍 RTT 偶发跨过 `10ms` 边界时误计入 `34~45/300` 丢包；而每拍主动 `drain_rx()` 排空接收队列的 [canfd_vision_bridge.py](../../experiments/m1_m2_full_loop/canfd_vision_bridge.py) 在 500~1000 帧实跑中达到 **`frames_sent=1000, tlm_rx_count=1004, crc_errors=0, last_echo_cmd_seq=999`**（零丢帧）。
3. **三域全链路 Policy X / Policy Y 同步审计（见 [2026-12-16-policy-xy-live.txt](../../experiments/m1_m2_full_loop/logs/2026-12-16-policy-xy-live.txt)）**：
   - **Stage 1 稳态闭环**：`frames_sent=275, tlm_rx_count=277, crc_errors=0, active_ticks=192`，视觉检测到近距障碍时 `LocalSafetyShield` 裁剪 `vx=0 (OBSTACLE_STOP_FORWARD)`，M7 保持 `fsm=2, veto=0x0000`；
   - **Stage 2 Policy X（`kill -9 rdkx5_stereo_bridge.py`）**：`>500ms` 后桥接保持存活，切换为 `PERCEPTION_STALE` (`vx=0, req_state=1`)，M7 切回 `fsm=1`、`veto=0x0000`，**不触发红灯 `SAFE_STOP`**；
   - **Stage 3 Policy Y（`SIGSTOP` 冻结桥接 `>200ms`）**：M7 串口 `[00:28:24.030]` 实时打出 `Watchdog timeout (>200ms): entering SAFE_STOP` (`fsm=4, veto=0x0001`)；旁路 [ops_blackbox_sidecar.py](../../experiments/m1_m2_full_loop/ops_blackbox_sidecar.py) 捕获并原子落盘 `inc_1703789_0001`（`SAFE_STOP|HEARTBEAT_TIMEOUT`, **`570 pre + 109 post = 679 frames`**, `dropped_dumps=0`, 零 `.tmp` 残留）。
4. **设计权衡（Why `drain_rx()` + 独立 `Policy X/Y` 状态机）**：
   - 若把所有控制环失败都等同为断心跳（Policy Y），一次相机卡顿或进程重启就会让整车拉死急停、需人工发送 `CLEAR_FAULT` 才能复飞；拆分 Policy X（上层 `LocalSafetyShield` 锁零保心跳）与 Policy Y（M 核 200ms 硬件看门狗兜底网关/总线级死锁）付出的代价是状态迁移测试面扩大 1 倍，但同时保住了高频感知抖动期不停机恢复能力与底盘最终确定性安全底线。

---

## 三、Phase B：`MCUboot` 双区签名与防变砖自动回滚 SOP

### 3.1 STM32H723 1MB Flash 分区铁律
STM32H723 片上 Flash 物理擦除最小扇区为 **128KB**，因此 [nucleo_h723zg.overlay](../../firmware-zephyr/boards/nucleo_h723zg.overlay#L55-L78) 中所有分区起始地址与大小已严格按 `0x20000`（128KB）对齐：

| 分区节点 | Flash 偏移与大小 | 用途说明 |
| :--- | :--- | :--- |
| `boot_partition` | `0x00000000 ~ 0x00020000` (128KB) | MCUboot 引导程序（验签 + `swap-move` 换槽状态机） |
| `slot0_partition` | `0x00020000 ~ 0x00080000` (384KB) | 主运行区（Active Slot） |
| `slot1_partition` | `0x00080000 ~ 0x000E0000` (384KB) | OTA 下载缓冲与待测升级区（Secondary Slot） |
| `storage_partition` | `0x000E0000 ~ 0x00100000` (128KB) | `Zephyr NVS/Settings` 持久区（存 DTC 故障码） |

### 3.2 `sysbuild` 统一编译、签名与烧录命令流
```bash
# 1. 创建独立 sysbuild 配置后编译（同时编出 mcuboot + 签名后的 omni-edge 应用）
west build -b nucleo_h723zg --sysbuild firmware-zephyr -p

# 2. 一次性刷入 MCUboot (0x08000000) 与已签名 Golden Image 到 slot0 (0x08020000)
west flash

# 3. 确认串口输出：
#    I: Starting bootloader
#    I: Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
#    I: Booting image from slot 0
```

### 3.3 故意埋错固件触发自动回滚（`BOOT_PENDING` 门禁验收）
按照 [ADR-0003](../adr/0003-open-tradeoffs-proposal.md) 的两阶段确认策略，按以下步骤实证“零人工救砖”：
1. **Golden Image 转正**：首启进入 `IDLE_LOCKED` 并收到 A 核合法 `0x101` 帧后调用 `boot_write_img_confirmed()`，确保 `slot0` 标记为永久确认（`image_ok=1`）。
2. **制造“协议失联版”坏固件**：在测试分支中临时把 `OMNI_CAN_ID_CMD_MOTION_HB` 改错或注释掉 `boot_write_img_confirmed()` 调用，重新签名编译后通过 CAN-FD `OTA_BEGIN / OTA_CHUNK / OTA_COMMIT`（或 `west flash --domain firmware-zephyr` 仅刷入 `slot1` 并用 `imgtool` / `boot_request_upgrade(BOOT_UPGRADE_TEST)` 置位 `TEST` 标志）写入 `slot1`。
3. **重启观测回滚闭环**：
   - 第 1 次复位：MCUboot 把 `slot1` 换入 `slot0` 启动（`swap_type = TEST`, `image_ok = 0`），新固件因无法与 A 核握手（或未调用确认接口）停留在 `BOOT_PENDING`；
   - 看门狗/超时复位后（第 2 次复位）：MCUboot 检测到 `slot0` 未确认（`image_ok != 1`），自动执行反向 `revert` 将原 Golden Image 换回 `slot0`；
   - 串口日志确认重新回到旧版固件并正常响应 A 核 `0x101` 心跳。

---

## 四、Phase C：Case #2 硬核内核排障实验设计（M7 `D-Cache` / `MPU` / `TCM` / 中断抖动）

> **核心目的**：针对大厂 RTOS / 车控岗位高频必考题——**Cortex-M7 开启 L1 D-Cache 后的 DMA 内存一致性灾难**，在实板上制造可复现的真实 Bug 并对比 3 种工业界解法的性能 Trade-off。

### 4.1 实验 1：复现并解决 Cortex-M7 `DMA + L1 D-Cache` 脏数据幽灵 Bug
- **实验场景**：在 `STM32H723` 的 `AXI SRAM (0x24000000)` 上开辟一段共享环缓冲区（模拟高速 ADC / 编码器 / 以太网或 SPI IMU DMA 搬运），启用 Zephyr 默认的 Cortex-M7 `CONFIG_DCACHE=y`（Write-Back 写回策略）。
- **Bug 复现路径**：
  1. **Stale Read（读到陈旧 Cache）**：CPU 先读取过缓冲区 `buf[0] = 0xAA`（进入 D-Cache）；随后外设 DMA 绕过 CPU Cache 直接向物理内存 `AXI SRAM` 写入新样本 `0xBB`；CPU 再次读 `buf[0]` 时命中 D-Cache，读到的仍然是旧值 `0xAA`！
  2. **Dirty Eviction（脏行踢出覆盖 DMA）**：CPU 写入缓冲区头部元数据后未 `Clean`，D-Cache 行仍为 Dirty；DMA 写完数据后恰逢 Cache 满行替换（Eviction），把旧的 Dirty Cache 刷回物理 RAM，直接把刚收到的 DMA 数据踩成垃圾！
- **3 种工业级修复方案对比实测表（真机填表）**：

| 解法 | 实现方式 | 对 DMA 正确性 | CPU 访问延迟 / 算力代价 | RAM / 链接脚本代价 | 真机实测表现 `[待实测填入]` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **方案 1：软件 Cache 维护** | DMA TX 前调 `sys_cache_data_flush_range()`；RX 后调 `sys_cache_data_invd_range()` | 必须严格按 **32B Cache Line 对齐**，否则同 Line 邻近变量被误伤 | 每次 DMA 搬运增加百纳秒级维护耗时 | 零特殊分区要求，需 `__aligned(32)` | 错误次数：`[ ]`，周期耗时：`[ ] μs` |
| **方案 2：MPU Non-Cacheable 区** | 通过 Zephyr `zephyr,memory-attr = <( DT_MEM_ARM(ATTR_MPU_RAM_NOCACHE) )>` 或 `nocache` 段将 DMA 缓冲区划为不缓存 | 天然免疫 DMA 不一致 | CPU 直接读写该段无 Cache 加速，高频访问变慢 | 需消耗有限的 **Cortex-M7 MPU Region**（总共仅 16 个表项） | 错误次数：`[ ]`，周期耗时：`[ ] μs` |
| **方案 3：核心环放 `DTCM` / `ITCM`** | 将 `Thread_Ctrl` 热路径函数放 `ITCM (64KB)`、控制状态变量放 `DTCM (128KB)` | TCM 与内核直连，**不走 Cache 且零等待周期**（注：通用 DMA1/2 通常不能直接访问 M7 TCM） | 最快、抖动最小（消除 Cache Miss 尾延迟） | TCM 容量极宝贵（128KB DTCM） | `100Hz` GPIO 最大抖动：`[ ] μs` |

### 4.2 实验 2：实测 `Thread_Ctrl` `100Hz` 节拍抖动与中断抢占边界
- **观测方式**：在 `ctrl_thread_fn` 唤醒执行核心判断前翻转调试 GPIO 引脚（用逻辑分析仪以最高采样率抓上升沿间隔），同时读取 ARM CoreDebug `DWT->CYCCNT`（`550MHz` 周期计数器，分辨率 **1.82 ns**！）。
- **分组对比**：
  - `Group A`：无额外负载、`ctrl_thread_fn` 在普通 Flash + AXI SRAM；
  - `Group B`：故意注入高频总线风暴（1000+ fps 未知 CAN ID 刷屏）+ 低优线程连续刷写 `LOG_INF` 串口打印；
  - `Group C`：开启 `FDCAN` 硬件接收过滤（仅放行 `0x101 / 0x301`）+ 异步日志 + 控制热路径放入 `ITCM/DTCM`。
- **记录模板**：`Min / Avg / Max` 10ms 周期偏差（μs）、`DWT->CYCCNT` 单拍执行耗时（cycles / μs）、以及物理拔线到 `PB14` 红灯拉高的硬件端到端响应时间（目标 `200ms ~ 212ms`）。

---

## 五、M1.2 阶段 Trade-off 与防绿灯自查清单

1. **Trade-off（`swap-move` vs `overwrite-only`）**：
   - 本方案选 `MCUboot swap-move` 支持防变砖自动回滚，付出的代价是 `slot0` 与 `slot1` 必须各占 `384KB`（3 个 `128KB` 物理扇区），且 **`swap-move` 需在 `slot0` 末尾保留 1 个完整 `128KB` 擦除扇区用于搬移腾挪**，因此实际可用应用镜像硬上限被锁死在 **`(3 - 1) × 128KB - trailer ≈ 252KB`**（约 `256KB` 净空间以内，且升级切换多一次搬移耗时）；如果未来引入重型依赖把镜像撑破 `~252KB`，需推翻重选（或改用外部 QSPI Flash 存 `slot1` / 降级为无回滚 `overwrite-only`）。
2. **Leader 抽查自检问题（做完 M1.2 必过）**：
   - *STM32H7 的 D-Cache Line 宽度是多少字节（32B）？为什么执行 `Invalidate` 操作时如果缓冲区没有 32 字节对齐，会把相邻的全局变量莫名其妙清回旧值？*
   - *为什么 `NUCLEO-H723ZG` 的 CAN-FD 收发器不能直接复用经典 CAN 模块 `TJA1050`？`sample-point 875/750` 算错为什么经常导致“1Mbps 握手正常、一发 64B 数据帧就进 Bus-Off”？*
   - *`MCUboot` 的 `BOOT_PENDING` 机制下，如果新固件在上电 `10ms` 后就把 `image_ok` 置 1 了，这和没开回滚保护有什么本质区别？*
