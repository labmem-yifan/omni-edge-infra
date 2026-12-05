# ADR-0002: M-core 硬件平台升级为 STM32H723 (`NUCLEO-H723ZG`)

## 状态
Accepted (P1 Hardware Selection)

## 背景
1. `omni-edge-infra` 定位为面向下一代端-边异构移动机器人的软件定义底座（`OmniEdge Sentry`），Domain A（M-core 实时安全域）需要承载 `Zephyr RTOS`（`Zbus` 插件化总线）与 `MCUboot` 双区签名回滚，并在后续阶段预留充足的扩展裕度（`INA260` 功耗采样、IMU 融合、抗倾覆保护、DTC 故障码及可选端侧以太网/SOA 演进）。
2. 硬件采购需满足**零焊接开箱即用**约束，同时在内存层级与隔离机制上对齐主流新一代车载实时控制器（如从 M4 演进至 Cortex-M7 平台的域/区域控制器）。

## 决策
1. **选定 M-core 开发板**：采用 **`ST 官方原装 NUCLEO-H723ZG`**（`STM32H723ZGT6`，Cortex-M7 @ 550MHz，1MB Flash / 564KB RAM）。
   - 原厂已焊接排针（免焊直接插接），板载 **3 路原生 FDCAN**、**RJ45 百兆以太网口（MAC/PHY）** 以及 **`STLINK-V3E`**（集成 SWD 烧录调试与 USB 虚拟串口）。
2. **双芯 CAN-FD 物理互联方案**：
   - A-core 侧：`RDK X5` 已板载 `TCAN4550` CAN-FD 控制器/收发器（物理接口为 `SH1.0 3P` 座子，带板载 `120Ω` 终端电阻开关）。
   - M-core 侧：`NUCLEO-H723ZG` 仅带 FDCAN 控制器、不带物理收发器，需外接免焊 3.3V CAN-FD 收发器模块（`TJA1044` / `TCAN1044`，严禁使用仅支持经典 CAN 的 `TJA1050` / `SN65HVD230`）并通过 `SH1.0 3P 转 2.54mm 杜邦母头` 线缆与 `RDK X5` 对接。
3. **M-core 确定性隔离路线**：
   - 在 M7 上通过 `ITCM/DTCM` 放置 100Hz 高实时控制环与 200ms 看门狗以消除 Cache Miss 抖动，并利用 `MPU` 划分 Non-cacheable DMA 缓冲区（或显式执行 Cache Clean/Invalidate），与 A-core 的 Linux `cgroups` + `SCHED_FIFO` + 绑核形成端-边对称的确定性延迟保障。

## 设计权衡（Design Trade-offs）

### 备选方案
1. **方案 A：`NUCLEO-G474RE`**（Cortex-M4 @ 170MHz，512KB Flash / 128KB RAM，板载 FDCAN + STLINK-V3E，约 ¥200–230）。
2. **方案 B：第三方裸板 `WeAct STM32H743VIT6`**（Cortex-M7 @ 480MHz，约 ¥80，但排针未焊接、无板载调试器、无板载网口）。
3. **方案 C：带硬件 EL2 Hypervisor 虚拟化的车规 `Cortex-R52` 开发板**（ARMv8-R，开发板通常 ¥2,000+）。

### 为何选择当前方案（`NUCLEO-H723ZG`）
1. **解锁 Zonal“CAN-FD + 以太网”双总线演进路径**：原生自带 RJ45 百兆网口，后续可在不更换硬件的前提下，从单纯 CAN-FD 演进为“CAN-FD 承载高确定性安全控制 + 以太网承载高速 OTA / `zenoh-pico` 原生 SOA 节点”。
2. **充裕的 Flash/RAM 支撑插件化不缩水**：相比 G474（MCUboot 双区每槽仅 `224KB`、RAM `128KB`），H723 的 `1MB Flash / 564KB RAM` 可从容容纳 MCUboot 双区、完整 `Zbus` 车规插件与未来 LwIP/`zenoh-pico` 协议栈。
3. **补齐 M7 底软体感**：能够实战 M7 特有的 `L1 I/D-Cache`、`ITCM/DTCM` 与 `DMA Cache 一致性`（与现代车载 M7 平台工程痛点同源）。
4. **免焊与自带调试链路**：相比第三方 H743 裸板省去全部焊接与额外调试器采购，接一根 Micro-USB 线即可完成 Zephyr 烧录与串口日志观察。

### 付出的代价
1. **硬件成本小幅上升**：比 `NUCLEO-G474RE` 贵约 ¥100–150。
2. **板型尺寸略大**：Nucleo-144（约 `7cm × 13cm`）占地略大于 Nucleo-64（`7cm × 8cm`），但在桌面调试及 P5 轮式小车底盘上完全可接受。
3. **Cache/DMA 复杂度**：Cortex-M7 引入 L1 D-Cache 后，自研外设 DMA 驱动必须正确配置 MPU Non-cacheable 属性或维护 Cache 一致性（Zephyr 官方驱动默认已妥善处理，但在底层排障或自定义外设驱动时需重点关注）。
4. **无硬件虚拟化**：Cortex-M7 属 `ARMv7E-M`，仅有 `MPU` 内存保护而无 `EL2` 硬件虚拟化；M 核域内隔离依赖 MPU、TCM 与 RTOS 抢占优先级。

### 何时推翻重选
- 若未来 P5 装车遇到极端极限的底盘体积限制且确定完全不使用 M 核以太网，可利用 Zephyr 设备树抽象平滑回退至 `NUCLEO-G474RE`；
- 若后续课题目标转向在 MCU 上运行真正的多操作系统硬件虚拟化（Hypervisor）或锁步安全岛，则需迁移至 `ARMv8-R (Cortex-R52 / R82)` 平台。
