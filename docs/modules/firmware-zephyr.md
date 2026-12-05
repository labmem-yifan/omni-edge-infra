# M-core Zephyr 实时安全固件模块（`firmware-zephyr/`）

> **对应文件**：
> - 构建脚本：[CMakeLists.txt](file:///D:/Projects/omni-edge-infra/firmware-zephyr/CMakeLists.txt)（6 行）
> - 功能裁剪配置：[prj.conf](file:///D:/Projects/omni-edge-infra/firmware-zephyr/prj.conf)（9 行）
> - 仿真板级设备树叠加：[native_sim.overlay](file:///D:/Projects/omni-edge-infra/firmware-zephyr/boards/native_sim.overlay)（11 行）
> - 自动生成协议头：[omni_proto.h](file:///D:/Projects/omni-edge-infra/firmware-zephyr/include/omni_proto.h)（145 行）
> - 固件主程序：[main.c](file:///D:/Projects/omni-edge-infra/firmware-zephyr/src/main.c)（216 行）

---

## 一、用汽车 MCU 工程概念快速看懂 Zephyr 目录

你在车企写数字钥匙应用层时习惯了“MCAL + BSW 配置工具生成的代码 + OS Task”，Zephyr RTOS 其实完全是同一种分工，只是全部换成了开源文本配置：

| 文件 | 车企 MCU 对照物 | 当前配置内容与含义 |
| :--- | :--- | :--- |
| [prj.conf](file:///D:/Projects/omni-edge-infra/firmware-zephyr/prj.conf) | BSW / OS 静态功能开关（类似 EB Tresos / DaVinci 勾选） | 开启 `CONFIG_ZBUS=y`（内部软总线）、`CONFIG_CAN=y` 与 `CONFIG_CAN_FD_MODE=y`（CAN-FD 模式）、`CONFIG_THREAD_ANALYZER=y`（线程栈高水位分析）、`CONFIG_LOG=y`（日志打印） |
| [native_sim.overlay](file:///D:/Projects/omni-edge-infra/firmware-zephyr/boards/native_sim.overlay) | MCAL 引脚与外设绑定配置 | 指定 `zephyr,canbus = &can_loopback0`，并把仿真接口设为 `host-interface = "vcan0"`（让编译出的 Linux 仿真固件直接连到宿主机虚拟 CAN 网卡） |
| [CMakeLists.txt](file:///D:/Projects/omni-edge-infra/firmware-zephyr/CMakeLists.txt) | 编译工程 Makefile / Keil 工程配置 | 引入 `$ENV{ZEPHYR_BASE}`，声明项目名 `omni_mcore_fw`，把 `include/` 加入头文件搜索路径并编译 `src/main.c` |

---

## 二、`src/main.c` 当前实现逐段拆解

当前 P0 固件实现了**双线程 + Zbus 解耦 + 100Hz 看门狗 + 故障清除应答**最小闭环：

### 1. `Zbus` 内部事件通道（第 13–41 行）
`Zbus` 类似于一个“编译期静态分配内存（零 `malloc`）的内部 publish-subscribe 总线”，用来把通信收发和控制决策彻底解耦：
- `chan_motion_cmd`（结构体 `struct zbus_motion_cmd`）：存放最新校验合法的运动目标 `vx_mm_s`、`wz_mrad_s`、`last_seq`、`rx_uptime_ms`（最近一次收到合法心跳的毫秒时间戳）、`req_state` 和 `exec_mode`。
- `chan_safety_state`（结构体 `struct zbus_safety_state`）：存放当前 `veto_mask`（安全否决位图）和 `fsm_state`（默认初始化为 `OMNI_FSM_STATE_IDLE_LOCKED`）。

### 2. CAN 驱动初始化与硬件过滤（第 43–44 行、第 180–216 行）
- `DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus))` 从设备树取得当前绑定的 CAN 控制器设备句柄；
- 定义长度为 16 帧的接收消息队列 `CAN_MSGQ_DEFINE(can_rx_msgq, 16)`；
- `main()` 启动后检查 `device_is_ready()` → 调用 `can_set_mode(can_dev, CAN_MODE_FD)` 和 `can_start(can_dev)`；
- 注册两条接收过滤器 `can_add_rx_filter_msgq()`：只允许 `OMNI_CAN_ID_CMD_MOTION_HB` (`0x101`) 和 `OMNI_CAN_ID_SYS_MGMT_REQ` (`0x301`) 进入 `can_rx_msgq`，其余帧在驱动/硬件层直接忽略。

### 3. `ctrl_thread_fn`：100Hz 实时安全与控制线程（第 90–127 行，优先级 `2`，栈 `2048B`）
按严格 `10ms`（`next_tick += 10`）周期唤醒，每次执行 4 步：
1. 读取 `chan_motion_cmd` 与 `chan_safety_state`；
2. **看门狗判决**：若 `cmd.rx_uptime_ms > 0 && (now - cmd.rx_uptime_ms) > OMNI_WATCHDOG_TIMEOUT_MS`（`200ms`），立刻置位 `OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT` 并强行将 `fsm_state` 切入 `OMNI_FSM_STATE_SAFE_STOP`；
3. 若 `safety.veto_mask == 0U`，才允许根据 `cmd.req_state` 切换为 `ACTIVE` 或保持 `IDLE_LOCKED`；
4. 更新 `chan_safety_state`，并调用 `send_chassis_tlm()`（第 48–69 行）打包 `0x201` (`TLM_CHASSIS_FAST`，带 `CAN_FRAME_FDF | CAN_FRAME_BRS` 标志与 CRC16）通过 `can_send(..., K_NO_WAIT, ...)` 发回 A 核。

### 4. `bus_thread_fn`：CAN-FD 接收与协议处理线程（第 130–185 行，优先级 `3`，栈 `2048B`）
阻塞等待 `k_msgq_get(&can_rx_msgq, &rx_frame, K_FOREVER)`，按帧 ID 分发：
- **收到 `0x101` (`CMD_MOTION_HB`)**：校验字节长度与 `omni_crc16_ccitt()`，合法后把指令连同当前 `k_uptime_get()` 写入 `chan_motion_cmd`（即完成一次“喂狗”）。
- **收到 `0x301` (`SYS_MGMT_REQ`)**：校验 CRC 后若为 `OMNI_MGMT_MSG_TYPE_CLEAR_FAULT`：
  1. 先读取 `chan_motion_cmd`，清零残留速度 (`vx_mm_s = 0`, `wz_mrad_s = 0`)、重置 `req_state = IDLE_LOCKED`、`exec_mode = NONE`，并刷新 `rx_uptime_ms = k_uptime_get()` 后发布；
  2. 再发布 `chan_safety_state`（`veto_mask = 0U`, `fsm_state = IDLE_LOCKED`），防止高优先级 `ctrl_thread_fn` 读到过期时间戳立刻再次误触发看门狗；
  3. 调用 `send_mgmt_rsp()`（第 71–87 行）回发 `0x302` (`SYS_MGMT_RSP`) 应答帧。

---

## 三、设计权衡（Design Trade-offs）

### Trade-off 1：Zephyr `Zbus` 事件总线 vs 全局变量 + `k_mutex` / `k_msgq`
- **备选方案**：直接定义几个带 `k_mutex` 保护的全局结构体，或者手写 `k_msgq` 点对点转发。
- **为何选 `Zbus`**：`Zbus` 在编译期静态分配通道内存（**零 `malloc` 动态分配，符合车规安全习惯**），天然支持“一发多收”。现在虽然只有 `ctrl_thread_fn` 和 `bus_thread_fn` 两个线程，但后续加装 IMU（`mod_imu.c`）或抗倾覆（`mod_anti_tipover.c`）时，新模块只需订阅/发布通道，**核心控制线程一行代码都不用改**。
- **付出代价**：需要开启 `CONFIG_ZBUS=y`（占用少量 Flash/RAM 与内部锁保护开销），且开发者需要理解 Zephyr 的静态链接段宏（`ZBUS_CHAN_DEFINE`）。
- **何时推翻**：如果极端追求 10kHz+ 微秒级超低延迟控制环，核心电机内环不应走 `Zbus`，而应在定时器中断/最高优线程内直读硬件寄存器，仅将状态摘要发给 `Zbus`。

### Trade-off 2：双线程优先级拆分（`Thread_Ctrl` prio=2 > `Thread_Bus` prio=3）+ 队列 vs 单线程轮询 / ISR 直算
- **备选方案**：① 在 CAN RX 中断（ISR）里直接验 CRC 甚至算控制；② 合并成一个大循环线程既收 CAN 又做 100Hz 定时。
- **为何选“ISR 进队 + `Thread_Ctrl` 抢占 `Thread_Bus`”**：① **ISR 严禁重计算和阻塞**（CRC 循环或 Zbus 锁等待一旦进 ISR 会拉长全局中断延迟）；② 当 CAN 总线遭遇异常刷屏（Bus Flood）时，让 `Thread_Ctrl`（prio=2）优先级高于 `Thread_Bus`（prio=3），确保无论总线多吵，100Hz 安全控制与看门狗检查永远准时抢占执行。
- **付出代价**：`can_rx_msgq` 深度固定为 `16` 帧，极端突发刷屏时旧帧或未被及时消费的管理帧可能入队失败；同时增加了少量线程栈内存开销（当前每线程 `2048B`）。
- **何时推翻**：若后续接入大量高频外设报文导致队列溢出，应按 CAN ID 拆分为“高优控制 msgq”与“低优管理 msgq”，防止 OTA 刷屏挤掉 `0x101` 控制帧。

### Trade-off 3：`can_send(..., K_NO_WAIT, ...)` 非阻塞发遥测 vs 阻塞等待发送完成
- **备选方案**：传 `K_MSEC(5)` 或 `K_FOREVER` 等待 CAN 硬件发送邮箱空闲。
- **为何选 `K_NO_WAIT`**：**实时控制环绝对不能被外部总线故障拖死**。如果物理总线上没有其他节点应答（ACK Error）或线缆被拔断，硬件发送邮箱会立刻堵死；用 `K_NO_WAIT` 时即使总线断了，`ctrl_thread_fn` 仍能以严格 `10ms` 周期运转并及时触发 `SAFE_STOP`。
- **付出代价**：总线短暂拥堵时，旧的 `TLM_CHASSIS_FAST` 遥测帧会被静默丢弃而不重发（因为下一帧 `10ms` 后就会到来，覆盖旧状态比补发过期速度更有意义）。
- **何时推翻**：仅适用于周期性高频遥测；对于不可丢失的管理应答 `send_mgmt_rsp()`，后续可增加短暂超时等待或独立发送重试队列。

### Trade-off 4：`CLEAR_FAULT` 显式解锁 + “先刷指令后清故障”顺序 vs 心跳恢复自动拉起
- **备选方案**：① 只要 A 核重新开始发 `CMD_MOTION_HB`，M 核自动退出 `SAFE_STOP`；② 收到 `CLEAR_FAULT` 时直接把 `veto_mask` 置 0。
- **为何这样设计**：① 断线恢复后**严禁无确认自动启动**，必须由上位机发 `CLEAR_FAULT` 显式确认（防无人预期自动窜车）；② 在 `main.c` 中特意先读取并清零 `chan_motion_cmd` 的速度/状态、把 `rx_uptime_ms` 刷新为当前时间，**然后再清零 `chan_safety_state.veto_mask`**，就是为了彻底堵死竞态窗口——否则 `ctrl_thread_fn` 刚好在此刻抢占，会看到“故障已清但心跳时间戳仍是几百毫秒前”，从而瞬间二次误触发看门狗！
- **付出代价**：多出一次恢复事务往返，上位机逻辑必须先处理 `CLEAR_FAULT` 再恢复发 `ACTIVE` 运动帧。

---

## 四、当前“尚未实现”的部分与 Mode B 注意事项

### P0 尚未实现（将在 P1–P3 逐步补齐）
- **无真实电机 PID 与编码器**：当前 `send_chassis_tlm()` 中 `ticks_l` / `ticks_r` 固定为 `0`，在 `ACTIVE` 态直接回显目标速度 `cmd->vx_mm_s` / `cmd->wz_mrad_s`。
- **无 `Thread_Pwr`**：尚未周期性采样 `INA260`、MCU 温度及通过 `CONFIG_THREAD_ANALYZER` 上报 `0x202` (`TLM_POWER_HEALTH`)。
- **无 `Thread_OTA` 与 MCUboot 分区**：尚未接入 Flash 分区表、`boot_write_img_confirmed()` 与分片刷写逻辑。
- **未处理其他 `SYS_MGMT_REQ` 子命令**：如 `PRE_SHUTDOWN`、`TIME_SYNC`、`CAPABILITY_QUERY`、`OTA_*`。

### Mode B 容器联调前的已知注意点
1. **Windows 宿主机未编译验证 C 代码**：本机暂无 Zephyr SDK，待启动 Mode B（Docker `zephyr-build` 容器）时需跑 `west build -b native_sim firmware-zephyr` 验证实际编译与运行。
2. **`native_sim.overlay` 的 SocketCAN 节点名**：当前 `native_sim.overlay` 中将 `zephyr,canbus` 指向 `&can_loopback0` 并配置了 `host-interface = "vcan0"`；在具体版本的 Zephyr `native_sim` 下绑定 Linux 宿主机 `vcan0` 时，需核对所用 Zephyr 版本使用的是 `can_native_linux`（`zephyr,native-linux-can`）还是其它节点名，必要时在 Mode B 联调时调整 `.overlay` 与 `prj.conf`（例如启用 `CONFIG_CAN_NATIVE_LINUX`）。
