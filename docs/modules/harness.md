# AI-Native 压测与 SLO 评测模块（`harness/`）

> **对应文件**：[bench_ipc.py](file:///D:/Projects/omni-edge-infra/harness/bench_ipc.py)（332 行，纯 Python 3.12 标准库）

---

## 一、这个模块在做什么？

在项目尚未采购任何开发板前，[bench_ipc.py](file:///D:/Projects/omni-edge-infra/harness/bench_ipc.py) 承担两个角色：
1. **P0 跨核通信基准与看门狗验收器**：以 `100Hz` 节拍向 M 核发运动心跳帧，统计往返延迟（`P50 / P95 / P99`）和丢包数；随后故意停发心跳验证 `200ms` 看门狗触发 `SAFE_STOP`，再发 `CLEAR_FAULT` 验证故障恢复；
2. **未来 `Agent Harness` 的原型**：把运行结果收敛为标准 JSON 报告与布尔型 SLO 门禁（`slo_passed: true/false`），并用进程退出码（`0` / `1`）作为自动化门禁信号。

---

## 二、代码架构与双传输后端设计

### 1. 抽象传输接口：`CanTransport`（第 34–40 行）
利用 Python `typing.Protocol` 定义了极简总线接口（`send`、`recv`、`close`），让同一套压测逻辑 `run_benchmark()` 可以无缝运行在本地内存仿真或真 Linux 内核 SocketCAN 上。

### 2. 后端 A：`MockMCoreSimulator`（第 42–144 行，Windows 本地可跑）
当 `--transport mock` 时启用。它在后台启动一个守护线程 `_run()`，严格模拟 `firmware-zephyr/src/main.c` 的行为：
- 使用两条线程安全队列 `_a_to_m` 和 `_m_to_a` 模拟双向 CAN-FD 总线；
- **100Hz 节拍循环（`0.01s`）**：排空接收队列 → 检查 `(now_ns - _last_hb_ns) / 1e6 > 200ms` 看门狗 → 超时置 `SafetyVeto.HEARTBEAT_TIMEOUT` 并进入 `FsmState.SAFE_STOP`、速度清零 → 打包发送 `TlmChassisFast`（`0x201`）；
- **CRC 错误模拟**：收到损坏的 `CmdMotionHb` 帧时置位 `SafetyVeto.CRC_ERROR_BURST`；
- **`CLEAR_FAULT` 处理**：清零 `_veto_mask`、回到 `IDLE_LOCKED`、刷新 `_last_hb_ns` 并回发 `SysMgmtRsp`（`0x302`）。

### 3. 后端 B：`SocketCanTransport`（第 146–175 行，Linux / WSL2 Docker 内可跑）
当 `--transport socketcan --iface vcan0` 时启用：
- 直接使用 Python 标准库 `socket.AF_CAN` + `socket.SOCK_RAW`（不依赖 `python-can` 第三方库）；
- 通过 `setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)` 开启 CAN-FD 帧模式；
- 按 Linux 内核 `struct canfd_frame`（72 字节：`can_id` 4B + `len` 1B + `flags` 1B + 2B 对齐填充 + 64B `data`，对应 `CANFD_FRAME_FMT = '<IBB2x64s'`）进行底层收发。

---

## 三、`run_benchmark()` 三段式测试闭环与 SLO 门禁

`run_benchmark()`（第 201–304 行）按顺序执行 3 个阶段：

1. **阶段 1：稳态 100Hz 通信与 RTT 采样**（第 208–242 行）
   - 发送 `frames` 帧 `CmdMotionHb`（`req_state=ACTIVE`, `exec_mode=SCRIPT`, `vx_mm_s=400`），记录发送时间 `send_times[seq]`；
   - 接收 `TlmChassisFast`，当 `tlm.echo_cmd_seq == seq` 时计算 RTT（单位 ms）。
   - *为什么本地 Mock 跑出的 `rtt_p50_ms` 约 `9.9ms`？* 因为发送线程刚发出指令后，模拟器按 `10ms`（100Hz）固定节拍唤醒处理并返回遥测，因此 RTT 反映的是**一个控制周期的同步等待延迟**（真实带异步即时回传时可进一步压低）。
2. **阶段 2：200ms 看门狗失效演练**（第 244–255 行）
   - 停止发送任何心跳，计时等待最多 `0.5s`，捕捉 `fsm_state == SAFE_STOP` 且置位 `SafetyVeto.HEARTBEAT_TIMEOUT` 的第一帧遥测，记录 `watchdog_trip_ms`。
3. **阶段 3：`CLEAR_FAULT` 受控恢复**（第 257–273 行）
   - 发送 `SysMgmtReq(msg_type=CLEAR_FAULT)`，在 `0.3s` 内确认遥测恢复为 `fsm_state == IDLE_LOCKED` 且 `fault_bits == 0`。

### P0 硬性 SLO 门禁（第 279–290 行）
只要违反以下任一条，报告中 `slo_passed` 为 `false` 且进程返回退出码 `1`：
- `rtt_p99_ms <= 15.0`
- `drop_count <= max(2, int(frames * 0.02))`（丢包不超过 2% 或至少允许 2 帧边界余量）
- `watchdog_tripped == true` 且 `watchdog_trip_ms <= 280.0`
- `fault_cleared == true`

---

## 四、设计权衡（Design Trade-offs）

### Trade-off 1：`CanTransport` 抽象双后端（`Mock` + `SocketCAN`）vs 只做 Linux `vcan0`
- **备选方案**：只在 Linux/Docker 里写死 `SocketCAN` 压测脚本。
- **为何做双后端抽象**：利用 `typing.Protocol` 把总线收发抽象成 `CanTransport`，让 Windows 本地 `Mock` 和 Linux `vcan0` / 真机 `can0` **跑同一套 `run_benchmark()` 评测与 SLO 门禁代码**。既避免了本机未装 WSL2/Docker 时完全无法推进的死锁，又防止测试逻辑在两套脚本里分叉。
- **付出代价**：需要人工和单测共同维护 `MockMCoreSimulator` 与真实 C 固件 `main.c` 行为一致（例如前面修 `CLEAR_FAULT` 时发现 `main.c` 漏发 `SYS_MGMT_RSP` 而 Mock 端有发，就是双端同步的典型注意项）。
- **何时推翻**：Mode B 与 P1 实板完全就绪后，日常高频回归可主跑真机/仿真容器，`Mock` 退居纯无环境 CI 快速校验。

### Trade-off 2：原生 `socket.AF_CAN` + `<IBB2x64s` 72B 帧 vs 引入 `python-can` 第三方库
- **备选方案**：`pip install python-can` 调用高层 CAN 封装库。
- **为何用标准库 `socket.AF_CAN`**：严格守住 P0 零第三方依赖铁律，减少 Docker 构建与版本冲突；同时直接用 `struct` 打包 Linux 内核 `struct canfd_frame`（`CANFD_FRAME_FMT = '<IBB2x64s'`）能帮你建立对底层 SocketCAN 帧结构与 `CAN_RAW_FD_FRAMES` 选项的直观体感。
- **付出代价**：`SocketCanTransport` 强绑定 Linux 内核，在 Windows 上运行会抛出 `RuntimeError`；若未来想在 Windows 直插商用 USB-CAN 盒，需要再新增一个 `CanTransport` 实现类。

### Trade-off 3：基于 `echo_cmd_seq` 测应用层 RTT vs 双端时间戳相减测单向延迟
- **备选方案**：用 `CMD_MOTION_HB.a_ts_ms` 和 `TLM_CHASSIS_FAST.m_ts_ms` 直接相减算单向传输耗时。
- **为何选 `echo_cmd_seq` 测往返 RTT**：A 核与 M 核时钟源独立（晶振存在温漂且未跑硬件 PTP 对时），直接把两个核的时间戳相减会得出荒谬的负数或飘移数值。让 M 核把最后收到的指令序号 `echo_cmd_seq` 原样带回，A 核用自己同一时钟 `perf_counter()` 算往返 RTT，**完全不受跨核时钟不同步影响**。
- **付出代价**：① RTT 中包含了 M 核 `10ms` 控制周期等待时间，不能直接等价于总线物理传输延迟；② 无法单独拆分出“A→M”与“M→A”谁占大头（真机拆解单向延迟时需靠 P1 清单里的 USB 逻辑分析仪抓总线与 GPIO 翻转）。

### Trade-off 4：P0 沙盒宽松门禁（`p99 <= 15ms`, `drop <= 2%`, `watchdog <= 280ms`）vs 一步到位真机硬门禁
- **备选方案**：P0 就把门禁卡死在 `p99 <= 5.0ms`、`drop_count == 0`。
- **为何 P0 适度放宽**：Python 线程跑在非实时的 Windows 宿主机上，`time.sleep(0.01)` 本身受 Windows 系统时钟粒度（通常 1ms–15ms）与后台进程抢占影响。P0 门禁旨在验证“协议闭环不丢包、看门狗必触发、故障可恢复”，避免因 OS 调度抖动造成毫无意义的假红灯。
- **何时收紧**：进入 P3 `RDK X5` 容器绑核 + 真实 `STM32H723`（`NUCLEO-H723ZG`）硬件后，严格收紧至 `architecture.md` 规定的 `ctrl_rtt_p99_ms <= 5.0`、`can_drop_cnt == 0`、`mcu_min_stack_bytes >= 512`。

---

## 五、运行命令与后续 P4 演进方向

### 当前可执行命令
```powershell
# Mode A：Windows 本地纯 Python 仿真压测
python -B harness/bench_ipc.py --transport mock --frames 100 --rate-hz 100

# Mode B：Linux / WSL2 容器内对真实 vcan0 压测
python3 harness/bench_ipc.py --transport socketcan --iface vcan0 --frames 300 --rate-hz 100
```

### 后续 P4 扩展（当前尚未实现）
- 尚未实现面向 Tuning / RCA Agent 的 4 个原子工具接口（`apply_profile`、`run_workload`、`collect_metrics`、`evaluate_slo`）；
- 尚未接入 MCAP 回放激励、`Stress-Lab` 容器绑核/DVFS 调控以及 LLM 自动调优循环。
