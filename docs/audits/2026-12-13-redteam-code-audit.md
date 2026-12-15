# `omni-edge-infra` 全仓大厂 OS/RTOS Leader 级红队深度审计报告

> **审计日期**：2026-12-13  
> **审计范围**：全仓只读静态审查（`firmware-zephyr/`、`edge-ros2/omni_gateway/`、`ops-agent/`、`harness/`、`docker/`、`tools/`、`tests/`、`infra-platform/`、`docs/contracts/protocol.json`）。  
> **审计铁律**：贯彻 **注释反催眠原则（Anti-Hypnosis）** —— 一切源码注释与文档声明均视为不可信假设，逐行核验实际执行代码、并发锁点、边界输入与系统调用行为；**本轮仅产出审计报告，严禁改动冻结域源码**。

---

## 一、全局风险热力总览（Executive Summary）

全仓基座骨架清晰（单一契约代码生成、`Zbus` 解耦、租约+Fencing Token、不可变快照、原子重命名黑匣子、AST 隔离扫描），但在**高并发边界、极端物理故障与真机上电（`M1.2` / `M2`）前夕**，红队三路并行审查共捕获 **11 项 `P0` 级高危隐患、21 项 `P1` 级缺陷、若干 `P2` 级硬化点，以及 19 处 `STALE_COMMENT`（注释与真实代码不符）**。

### 最值得优先修复的 Top 6 致命隐患（`M1.2` / `M2` 上机前必清）
1. **[P0] M7 看门狗可被 `rx_uptime_ms == 0` 永久绕过 & 线程先于 CAN 初始化启动**（`firmware-zephyr/src/main.c:33,158,268-319`）：若首帧 `ACTIVE` 心跳在开机第 `0ms` 内到达后 A 核即死，看门狗永久失效；`delay=0` 导致控制线程在 `can_start()` 完成前就开始发帧。
2. **[P0] `Zbus` 读超时未初始化栈变量 + `chan_safety_state` 非原子读-改-写（RMW）竞态**（`firmware-zephyr/src/main.c:145-150,172`）：一旦 `zbus_chan_read` 返回超时，`cmd`/`safety` 栈垃圾将直接通过 `0x201` 发出并覆写安全状态。
3. **[P0] `MotionArbiter.acquire_lease` 同模式重入破坏 Fencing 令牌独占性**（`edge-ros2/omni_gateway/arbiter.py:140-150`）：第 2 个同模式调用方（如两个 `SCRIPT` 或两个 `MANUAL` 会话）直接拿到与第 1 个调用方完全相同的 `lease_id`，彻底击穿防穿透语义。
4. **[P0] `TriggeredBlackboxRecorder._writer_loop` 无异常捕获，单次写错即死锁 `flush_pending()/close()`**（`ops-agent/ops_agent/blackbox_recorder.py:300-308,320`）：磁盘满（`ENOSPC`）或不可序列化 `meta` 直接杀死唯一后台写盘线程，随后主进程调 `close()` 永久挂死。
5. **[P0] `docker-compose.rdkx5.yml` 漏配 `IPC_LOCK` 与 `ulimits.memlock` 且三容器共用 `network_mode: host`**（`docker/docker-compose.rdkx5.yml:15-18,33,49`）：容器内 `mlockall()` 会报 `EPERM/ENOMEM` 失效；且任意容器进程均可直接开 `AF_CAN` 原始套接字往 `can0` 注入伪造 `0x101`/`0x301` 帧绕过网关。
6. **[P0] `check_all.py` 静态隔离门禁存在相对导入、`importlib`、漏网模块名及直接文件 IO 四条绕过盲区**（`tools/check_all.py:20-26,92-94,102-151`）：例如 `blackbox_recorder` 根本不在黑名单中，`from ..ops_agent import blackbox_recorder` 或 `open(..., "w")` 均会返回 `[PASS]`。

---

## 二、Domain A 审计：Zephyr 固件与 C 仿真器 (`firmware-zephyr/` & `harness/sim_mcore_canfd.c`)

### 2.1 `P0` 级发现（直接危害物理安全）

| 编号 | 位置 | 实际行为与故障场景 | 修复设计建议 |
| :--- | :--- | :--- | :--- |
| **FW-P0-1** | `firmware-zephyr/src/main.c:33,158,229` | 用 `rx_uptime_ms == 0` 表示“尚未收到首帧”。若首帧合法 `0x101 (ACTIVE, vx!=0)` 恰好在开机 `k_uptime_get() == 0`（第 0ms 内）到达且随后 A 核立刻死亡，`cmd.rx_uptime_ms` 仍为 `0`，158 行条件 `cmd.rx_uptime_ms > 0` 永久为假，状态机切入 `ACTIVE` 但 **200ms 看门狗永久失效**。 | 在 `struct zbus_motion_cmd` 中增加显式 `bool hb_seen;`（初始化 `false`，收到合法 `0x101` 或 `CLEAR_FAULT` 置 `true`），看门狗判断改用 `cmd.hb_seen`。 |
| **FW-P0-2** | `firmware-zephyr/src/main.c:268-319` | `K_THREAD_DEFINE` 启动延时为 `0`，`ctrl_tid`（prio 2）与 `bus_tid`（prio 3）在 `main()` 执行 `gpio_pin_configure_dt`/`can_set_mode`/`can_start` 期间只要阻塞或打日志就可能被抢占调度并直接调用 `can_send()`；且若 `device_is_ready(can_dev)` 返回 false，`main()` 退出但 `ctrl_tid` 仍永远每 10ms 调 `can_send()`。 | 将 `K_THREAD_DEFINE` 延时设为 `K_FOREVER`，仅当 `device_is_ready`、`can_set_mode`、`can_start`、`can_add_rx_filter_msgq` 全部返回 `0` 后再调用 `k_thread_start()`；失败则点亮红灯并锁死。 |
| **FW-P0-3** | `firmware-zephyr/src/main.c:145-150,172,246-259` | ① `cmd` 与 `safety` 声明在栈上未清零，强转忽略 `zbus_chan_read(..., K_MSEC(2))` 返回值——一旦超时未读出，**未初始化的栈垃圾**将作为权威 `fsm_state/veto_mask` 发布到总线；② `ctrl_thread_fn` 对 `chan_safety_state` 做“150行读 → 修改 → 172行写”非原子操作，未来任意高优故障插件或 `Thread_Bus` 的修改都会被 `ctrl_thread_fn` 静默覆盖。 | `cmd = {0}`、`safety = {.fsm_state = OMNI_FSM_STATE_SAFE_STOP}` 显式初始化；检查 `zbus_chan_read` 返回值（失败直接进 `SAFE_STOP`）；将 `chan_safety_state` 写入收口至单一裁决者或用 `k_mutex`（支持 PI）保护 RMW。 |

### 2.2 `P1` / `P2` 级发现

- **FW-P1-1 (`main.c:239-262`) `CLEAR_FAULT` 无条件清空所有 `veto_mask` 且忽略其他 `0x301` 指令**：远程一条 `CLEAR_FAULT` 会把硬件 `ESTOP_HW`/`OVERCURRENT`/`TIPOVER` 一并抹除，允许在硬件故障未消除时重回 `ACTIVE`；且 `req.payload_len` 未与 `48` 校验，未处理的 `msg_type`（`CAPABILITY_QUERY`/`PRE_SHUTDOWN`/`OTA_*`）均无 `0x302` 应答。
  - *修复*：仅允许清除软件可恢复位（`HEARTBEAT_TIMEOUT | CRC_ERROR_BURST`），先复核硬件脚正常；校验 `payload_len <= sizeof(req.payload)`，未知指令回发非零 `status` 的 `0x302`。
- **FW-P1-2 (`main.c:215-216,234-235`) 未校验 `rx_frame.flags`**：未排除 `CAN_FRAME_RTR`（带 DLC 但载荷 0 字节）或非 FD 帧（`!(flags & CAN_FRAME_FDF)`），可能读取未初始化 `rx_frame.data`。
  - *修复*：强制检查 `(rx_frame.flags & (CAN_FRAME_FDF | CAN_FRAME_RTR | CAN_FRAME_IDE)) == CAN_FRAME_FDF`。
- **FW-P1-3 (`main.c:129`) `send_mgmt_rsp()` 使用 `K_NO_WAIT` 并丢弃返回值**：STM32H7 FDCAN 仅有 3 个 TX FIFO 槽位，总线冲突时 `0x302 CLEAR_FAULT` 应答会静默丢失，导致上位机状态不同步。
  - *修复*：`Thread_Bus` (prio 3) 调 `send_mgmt_rsp` 改用有限超时（如 `K_MSEC(10)`）并统计非零返回码。
- **FW-P1-4 (`main.c:144,158,194-197` & `sim_mcore_canfd.c:148-154,177`) 看门狗 `>` 200ms 越界与挂起后追帧风暴**：① `> 200` 在刚好 `200ms` 时不触发，拖到下一个 10ms 周期（`~210ms`）；② 若线程被调度器或 Flash 擦写卡顿 500ms，`next_tick += 10` 滞后 50 拍，随后 50 轮零休眠连续疯狂发 CAN 帧冲爆邮箱。
  - *修复*：判据改为 `>= OMNI_WATCHDOG_TIMEOUT_MS`；若 `next_tick` 落后超过 1 拍则重同步 `next_tick = now`。
- **FW-P1-5 (`prj.conf:12-14`) `THREAD_ANALYZER_AUTO` 跑在协作式 `sysworkq` + 缺硬件 IWDG**：Zephyr `sysworkq` 默认协作优先级（`< 0`）**不可被 `prio=2` 的 `ctrl_tid` 抢占**，每 10s 扫全线程栈并打日志会直接给 100Hz 闭环注入毫秒级毛刺；且缺 STM32 独立看门狗 IWDG 兜底。
  - *修复*：关闭 `CONFIG_THREAD_ANALYZER_AUTO`，改为低优先级遥测线程按需查询；M1.2 启用 `CONFIG_WATCHDOG=y`（IWDG）仅由健康完成的 `ctrl_tid` 喂狗。
- **FW-P1-6 (`prj.conf` & `nucleo_h723zg.overlay:55-78`) MCUboot / MPU / D-Cache 准备度缺口**：缺少 `CONFIG_HW_STACK_PROTECTION=y`（栈溢出后静默踩 `.bss`）；overlay 未用 `/delete-node/` 清理上游板级 `&flash0/partitions`（存在分区节点重叠风险），且未配 `scratch_partition`（需明确启用 `SWAP_USING_MOVE`）；OTA 写 Flash 后未配 `sys_cache_data_invd_range()` 防 D-Cache 读旧值。
- **SIM-P1-7 (`harness/sim_mcore_canfd.c:50,180,261,440`) `g_state_mtx` 锁内 `fprintf` 触发优先级反转**：`bus_rx_thread`（`SCHED_OTHER`）持 `g_state_mtx` 时执行 `fprintf(stderr, ...)`（含 glibc stdio 锁与 `write` 系统调用），且锁未设 `PTHREAD_PRIO_INHERIT`，在重压下会直接卡住 `SCHED_FIFO` 控制线程。
- **SIM-P1-8 (`harness/sim_mcore_canfd.c:236-244,329-332`) SocketCAN `CAN_SFF_MASK` 过滤漏放 EFF/RTR 帧**：未在 `can_mask` 纳入 `CAN_EFF_FLAG | CAN_RTR_FLAG`；且接收允许 `nbytes >= CAN_MTU (16B)` 并直接按 `canfd_frame` 读栈内存，存在越界读风险。
- **SIM-P1-9 (`harness/sim_mcore_canfd.c:109-122,135,213`) `send_canfd_frame` 无 `len <= 64` 校验与 `EINTR/ENOBUFS` 处理**；调用者强转 `(void)` 静默丢帧。
- **P2 级问题**：`main.c:66,221-224` 与 `sim_mcore_canfd.c:255-261` 对 `CRC_ERROR_BURST` 行为截然相反（永不置位 vs 单帧即急停）；`sim_mcore_canfd.c` 使用 `atoi` 且忽略 `pthread_attr_set*` / `sigaction` 返回值；`protocol.json` 未显式声明 `"endianness": "little"` 及 C 端编译期字节序保护。

---

## 三、Domain B 审计：实时网关、黑匣子与单测 (`edge-ros2/`, `ops-agent/`, `tests/`)

### 3.1 `P0` 级发现

| 编号 | 位置 | 实际行为与故障场景 | 修复设计建议 |
| :--- | :--- | :--- | :--- |
| **GW-P0-1** | `ops-agent/ops_agent/blackbox_recorder.py:300-308,176,226,320` | `_writer_loop()` 只有 `try...finally`，**没有 `except Exception:`**；`ingest()` 未校验 `topic/payload` 类型，`trigger()` 的 `dict(meta)` 为浅拷贝。任意一次磁盘 `ENOSPC`、不可序列化 `meta` 或错误入参会直接杀死唯一的后台写盘线程，随后 `flush_pending()`（`queue.join()`）与 `close()`（`put(None)` 无超时阻塞）**永久死锁**。 | 在 `_writer_loop()` 捕获 `Exception` 记录 `failed_dumps` 并保活线程；`ingest()` 严格校验 `bytes` 与 `str`，`trigger()` 深拷贝并预验 `meta` 可 JSON 序列化；`close()` 检查线程存活并用带超时/排空退出。 |
| **GW-P0-2** | `edge-ros2/omni_gateway/arbiter.py:140-150` | `acquire_lease(mode)` 当 `self._lease.owner == mode` 时直接返回 `ArbiterError.OK ("REACQUIRED")` **且沿用原 `lease_id`**：第二个独立的 `SCRIPT` 或 `MANUAL` 控制端能直接拿到第一个持有者的 `lease_id` 并混发控制指令，完全击穿 Fencing 互斥语义与 `force=False` 门禁。 | 严格拆分 `acquire_lease` 与 `renew_lease`：同模式 `acquire_lease` 在 `force=False` 时返回 `ERR_BUSY`；仅当 `force=True` 时递增 `self._next_lease_id` 废除旧令牌并清零残留速度。 |
| **GW-P0-3** | `edge-ros2/omni_gateway/gateway_core.py:101-184` | `RTGatewayCore.step()` 全程无网关级串行锁：线程 A 在 106 行检查完无 M 核故障、127 行拿到 `ACTIVE` 指令后，若 `on_mcore_telemetry()` 恰在此时收到 `SAFE_STOP` 或 `MANUAL` 释放租约，线程 A 仍会带着过期状态发出 `ACTIVE` 速度帧；且 `_tx_seq_id` 自增无锁，并发调用 `step()` 会产生重复序列号。 | 增加 `self._step_lock` 串行化 `_tx_seq_id` 自增、故障判定、`arbiter.resolve()` 与 `shield.filter_command()`；严格固定锁序 `_step_lock -> _tlm_lock`，且 `on_mcore_telemetry` 只持 `_tlm_lock`。 |

### 3.2 `P1` / `P2` 级发现

- **GW-P1-1 (`blackbox_recorder.py:112-118,277-296`) 落盘缺少 `os.fsync()` 断电持久化保障**：`_write_atomic_text` 仅调 `fp.flush()` 后就 `os.replace()`；在 Linux ext4 延迟分配下突发断电仍可能留下 0 字节文件或丢失目录项；且 `.omni_bb.jsonl` 先于 `.meta.json` 落盘，中途失败会留下孤儿数据文件，`tmp` 也未清理。
  - *修复*：落盘前执行 `os.fsync(fp.fileno())`，`os.replace` 后对父目录 fd 执行 `os.fsync()`；异常时清理 `.tmp`。
- **GW-P1-2 (`safety_shield.py:43,72,134-165`) `confidence` 字段被校验并存储，但在 `filter_command()` 中完全被忽略**：即便感知节点显式上报 `confidence=0.0`（如相机遮挡/无效深度），护栏依然放行 `800 mm/s` 全速运行。
  - *修复*：在 `ShieldConfig` 增加 `min_confidence` 阈值，低于阈值直接 Fail-Closed 锁零。
- **GW-P1-3 (`gateway_core.py:55,62,86-91`) `_last_tlm_rx_ms` 为死代码**：写入后从未被读取；M 核断电或 CAN 线物理断开后，只要此前报过 `ACTIVE`，A 核 `_is_mcore_fault_active()` 永久返回 `False`；且 `on_mcore_telemetry()` 未拒收时间戳倒流包。
- **GW-P1-4 (`arbiter.py:40` & `gateway_core.py:106-124`) `ERR_M_CORE_FAULT` 为未接通枚举**：M 核处于 `SAFE_STOP` 期间，`step()` 虽然撤销旧租约，但外部调用 `acquire_lease()` 仍能在两次 `step()` 间隙短暂拿锁成功。
- **GW-P1-5 (`arbiter.py:259`, `safety_shield.py:89`, `registry.py:53`, `blackbox_recorder.py:78`) 时间戳乱序倒流覆写新状态**：延迟线程带着较旧 `now_ms` 可将最新的“急停 0 速度”或“0.1m 贴脸障碍物”覆写回旧安全值；`RollingRingBuffer` 遇到单条未来异常时间戳跳变会一次性清空全部 30s 预触发缓冲。
- **GW-P1-6 (`blackbox_recorder.py:184-193,219`) 故障后总线静默导致黑匣子永不封口 + 重启文件名覆盖**：`trigger()` 后若总线完全断流再无 `ingest()`，`_active` 会永远卡在内存中不写盘；`inc_{now_ms}_{seq}` 重启清零，使用 `perf_counter` 启动后在同一时刻触发会直接 `os.replace` 覆盖旧事故文件。
- **GW-P1-7 (`gateway_core.py:103`, `arbiter.py:196`) `float`/`inf` 时间戳崩溃与 `bool` 绕过类型检查**：`RTGatewayCore.step(1000.0)` 在 `& 0xFFFFFFFF` 抛 `TypeError`；`lease_id=True` 在 Python 中等于 `1`，可绕过首个租约令牌检查。
- **GW-P1-8 (`safety_shield.py:28-34,149-155`) 全向标量 `min_dist_m` 未限制倒车/原地旋转 + `ShieldConfig` 未限制 `int16` 范围**。
- **P2 级问题**：`load_incident` 未校验 `incident_id` 存在路径穿越（`blackbox_recorder.py:121-125`）；`list_incidents()` 未零填充导致 `"inc_900_..."` 字典序排在 `"inc_1000_..."` 前面；`ServiceRegistry.update_service_health` 降级时不递增 `manifest_version`；`stop_dist_m` 边界标签为 `"OBSTACLE_SLOWDOWN"` 而非 `"OBSTACLE_STOP_FORWARD"`；单测中 `renew_lease()`、队列满背压、写盘 `OSError` 与同模式重入均完全未覆盖。

---

## 四、基础设施、工具链与 Domain C 审计 (`docker/`, `harness/`, `tools/`, `infra-platform/`)

### 4.1 `P0` 级发现

| 编号 | 位置 | 实际行为与故障场景 | 修复设计建议 |
| :--- | :--- | :--- | :--- |
| **INF-P0-1** | `docker/docker-compose.rdkx5.yml:15-18,33,49` | ① `rt-gateway` 只配了 `SYS_NICE`，**漏配 `IPC_LOCK` 与 `ulimits.memlock`**，容器内 `mlockall()` 将失败；② 三容器全部使用 `network_mode: host`，而在 Linux 上发 `AF_CAN` 原始帧**无需 `CAP_NET_ADMIN`**，导致 `ai-perception`/`ops-agent` 任意进程都能直接往 `can0` 发伪造 `0x101`/`0x301` 绕过网关！ | 给 `rt-gateway` 补 `IPC_LOCK` 与有界 `ulimits.memlock: 256m`；将 `ai-perception` 与 `ops-agent` 移入受控 Docker bridge 网络，阻断非网关容器的 `AF_CAN` 直连。 |
| **INF-P0-2** | `tools/check_all.py:20-26,92-94,102-151` | 静态门禁存在 4 条绕过路：① `_extract_imports` 遇到 `node.level > 0`（相对导入 `from ..ops_agent import blackbox_recorder`）直接跳过；② 未拦截 `importlib.import_module` / `__import__`；③ `FORBIDDEN_RT_GATEWAY_MODULES` 甚至漏写了真正在用的模块名 `blackbox_recorder`；④ 未拦截网关内直接调 `open(..., "w")`、`write_bytes`、`sqlite3`。 | 展开检查相对导入目标；拦截动态导入调用；补充 `blackbox_recorder` 并静态禁止 `omni_gateway` 内一切文件写入与 SQLite API。 |
| **INF-P0-3** | `harness/bench_ipc.py:199-215` & `tools/candecode.py:129-131` | ① `SocketCanTransport.recv()` 传 `timeout_s=0.0` 会把共享套接字设为非阻塞模式，随后 `send()` 未捕获 `BlockingIOError` / `ENOBUFS`；② 总线上任意节点发出一帧 **16B 经典 CAN 帧或错误帧**，`struct.unpack("<IBB2x64s", raw)` 直接抛 `struct.error` **崩溃**；③ `& 0x1FFFFFFF` 擦除 `CAN_ERR_FLAG`/`CAN_RTR_FLAG`。 | 用 `select` 替代反复修改 `settimeout`；`send()` 处理 `ENOBUFS/EAGAIN` 重试；`recv()` 按实际读取长度区分 16B/72B 并显式过滤错误帧/RTR 帧与校验 `length <= 64`。 |
| **INF-P0-4** | `harness/bench_ipc.py:255-292` | ① `TlmChassisFast.unpack()` 未包裹 `try/except ValueError`，单帧坏 CRC 直接崩掉基准测试；② `frames > 65535` 时 `seq_id` 超 `uint16` 溢出崩溃；③ 第 279 行要求 `echo_cmd_seq == seq`，迟到半拍的回显帧（在下一周期到达）被直接丢弃并**误判为丢包**。 | 捕获坏 CRC 记入 `crc_error_count`；`seq_id = seq & 0xFFFF`；匹配 `tlm.echo_cmd_seq in send_times` 即可，不用死锁当拍 `seq`。 |
| **INF-P0-5** | `harness/glassbox_harness.py:134-143` | `ExperimentLedger` 仅存内存，进程崩溃或容器重启后调参最优记录与历史全丢。 | 增加基于 `.tmp + os.replace` 的 JSON/JSONL 原子持久化与启动恢复。 |
| **INF-P0-6** | `infra-platform/backend/app.py:4,56,110-115` → `blackbox_recorder.py:121-125` | ① `/api/incidents/{incident_id}` 存在任意 `.meta.json`/`.omni_bb.jsonl` **路径穿越读取漏洞**；② 后端默认监听 `0.0.0.0:8080` 且所有高危控制接口（`POST /api/drive`、`/api/clear-fault`）无 Token 鉴权、无 CSRF/Origin 校验。 | 严格正则校验 `incident_id` + `is_relative_to()`；默认仅绑 `127.0.0.1` 或强制鉴权与 Origin 白名单。 |

### 4.2 `P1` / `P2` 级发现

- **INF-P1-1 (`docker/docker-compose.rdkx5.yml:8-55`)**：三容器均缺少 `pids_limit`（防线程/fork 泄漏打满宿主机 `pid_max`）与 `oom_score_adj`（全局内存吃紧时未给 `rt-gateway` 设 `-900` 保护）。
- **INF-P1-2 (`docker/docker-compose.sandbox.yml:13-23`, `Dockerfile.zephyr`, `Dockerfile.ros2`)**：基础镜像使用 `:latest` / 未锁 digest；`Dockerfile.zephyr` 启动后仅 `tail -f /dev/null` 并不编译启动 `native_sim`，导致沙盒 `compose up` 无法自动闭环。
- **INF-P1-3 (`docker/setup_vcan.sh:5-12`)**：若 `vcan0` 已处于 `UP` 且 `mtu 16`，直接 `ip link set dev vcan0 mtu 72` 会失败，需先 `down` 再改 MTU。
- **INF-P1-4 (`harness/glassbox_harness.py:31-46,98-108,189-215`)**：① `param_applied_echo` 传入空字典 `{}` 可直接跳过一致性检查，且完全漏检 `gateway_cpu_cores` 和 `ai_cpu_quota_pct`；② `NaN`/`inf` 指标可使 `nan < 0.5` 为 `False`，骗过 `run_sensitivity_probe` 报 `"OK"`，`0.0` 可锁死 `best_score`；③ `validate_profile` 未排除 `float`（如 `80.5`），`name` 未防 Markdown 表格注入。
- **INF-P1-5 (`harness/bench_ipc.py:243,283-324`)**：`percentile()` 用 `int()` 截断低估 P99；Stage 2 未设下限（若 Stage 1 已进 `SAFE_STOP` 会 ~1ms 假绿灯通过）；Stage 3 未验证是否真收到 `SysMgmtRsp (0x302)`。
- **INF-P1-6 (`tools/check_all.py:43-46,156,175`)**：`check_protocol_sync` 用 `read_text` 默认转换 `\r\n`，生成产物变为 CRLF 仍误报 PASS；`subprocess.run` 无超时保护。
- **INF-P1-7 (`tools/gen_protocol.py:40-49,237-258`)**：硬编码假设帧末字段必为 `uint16 crc16`，`pack()` 原地修改 `self.crc16` 非线程安全，未拦截 `bytes[0]`（C11 非法零长数组）与 `bit >= 32` 未定义行为。
- **INF-P1-8 (`infra-platform/backend/control_service.py:94-176,239-244`)**：`_run_loop()` 无 `try/except`，单帧坏遥测杀死 100Hz 线程；`tick_once()` 与 `simulate_perception_oom()` 之间存在 TOCTOU 竞态可将 OOM 状态覆盖回 `healthy=True`；`post_blackbox_trigger` 同步调 `flush_pending()` 会提前截断故障后 10s 续录窗口。

---

## 五、`STALE_COMMENT` 完整核销清单（注释反催眠审计）

> 按 `AGENTS.md` 规定，以下所有位置均发现**源码注释/文档声明与实际执行逻辑矛盾**，后续修复代码时应同步清理修正：

| # | 文件与行号 | 注释/文档声称 | 实际执行代码真相 |
| :--- | :--- | :--- | :--- |
| 1 | `firmware-zephyr/src/main.c:7, 65` | 称 `can_rx_msgq` 为“无锁环形队列” | `CAN_MSGQ_DEFINE` 底层是 Zephyr `k_msgq`，内部使用 `k_spin_lock` 关中断自旋锁保护，并非无锁结构 |
| 2 | `firmware-zephyr/src/main.c:35` | 注释枚举值为 `NONE / SCRIPT / VLA / MANUAL_OVERRIDE` | 契约 `protocol.json:22` 与 `omni_proto.h:26` 定义的是 `OMNI_EXEC_MODE_MANUAL = 1`，不存在 `MANUAL_OVERRIDE` |
| 3 | `firmware-zephyr/src/main.c:91` vs `omni_proto.h:84-85` | 头文件定义为底盘实测速度；`main.c:91` 注释称为“回显目标速度” | P0 尚无编码器闭环，实际仅在 `ACTIVE` 时原样回显上位机目标指令 |
| 4 | `firmware-zephyr/src/main.c:217` | 声称先 `memcpy` 到栈对齐结构体防 M7 非对齐总线异常 | `omni_cmd_motion_hb_t` 带有 `__attribute__((packed))`，栈上对齐度仍是 `1` 字节；安全靠的是 `packed` 强制编译器生成拆字节指令，而非栈对齐 |
| 5 | `firmware-zephyr/prj.conf:10` | 注释指标名写为 `mcu_min_stack_bytes` | 契约 `protocol.json:104` 与 `omni_proto.h:102` 实际字段名为 `min_stack_free` |
| 6 | `harness/sim_mcore_canfd.c:169` | 声称“绝对禁止在持锁期间做系统调用写 socket” | 虽未写 CAN socket，但第 `180`、`261` 行在持有 `g_state_mtx` 期间调用了 `fprintf(stderr, ...)` 系统调用 |
| 7 | `harness/sim_mcore_canfd.c:327` | 声称过滤“只接收 `0x101` 与 `0x301`” | `CAN_SFF_MASK` 未包含 `CAN_EFF_FLAG`/`CAN_RTR_FLAG`，会放行低 11 位匹配的 29 位扩展帧与 RTR 帧 |
| 8 | `harness/sim_mcore_canfd.c:434` | `pthread_create(ctrl)` 失败固定提示缺 `sudo/CAP_SYS_NICE` | 若因 `--cpu` 越界或 `--sched-fifo` 参数非法返回 `EINVAL`，提示信息误导排障 |
| 9 | `edge-ros2/omni_gateway/arbiter.py:126, 142` | 称“同级并发碰撞立即返回 `ERR_BUSY`” | 实际第 141-149 行对同模式请求始终复用同一 `lease_id` 并顺延 TTL，同级碰撞永不返回 `ERR_BUSY` |
| 10 | `edge-ros2/omni_gateway/arbiter.py:40` | 定义 `ERR_M_CORE_FAULT = 6` | 全仓没有任何代码返回或消费该枚举值 |
| 11 | `ops-agent/ops_agent/blackbox_recorder.py:6` | 声称受 `max_memory_bytes`（64MB）硬上限保护绝不 OOM | 仅 `_ring` 和单次 `post_frames` 各限 64MB；`max_pending_dumps=4` + JSONL hex 2x 膨胀在极端情况下峰值可达配额数倍 |
| 12 | `ops-agent/ops_agent/blackbox_recorder.py:8, 113` | 声称落盘“避免断电产生半残索引” | 仅调 `fp.flush()`，未调用 `os.fsync(fd)` 与目录 `fsync`，ext4 断电不具备崩溃一致性 |
| 13 | `ops-agent/ops_agent/blackbox_recorder.py:254` | 声称“按事故时间倒序列出” | 文件名未零填充 `now_ms`，纯字典序排序会把 `inc_900` 排在 `inc_1000` 前 |
| 14 | `ops-agent/ops_agent/blackbox_recorder.py:311` | 声称 `close()` 会“封口并刷盘 -> 发送哨兵退出” | 实际未调 `flush_pending()`，队列满时直接丢弃 `_active` 且 `put(None)` 可能永久卡死 |
| 15 | `edge-ros2/omni_gateway/gateway_core.py:55, 62` | 记录 `_last_tlm_rx_ms` 用于遥测时效跟踪 | 写死变量从未被任何分支读取 |
| 16 | `edge-ros2/omni_gateway/safety_shield.py:43, 72` | 校验并记录 `confidence` 置信度 | `filter_command()` 全程未读 `obs.confidence` |
| 17 | `docker/docker-compose.rdkx5.yml:18` | 注释称 `SYS_NICE` 允许 `SCHED_FIFO` 与 `mlockall` | Linux 中 `mlockall` 超限需要 `IPC_LOCK` 与 `ulimits.memlock`，`SYS_NICE` 不授权锁内存 |
| 18 | `docker/docker-compose.rdkx5.yml:45` | 注释称 `cpu_shares: 256` 防止突发写盘抢占实时核 | `ops-agent` 与 `rt-gateway` 处于不同 `cpuset`，`cpu_shares` 跨核无效且完全不管磁盘 I/O 带宽 |
| 19 | `tools/candecode.py:90` | 用底盘控制 `FsmState` 解码 `TlmPowerHealth.pwr_state` | 契约定义 `pwr_state` 为电源管理子状态，而非底盘运动状态机；同源 `harness/bench_ipc.py:54` 声称“行为与 `main.c` 对齐”也存在 CRC 急停与无界队列分歧 |

---

## 六、分批修复排期建议（待 M1.2 动手时逐个纵切）

1. **Batch A（M1.2 上电联调前必须修复 — 安全底线）**：
   - 修复 `main.c` 中 `FW-P0-1 / FW-P0-2 / FW-P0-3 / FW-P1-1 / FW-P1-2 / FW-P1-5`（`hb_seen` 标志、`K_FOREVER` 延后启动线程、`Zbus` 错误检查与锁保护、`rx_frame.flags` 过滤、`CLEAR_FAULT` 分级清理、关掉协作态 `THREAD_ANALYZER_AUTO`）。
   - 修复 `bench_ipc.py` / `candecode.py` 收到 16B CAN 帧必崩溃的漏洞（`INF-P0-3 / INF-P0-4`），避免真实总线上出现一条经典 CAN 或错误帧就炸掉测试脚本。
2. **Batch B（M2 容器上线前必须修复 — 隔离与不死锁）**：
   - 修复 `docker-compose.rdkx5.yml` 的 `IPC_LOCK + memlock`、`network_mode: host` 收敛与 `pids_limit / oom_score_adj`（`INF-P0-1 / INF-P1-1`）；
   - 修复 `blackbox_recorder.py` 后台线程异常保活 + `os.fsync()`（`GW-P0-1 / GW-P1-1`）；
   - 修复 `arbiter.py` 同模式 `acquire_lease` 令牌复用与 `gateway_core.py` 步进锁（`GW-P0-2 / GW-P0-3`）并补齐 `safety_shield.py` 的 `confidence` 门限（`GW-P1-2`）。
3. **Batch C（工具链与门禁硬化）**：
   - 补齐 `check_all.py` 的相对导入/动态导入/`open("w")` 拦截（`INF-P0-2`）与 `glassbox_harness.py` 的持久化与 `NaN` 校验（`INF-P0-5 / INF-P1-4`）。
