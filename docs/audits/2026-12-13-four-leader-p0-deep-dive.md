# `omni-edge-infra` 四视角大厂 Leader 联合深度审校与 P0 根因工程拆解报告

> **审校日期**：2026-12-13  
> **审校基准**：严格对照 `docs/audits/2026-12-13-redteam-code-audit.md`、各模块冻结源码及真机 Profiling 基线逐行核验（**只读审校与修复设计，未修改任何冻结目录源码**）。  
> **审校铁律**：贯彻 **注释反催眠原则（Anti-Hypnosis）** —— 一切源码注释与历史文档声称均视作待证伪假设，只认实际代码控制流、并发锁序、内存模型与系统调用语义。

---

## 一、四路大厂 Leader 联合总览（Executive Matrix）

| 审校视角 | 聚焦域与核心职责 | 捕获的核心致命风险 | 对历史基线/文档的纠偏结论 |
| :--- | :--- | :--- | :--- |
| **Leader 1：OS / Linux RT 内核** | `RDK X5 (Linux 6.1.83 SMP PREEMPT)`、`SCHED_FIFO`、`mlockall`、`cgroups`、`SocketCAN` | `INF-P0-1`、`INF-P0-3`、`SIM-P1-7/8`、`GW-P0-1` 磁盘同步语义 | 1. 纠偏 `CAP_IPC_LOCK` 语义：Linux `mm/mlock.c` 中 `CAP_IPC_LOCK` 会**直接绕过 `RLIMIT_MEMLOCK`**，单纯加 `IPC_LOCK` 而不限制 `mem_limit` 可锁死宿主机物理 RAM；<br>2. 补充 `CONFIG_RT_GROUP_SCHED` 隐患：开启该项时容器未分 RT 配额会导致 `SCHED_FIFO` 报 `EPERM`；<br>3. `sim_mcore_canfd.c:440` `bus_rx_thread` 运行在 `SCHED_OTHER` 下会在重压时触发假看门狗跳闸 |
| **Leader 2：Zephyr / Cortex-M7 底层** | `firmware-zephyr/src/main.c`、`nucleo_h723zg.overlay`、`prj.conf`、`MCUboot`、L1 D-Cache | `FW-P0-1`、`FW-P0-2`、`FW-P0-3`、时钟节拍与 CAN 控制器时序 | 1. 纠偏 `ADR-0003:16` / `case-02:133`：**`MCUboot swap-move` 在 384KB `slot0/slot1` 下需腾挪 1 个 128KB 物理扇区，真实可用镜像上限为 `~252KB`（`256KB - trailer`），而非 `~380KB`！**<br>2. 新增捕获 `main.c:297 vs 315` `can_start()` 早于 `can_add_rx_filter_msgq()` 丢首帧；`DLC=15` / 非 FDF 帧越界读栈；`main.c:194-196` `k_msleep()` 相对睡眠锯齿抖动 |
| **Leader 3：机器人中间件 / 功能安全** | `edge-ros2/omni_gateway/`、`ops-agent/`、`tools/check_all.py`、`harness/`、`infra-platform/` | `GW-P0-1/2/3`、`INF-P0-2/4/5/6`、`FastDDS SHM` 跨容器 | 1. `docker-compose.rdkx5.yml` 各容器独立 `/dev/shm` + `network_mode: host` 会引发 **FastDDS SHM 跨命名空间通信静默失败/ENOENT**；<br>2. `blackbox_recorder.py:264-280` JSONL 全量字符串化造成 **4x~8x 峰值内存膨胀**（64MB 环可瞬时膨胀至 256~512MB）；<br>3. `check_all.py` 存在 4 条 AST 静态扫描绕过盲区 |
| **Leader 4：端侧 AI / BPU 部署** | `model-lab/deploy_rdkx5/*.yaml`、`rtc_chunk_scheduler.py`、`bpu_readiness_analyzer.py` | 端侧量化失真、零拷贝不兼容、异步动作块错位与算力误估 | 1. `encoder_bayese.yaml` (`preprocess_on: False`) 与 `tiny_actor_bayese.yaml` (`preprocess_on: True`) 共用 `./calib_images_112` 必有一方触发**二次 `/255` 或未归一化失真**；<br>2. Track 5 `4ch RGB-D` 与 BPU 硬件 `nv12` 零拷贝不兼容；<br>3. `rtc_chunk_scheduler.py:115` 存在冻结前缀游标偏移错位缺陷；<br>4. `bpu_readiness_analyzer.py` 对 Track 1 CEM 存在 **384x** 算力低估，且 Track 3 `EdgeACTWithFLARE` 被错误建模为含 `MHA` |

---

## 二、红队 12 项 `P0` 缺陷逐一深度拆解（源码核验 + 复现 + 补丁设计 + Trade-off）

> 约定：本节所有补丁设计稿均面向后续“用户拍板后纵切实施”，当前阶段严禁写入冻结目录。

---

### 1. `[FW-P0-1]` `rx_uptime_ms == 0` 哨兵碰撞导致 200ms 看门狗永久失效

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`firmware-zephyr/src/main.c:33`、`main.c:51`、`main.c:158`、`main.c:229`。
  - **注释核验**：`main.c:33` 注释声称“`0` 表示上电后尚未收到首帧”，`main.c:155` 注释声称“只要已经开始接收上位机心跳（`rx_uptime_ms > 0`）且距上次合法喂狗超过 200ms”。
  - **实际执行真相**：`k_uptime_get()` 返回自系统启动以来的毫秒数（`int64_t`）。在 `0.000ms ~ 0.999ms` 窗口内（第 `0` 个 SysTick 周期），`k_uptime_get()` 精确返回 `0`。若 A 核恰好在该窗口内发来首帧合法 `0x101 (req_state=ACTIVE, vx=500)` 并随后立刻断电/宕机，`bus_thread_fn`（`main.c:229`）写入 `cmd.rx_uptime_ms = 0`；此后 `ctrl_thread_fn` 在 `main.c:158` 评估 `cmd.rx_uptime_ms > 0` 恒为 `false`，在 `main.c:164-168` 将 `safety.fsm_state` 置为 `ACTIVE`，且 `m_tx_seq` 持续回传 `ACTIVE` + `vx_act_mm_s = 500`——**200ms 硬看门狗被永久绕过，小车失控永不急停**。
- **② 最小复现测试方案**
  - **C11 独立复现桩**：`experiments/p0_repro/repro_fw_p0_c.c` 中的 `test_repro_fw_p0_1()`。设置 `g_stub_uptime_ms = 0`，注入 `req_state=ACTIVE, vx=500`，随后推进时间至 `g_stub_uptime_ms = 5000`，验证 `buggy_fw_p0_1_step()` 输出仍为 `OMNI_FSM_STATE_ACTIVE` 且 `veto_mask == 0`。
  - **Python 回归映射**：在 `tests/test_p0_reproductions.py` 中对 `MockMCoreSimulator`（`harness/bench_ipc.py:67,95` 使用 `_last_hb_ns == 0` 同类哨兵）注入 `perf_counter_ns() == 0` 桩，验证看门狗绕过复现及修复后在 `>= 200ms` 稳定跳入 `SAFE_STOP`。
- **③ 零副作用修复方案设计稿**
  ```c
  // firmware-zephyr/src/main.c (补丁设计稿)
  struct zbus_motion_cmd {
      int16_t vx_mm_s;
      int16_t wz_mrad_s;
      uint16_t last_seq;
      int64_t rx_uptime_ms;
      bool hb_seen;       /* 显式布尔哨兵，不再复用时间戳 0 值 */
      uint8_t req_state;
      uint8_t exec_mode;
  };
  // ZBUS_MSG_INIT(..., .rx_uptime_ms = 0, .hb_seen = false, ...)
  // bus_thread_fn 收到合法 0x101 (main.c:229) 或 CLEAR_FAULT (main.c:252) 时置 .hb_seen = true;
  // ctrl_thread_fn (main.c:158) 改为:
  if (cmd.hb_seen && (now - cmd.rx_uptime_ms) >= OMNI_WATCHDOG_TIMEOUT_MS) { ... }
  ```
  - 注：同步将 `>` 修正为 `>=`（顺手消除 `FW-P1-4` 刚好 `200ms` 时多拖 10ms 到 `210ms` 才触发的边界偏移）。
- **④ Design Trade-offs**
  - **备选方案**：将 `rx_uptime_ms` 初始化为 `-1` 魔数，判断 `cmd.rx_uptime_ms >= 0`。
  - **为何选显式 `bool hb_seen`**：彻底解耦“状态标志”与“时间数值域”，未来即使把时间戳改为无符号 `uint32_t` 或相对零点也不会重蹈哨兵值碰撞；且可在 `CLEAR_FAULT` 等多分支中显式审计状态流转。
  - **付出代价**：`struct zbus_motion_cmd` 在内存对齐后增加 `1~4` 字节内部 RAM（不影响 CAN 线帧格式 `omni_proto.h`）。
  - **推翻条件**：若系统改为“上电 0ms 起无论 A 核是否启动都必须收心跳”（即取消首帧等待宽容期），则无需 `hb_seen`，直接无条件检查 `now >= OMNI_WATCHDOG_TIMEOUT_MS`，但这会导致单板独立上电必进 `SAFE_STOP`。

---

### 2. `[FW-P0-2]` `K_THREAD_DEFINE(delay=0)` 抢跑 & CAN 就绪失败后幽灵发帧

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`firmware-zephyr/src/main.c:268-324`（`delay=0` 在 `268-269`，`device_is_ready` 返回 `-1` 在 `287-290`，`can_set_mode/can_start` 在 `293-300`，`can_add_rx_filter_msgq` 在 `315-316`）。
  - **实际执行真相**：`K_THREAD_DEFINE(..., 2, 0, 0)` 与 `(..., 3, 0, 0)` 使 `ctrl_tid`（prio 2）与 `bus_tid`（prio 3）在内核调度器启动时即处于 `READY` 态；而 Zephyr 的 `main()` 线程默认优先级为 `0`（或高优先级配置下若 `main()` 在 `LOG_ERR`、SPI/GPIO 驱动或 `can_set_mode` 期间让出 CPU），`ctrl_tid` 立刻抢占并在 `can_start()` 尚未执行时调用 `can_send()`；更严重的是，若 `device_is_ready(can_dev)` 返回 `false`，`main()` 在 `289` 行直接 `return -1` 退出，但 `ctrl_tid` 作为独立静态线程**依然以 100Hz 永久调用 `can_send()` 对未就绪设备句柄写寄存器**！
- **② 最小复现测试方案**
  - **C11 独立复现桩**：`experiments/p0_repro/repro_fw_p0_c.c` 中的 `test_repro_fw_p0_2()`，分别模拟 `!can.device_ready` 时发生 `3` 次幽灵 `can_send()` 与初始化抢占时发生 `1` 次 `can_start()` 前发送。
  - **Zephyr / Python 回归映射**：在 `tests/test_p0_reproductions.py` 解析 `firmware-zephyr/src/main.c`（或运行 `native_sim` 注入坏设备树桩），验证启动延时不为 `0` 且初始化失败分支禁止拉起控制线程。
- **③ 零副作用修复方案设计稿**
  ```c
  // firmware-zephyr/src/main.c (补丁设计稿)
  K_THREAD_DEFINE(ctrl_tid, 2048, ctrl_thread_fn, NULL, NULL, NULL, 2, 0, K_FOREVER);
  K_THREAD_DEFINE(bus_tid,  2048, bus_thread_fn,  NULL, NULL, NULL, 3, 0, K_FOREVER);

  // main() 严格门禁序：
  // 1. device_is_ready(can_dev) -> 失败则点亮 fault_led_red 并直接 return -ENODEV（不 start 线程）；
  // 2. can_set_mode(can_dev, CAN_MODE_FD) -> 非 0 亮红灯报错返回；
  // 3. can_add_rx_filter_msgq(...) -> 先挂载滤波器（修复 main.c:297 vs 315 丢首帧！）；
  // 4. can_start(can_dev) -> 非 0 亮红灯报错返回；
  // 5. 全部返回 0 后：k_thread_start(bus_tid); k_thread_start(ctrl_tid);
  ```
- **④ Design Trade-offs**
  - **备选方案**：在 `ctrl_thread_fn` / `bus_thread_fn` 顶部加全局 `atomic_bool g_can_ready` 轮询或信号量 `k_sem_take(&g_init_sem, K_FOREVER)`。
  - **为何选 `K_FOREVER` + `k_thread_start()`**：这是 Zephyr 原生零额外同步对象开销的静态延迟启动机制；当外设初始化失败时，工作线程从未进入调度队列，彻底杜绝僵尸线程空转或访问未就绪硬件句柄。
  - **付出代价**：若 `main()` 在 `can_start()` 前自身死锁，工作线程不会被拉起（因此必须配合硬件独立看门狗 IWDG 兜底系统复位）。
  - **推翻条件**：若后续 M7 需要独立本地传感器安全监测线程（如过流/急停引脚监控）在无 CAN 时也要运行并点亮故障灯，则应仅对 `bus_tid`/`ctrl_tid` 依赖 CAN 的部分延后，或将独立硬件安全监测拆为单独的高优先级线程。

---

### 3. `[FW-P0-3]` `Zbus` 读超时未初始化栈变量 + `chan_safety_state` 非原子 RMW 竞态

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`firmware-zephyr/src/main.c:145-150`、`main.c:172`、`main.c:246-259`。
  - **实际执行真相**：
    1. `main.c:145-146` 声明 `struct zbus_motion_cmd cmd;` 和 `struct zbus_safety_state safety;` 均**未初始化**；`149-150` 行用 `(void)zbus_chan_read(..., K_MSEC(2))` 强转丢弃返回值。当 `bus_thread_fn` 或其他观察者偶发持有通道信号量超过 2ms 导致 `zbus_chan_read` 返回 `-EAGAIN` 时，`cmd` 与 `safety` 保持栈上残留字节，紧接着在 `166-172` 行被当作真实状态发布到 `chan_safety_state` 并通过 `0x201` 发出！
    2. `ctrl_thread_fn` 在 `150` 行读 `chan_safety_state` → `158-169` 行修改 → `172` 行写回，构成典型的**无事务锁保护的非原子读-改-写（RMW）**；任何高优故障检测（如未来 `Thread_Pwr`/`Thread_Imu` 过流/倾覆插件）在 `150~172` 行之间往 `chan_safety_state` 写入的 `veto_mask`，会在 `172` 行被 `ctrl_thread_fn` 的陈旧快照静默覆写抹除！同理 `246-259` 行 `CLEAR_FAULT` 期间也与 `150-172` 行存在 RMW 交错。
- **② 最小复现测试方案**
  - **C11 独立复现桩**：`experiments/p0_repro/repro_fw_p0_c.c` 中的 `test_repro_fw_p0_3()`，分别填充栈垃圾 `0xA5` 后注入 `-EAGAIN` 超时（复现幽灵 `ACTIVE`）、以及在 read/pub 之间注入 `OVERCURRENT` 否决位（复现故障位被抹杀）。
- **③ 零副作用修复方案设计稿**
  ```c
  // 定义带优先级继承 (PI) 的静态互斥锁保护安全状态事务（仅线程上下文使用，ISR 严禁锁）
  K_MUTEX_DEFINE(g_safety_tx_mtx);

  // ctrl_thread_fn 中:
  struct zbus_motion_cmd cmd = {0};
  struct zbus_safety_state safety = { .veto_mask = 0U, .fsm_state = OMNI_FSM_STATE_SAFE_STOP };
  int rc_cmd = zbus_chan_read(&chan_motion_cmd, &cmd, K_MSEC(2));
  if (k_mutex_lock(&g_safety_tx_mtx, K_MSEC(2)) != 0 ||
      rc_cmd != 0 ||
      zbus_chan_read(&chan_safety_state, &safety, K_MSEC(2)) != 0) {
      /* 任一通道/锁超时：Fail-Closed 强制 SAFE_STOP，绝不放行 */
      safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
      send_chassis_tlm(&cmd, &safety);
      /* 若已拿锁需记得 unlock */
      continue;
  }
  // ... 在 g_safety_tx_mtx 内完成裁决并 zbus_chan_pub(&chan_safety_state, &safety, K_NO_WAIT) ...
  k_mutex_unlock(&g_safety_tx_mtx);
  ```
- **④ Design Trade-offs**
  - **备选方案**：完全禁止多写者写 `chan_safety_state`，所有外部故障源通过 Zephyr `k_event` (`k_event_post`) 原子置位故障掩码，由唯一写者 `Thread_Ctrl` 统一消费生成 `chan_safety_state`。
  - **为何当前推荐“单一裁决者 / PI `k_mutex`”**：`k_mutex` 在 Zephyr 内建优先级继承（PI），可防 `Thread_Bus (prio 3)` 在 `CLEAR_FAULT` 期间阻塞 `Thread_Ctrl (prio 2)`；同时在 P0/M1.2 阶段改动最小。
  - **付出代价**：硬件 ISR 不能直接锁 `k_mutex`；且多了一把线程级事务锁。
  - **推翻条件**：一旦 M1.2 后续接入硬件过流比较器/急停外部中断 **GPIO ISR** 需直接置位否决位，必须切换为备选方案——**`atomic_t` / `k_event` 原子故障位图 + `Thread_Ctrl` 单写者模式**。

---

### 4. `[GW-P0-1]` `BlackboxRecorder._writer_loop` 无异常捕获，单次落盘错误永久死锁 `flush_pending()/close()`

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`ops-agent/ops_agent/blackbox_recorder.py:171-176`、`226`、`300-308`、`310-321`。
  - **注释核验**：`blackbox_recorder.py:311` 注释声称 `close()` 实现“优雅停机 3 拍：标记关闭 -> 封口并刷盘 -> 发送哨兵通知线程退出并 join”。
  - **实际执行真相**：
    1. `_writer_loop()`（`300-308` 行）只有 `try ... finally: self._dump_queue.task_done()`，**没有任何 `except Exception:`**；当发生磁盘满（`ENOSPC` / `OSError`）、`meta` 含不可 JSON 序列化对象（`trigger()` 在 `226` 行仅做 `dict(meta)` 浅拷贝，未预检序列化）或 `ingest()` 传入非 `bytes` 导致 `fr.payload.hex()` 抛 `AttributeError` 时，唯一的后台写盘线程 `_worker` **静默崩溃退出**！
    2. 线程死后，`self._dump_queue` 无人消费：`flush_pending()`（`237` 行 `self._dump_queue.join()`）**永久死锁挂起**；`close()`（`320` 行 `self._dump_queue.put(None)` 若队列已满也会**永久阻塞在 `put(None)`**！）。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：
    1. 向 `trigger(..., meta={"bad": object()})` 注入不可序列化对象或 monkeypatch `_write_atomic_text` 抛出 `OSError(errno.ENOSPC, "No space left")`；
    2. 触发封口后调用 `rec.flush_pending()`（带 2s watchdog 线程检测）与 `rec.close()`，复现 `flush_pending()` 永不返回、`_worker.is_alive() == False`；
    3. 再向满队列（`max_pending_dumps=1` 且 `_worker` 已死）调 `rec.close()`，复现卡死在 `self._dump_queue.put(None)`。
- **③ 零副作用修复方案设计稿**
  ```python
  # ops-agent/ops_agent/blackbox_recorder.py (补丁设计稿)
  # 1. ingest() 入口严格校验:
  if isinstance(ts_ms, bool) or ts_ms < 0 or not isinstance(topic, str) or not topic or not isinstance(payload, (bytes, bytearray)):
      return False
  payload_bytes = bytes(payload)

  # 2. trigger() 深拷贝并预验 JSON 可序列化:
  meta_copy = json.loads(json.dumps(meta)) if meta else {}  # 在调用线程直接暴露 TypeError 或转为受控拒绝

  # 3. _writer_loop() 捕获 Exception 保活线程 + 统计 failed_dumps:
  def _writer_loop(self) -> None:
      while True:
          item = self._dump_queue.get()
          try:
              if item is None:
                  return
              self._write_incident_files(item)
          except Exception as exc:
              with self._lock:
                  self.failed_dumps += 1
                  self.last_write_error = f"{type(exc).__name__}: {exc}"
          finally:
              self._dump_queue.task_done()

  # 4. flush_pending() 与 close() 防死锁:
  # flush_pending() 若检测到 not self._worker.is_alive() 直接返回（或排空队列记 dropped_dumps）；
  # close() 若队列满则先 get_nowait() 腾出 1 槽或使用 put(None, timeout=0.5)，并仅在 _worker.is_alive() 时 join。
  ```
- **④ Design Trade-offs**
  - **备选方案**：每次写入任务动态起新线程或异常后重建 `_worker` 线程。
  - **为何选“线程内捕获 `Exception` + 失败计数保活”**：单常驻后台线程模型保证写盘严格串行（避免并发写同目录冲突），捕获异常后不退出即可继续服务后续磁盘恢复后的新事故，同时防止 `task_done()` 失衡导致 `join()` 死锁。
  - **付出代价**：单次坏故障包会被跳过并计入 `failed_dumps`（不会无限重试卡死队列）。
  - **推翻条件**：若后续需要“断网/满盘后待清理空间自动重传未落盘事故”，需引入持久化死信队列或磁盘配额清理器（FIFO 淘汰最老 `.omni_bb.jsonl`）。

---

### 5. `[GW-P0-2]` `MotionArbiter.acquire_lease` 同模式重入复用 `lease_id` 击穿 Fencing 令牌

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`edge-ros2/omni_gateway/arbiter.py:126`、`arbiter.py:140-150`。
  - **注释核验**：`arbiter.py:126` 文档字符串声称“同级并发碰撞立即返回 `ERR_BUSY` 而不排队”；而 `142` 行注释写着“同一控制源重入视为刷新租约，但保留同一 `lease_id` 或顺延 TTL”。**两处注释自相矛盾！**
  - **实际执行真相**：当 `SCRIPT` 客户端 A 持有 `lease_id=1` 期间，另一个独立的 `SCRIPT` 客户端 B（或恶意/故障重连会话）调用 `acquire_lease(ExecMode.SCRIPT, now_ms, force=False)` 时，`141-149` 行直接绕过 `force` 检查返回 `ArbiterError.OK ("REACQUIRED")`，并**把客户端 A 正在使用的 `lease_id=1` 原封不动发给客户端 B**！随后 A 和 B 拿着同一个 `lease_id=1` 交替调用 `submit_command()`，彻底击穿 Fencing Token 独占语义。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：
    1. `r1 = arb.acquire_lease(ExecMode.SCRIPT, now_ms=1000)` 拿到 `lease_id=1`；
    2. `r2 = arb.acquire_lease(ExecMode.SCRIPT, now_ms=1010, force=False)` —— 断言当前代码错误返回 `ArbiterError.OK` 且 `r2.lease.lease_id == r1.lease.lease_id`，两个调用方均可成功 `submit_command` 互相覆盖速度。
- **③ 零副作用修复方案设计稿**
  ```python
  # edge-ros2/omni_gateway/arbiter.py:140-150 (补丁设计稿)
  if self._lease is not None:
      cur_prio = _MODE_PRIORITY[self._lease.owner]
      req_prio = _MODE_PRIORITY[mode]
      # 严格收敛：同模式重入不再特赦复用旧 lease_id！必须显式调 renew_lease(owner, lease_id) 续租；
      # acquire_lease 下：同级（含同模式）仅当 force=True 时允许踢掉前任并签发全新递增 lease_id
      can_preempt = (req_prio > cur_prio) or (force and req_prio >= cur_prio)
      if not can_preempt:
          return ArbiterResult(
              ArbiterError.ERR_BUSY,
              None,
              f"HELD_BY_{self._lease.owner.name}",
          )
  # 随后执行 162-172 行：self._next_lease_id += 1 并清零前任速度！
  ```
  - **兼容性核查**：已确认 `infra-platform/backend/control_service.py:196`（`ControlPlaneService.acquire_and_drive`）——注意此处如果 Web 连续点击两次 `MANUAL` 驾驶，`control_service.py` 需使用 `renew_lease()` 或显式传 `force=True`（若由单 Web 控制台托管同一驾驶会话，应在控制层显式持有 `lease_id` 调 `renew_lease` 或传入 `force=True`，绝不能靠底层仲裁器破坏 Fencing 互斥！）。
- **④ Design Trade-offs**
  - **备选方案**：在 `Lease` 中增加 `client_instance_id: str`，允许同 `client_instance_id` 幂等重入。
  - **为何选严格分离 `acquire_lease` 与 `renew_lease`**：接口中已经存在 `renew_lease(owner, lease_id, ...)`（`174` 行），且不引入额外的字符串 ID 比较开销，完美保持 `(owner, lease_id)` 极简 Fencing 模型。
  - **付出代价**：同一控制方重连后若忘记保存旧 `lease_id`，必须等待 TTL 到期或传 `force=True` 强制顶号（顶号会清零 1 拍速度）。
  - **推翻条件**：若未来允许同一个分布式控制节点以幂等重试（Idempotency Key）方式重发 `acquire_lease` 请求，再引入可选 `request_token` 实现同请求者幂等返回。

---

### 6. `[GW-P0-3]` `RTGatewayCore.step()` 无网关级步进锁导致 `TOCTOU` 状态撕裂与 `seq_id` 重复

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`edge-ros2/omni_gateway/gateway_core.py:53-63`、`gateway_core.py:86-91`、`gateway_core.py:101-184`。
  - **实际执行真相**：
    1. `step()` 全程**没有任何跨阶段串行锁**：`_tx_seq_id`（`101` 行）执行非原子“读-加-写”，多线程并发调用 `step()` 会发出相同 `seq_id` 破坏 `bench_ipc` RTT 唯一匹配；
    2. **致命 TOCTOU 竞态**：线程 A 在 `106` 行查完 `_is_mcore_fault_active() == False`、在 `127` 行 `arbiter.resolve()` 拿到 `ACTIVE, vx=500` 后，若此时 `on_mcore_telemetry()` 恰收到 M 核 `SAFE_STOP` 报文（或另起线程调 `arbiter.revoke_all()`），线程 A 在 `148-178` 行依然会带着已作废的 `ACTIVE, vx=500` 构造并下发 `CmdMotionHb`！
    3. 此外 `gateway_core.py:55,62` 的 `_last_tlm_rx_ms` 为死代码（`GW-P1-3`），从未检测 M 核遥测断流超时。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：
    1. 使用 `threading.Barrier` 或在 `arbiter.resolve` 与 `shield.filter_command` 之间插入钩子，当 `step()` 刚通过 `_is_mcore_fault_active()` 后触发 `on_mcore_telemetry(SAFE_STOP)`；
    2. 断言当前代码 `step()` 仍返回 `req_state == FsmState.ACTIVE` 且 `mcore_fault_active == False`（TOCTOU 状态撕裂）；并发双线程调用 `step()` 断言产生重复 `seq_id`。
- **③ 零副作用修复方案设计稿**
  ```python
  # edge-ros2/omni_gateway/gateway_core.py (补丁设计稿)
  # __init__ 中增加: self._step_lock = threading.Lock()
  # 严格规定全局锁序: _step_lock -> (_tlm_lock / arbiter._lock / shield._lock)
  # 严禁任何持有 _tlm_lock 的回调 (on_mcore_telemetry) 反向请求 _step_lock！

  def step(self, now_ms: int) -> GatewayTickOutput:
      if isinstance(now_ms, bool) or not isinstance(now_ms, int) or now_ms < 0:
          raise ValueError(f"Invalid monotonic timestamp: {now_ms!r}")
      with self._step_lock:
          self._tx_seq_id = (self._tx_seq_id + 1) & 0xFFFF
          seq_id = self._tx_seq_id
          a_ts_ms = now_ms & 0xFFFFFFFF
          # 在 _step_lock 保护下原子完成: 判 M 核故障 -> arbiter.resolve -> shield.filter_command
          ...
  ```
- **④ Design Trade-offs**
  - **备选方案**：使用 `RLock` 或要求调用方保证单线程调用 `step()`（仅靠文档约束）。
  - **为何选不可重入 `self._step_lock` + 固定单向锁序**：`ControlPlaneService` 中存在 HTTP 请求线程与 100Hz 后台线程并发交互，不能仅靠口头单线程约定；在 `_step_lock` 内全程纯内存计算（微秒级，无 IO），不会拖慢正常 `100Hz` 节拍，且严格单向锁序彻底消灭死锁风险。
  - **付出代价**：若外部错误地在 `step()` 锁内通过某种回调再调 `step()` 会自死锁（非重入锁有意暴露此错误）。
  - **推翻条件**：若未来网关重构为单线程 `epoll`/`asyncio` 事件循环（零多线程共享），可移除 `_step_lock` 降为零锁开销。

---

### 7. `[INF-P0-1]` `docker-compose.rdkx5.yml` 漏配 `IPC_LOCK`、`RLIMIT_MEMLOCK` 绕过隐患 & 同主机网络栈 `AF_CAN` 越权注入

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`docker/docker-compose.rdkx5.yml:15-18`、`33`、`49`、`54`。
  - **注释核验**：`docker-compose.rdkx5.yml:18` 注释声称“`SYS_NICE` 允许内部 100Hz 线程配置 `SCHED_FIFO` 与 `mlockall`”。**注释虚假！**
  - **实际执行真相**：
    1. Linux 内核 `mm/mlock.c`（`can_do_mlock()`）授权锁定物理页需检查 `capable(CAP_IPC_LOCK)` 或 `rlimit(RLIMIT_MEMLOCK)`，**`CAP_SYS_NICE` 完全不授予 `mlockall()` 权限**！Docker 默认 `RLIMIT_MEMLOCK` 为 `64KB`，`rt-gateway` 容器内调用 `mlockall(MCL_CURRENT | MCL_FUTURE)` 必报 `ENOMEM/EPERM` 失败；
    2. **【四视角联审新增深层纠偏】**：若像旧文档那样简单同时加上 `CAP_IPC_LOCK` 和 `ulimits.memlock: -1`，要注意 Linux 内核源码 `mm/mlock.c` 中一旦进程拥有 **`CAP_IPC_LOCK`**，内核会**直接跳过 `RLIMIT_MEMLOCK` 上限检查**！这意味着即使设了有界 `ulimits.memlock`，`CAP_IPC_LOCK` 依然赋予容器把整块 RAM 锁死直到宿主 OOM 的能力；因此**最安全的做法是只给有界 `ulimits.memlock`（如 `256m`）且不给 `CAP_IPC_LOCK`**（非 root 或普通 cap 仅受 `RLIMIT_MEMLOCK` 约束即可锁到 `256m`；仅当容器需锁超限内存且受 `mem_limit: 512m` 硬 cgroup 兜底时才配 `IPC_LOCK`）；
    3. **【四视角联审补充】`CONFIG_RT_GROUP_SCHED` 风险**：若宿主机内核开启 `CONFIG_RT_GROUP_SCHED=y` 而 Docker daemon 未配置 `--cpu-rt-runtime`，容器内即便有 `CAP_SYS_NICE` 调 `SCHED_FIFO` 仍会报 `EPERM`；
    4. **`AF_CAN` 跨容器越权注入**：三个容器全配了 `network_mode: host`（`15, 33, 49` 行）。Linux `net/can/raw.c` 中开 `socket(PF_CAN, SOCK_RAW, CAN_RAW)` 并往 `can0` 发帧**完全不需要 `CAP_NET_ADMIN`**（仅 `ip link set` 改接口配置需要）！因此 `ai-perception` 或 `ops-agent` 容器内任意被入侵/失控进程都能直接发 `0x101 (ACTIVE, vx=1000)` 或 `0x301 (CLEAR_FAULT)` 彻底绕过 `RT-Gateway` 的仲裁与护栏！
- **② 最小复现测试方案**
  - **Linux 容器复现（`RDK X5` / WSL2）**：
    1. 在与 `rt-gateway` 相同能力（仅 `SYS_NICE + NET_ADMIN`，无 `IPC_LOCK`、默认 `ulimit -l 64`）的容器中运行 `mlockall(MCL_CURRENT | MCL_FUTURE)`，复现 `ENOMEM/EPERM`；
    2. 在无任何 `cap_add`、仅 `network_mode: host` 的非特权测试容器中运行 Python `socket(AF_CAN, SOCK_RAW, CAN_RAW).bind(("vcan0",))` 并发送伪造 `0x101` 帧，复现成功绕过网关直控 `vcan0`。
  - **静态回归检查（`tests/test_p0_reproductions.py`）**：解析 `docker/docker-compose.rdkx5.yml`，断言 `rt-gateway` 含 `memlock` 配置且 `ai-perception` / `ops-agent` 禁用 `network_mode: host`。
- **③ 零副作用修复方案设计稿**
  ```yaml
  # docker/docker-compose.rdkx5.yml (补丁设计稿)
  services:
    rt-gateway:
      # 保留 network_mode: host (仅网关直连 SocketCAN can0 + 绑定 127.0.0.1 桥接)
      # 不再盲目授 CAP_IPC_LOCK 绕过 rlimit，改用有界 ulimits.memlock 配合 mem_limit: 512m 兜底；
      # 若 RDK X5 基础镜像内用非 root 跑，rlimit 已够用；若需 root/兼容某些旧内核则加 IPC_LOCK 但严控 mem_limit: 512m
      ulimits:
        memlock:
          soft: 268435456   # 256MB 有界锁定，拒绝 -1 无限锁死宿主机
          hard: 268435456
      pids_limit: 64
      oom_score_adj: -900
    ai-perception:
      networks: [omni_internal] # 移出 host 网络命名空间，物理阻断 AF_CAN 原始套接字！
      pids_limit: 256
      oom_score_adj: 300
    ops-agent:
      networks: [omni_internal] # 移出 host 网络命名空间，阻断 AF_CAN！
      pids_limit: 128
      oom_score_adj: 500
  ```
- **④ Design Trade-offs**
  - **备选方案**：三容器保留 `network_mode: host` 并靠 Linux `Seccomp` profile 拦截 `socket(AF_CAN, ...)` 系统调用。
  - **为何选“移入受控 Docker bridge (`omni_internal`)”**：移出 `host` 网络不仅天然隔离 `AF_CAN` 内核接口，还顺便隔离了宿主机任意本地端口与多播发现风暴，且不依赖复杂的自定义 Seccomp JSON 维护；仅在 `rt-gateway` 暴露受控 `127.0.0.1`/bridge Zenoh 桥接端口给其余两容器即可。
  - **付出代价**：跨容器通信经过 Docker `veth` 网桥，多几十微秒网络栈开销（对 `25Hz` 视觉数值与 `ops-agent` 遥测完全可接受）。
  - **推翻条件**：若未来在 `ai-perception` 内直接调试宿主机网卡上的多机 ROS 2 UDP 发现且确认已通过自定义 `Seccomp` profile 严格阻断 `AF_CAN` 协议族，方可评估有条件回退。

---

### 8. `[INF-P0-2]` `check_all.py` 静态隔离门禁存在 4 条绕过盲区

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`tools/check_all.py:20-26`、`92-94`、`102-151`。
  - **实际执行真相**：
    1. **相对导入跳过**：`check_all.py:92-94` 遇到 `if node.level > 0: continue` 直接放行（注释声称“目标必位于当前包内部”，但 `from ..ops_agent import blackbox_recorder` 或同包内转手导入均可绕过）；
    2. **漏网黑名单**：`FORBIDDEN_RT_GATEWAY_MODULES`（`20-26` 行）只列了 `"mcap"`, `"mcap_blackbox"`, `"blackbox_writer"`, `"ops_agent"`, `"foxglove_bridge"`，**根本没写仓内真正落盘的模块名 `"blackbox_recorder"`**！
    3. **动态导入盲区**：`_extract_imports` 仅遍历 `ast.Import` / `ast.ImportFrom`，完全放行 `importlib.import_module("ops_agent.blackbox_recorder")` 与 `__import__("sqlite3")`；
    4. **直接文件/数据库 IO 盲区**：`edge-ros2/omni_gateway/` 内直接写 `open("/data/bb.jsonl", "w")`、`Path(...).write_text(...)` 或 `import sqlite3`（`sqlite3` 在 `sys.stdlib_module_names` 内！）均会 `PASS`。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：在临时沙盒目录构造模拟仓库结构，在 `edge-ros2/omni_gateway/evil_bypass.py` 中分别写入：① `from ..ops_agent import blackbox_recorder`；② `import importlib; importlib.import_module("ops_agent")`；③ `from pathlib import Path; Path("/tmp/x").write_bytes(b"1")`；④ `import sqlite3`。调用 `check_all.check_rt_gateway_isolation(tmp_root)` 验证当前全部误判为 `PASS`。
- **③ 零副作用修复方案设计稿**
  ```python
  # tools/check_all.py (补丁设计稿)
  FORBIDDEN_RT_GATEWAY_MODULES = {
      "mcap", "mcap_blackbox", "blackbox_writer", "blackbox_recorder",
      "ops_agent", "foxglove_bridge", "sqlite3",
  }
  FORBIDDEN_GATEWAY_IO_CALLS = {"open", "write_text", "write_bytes"}

  # 1. 对 ast.ImportFrom 当 node.level > 0 时，根据 py_file 相对路径解析出真实包名（如 ..ops_agent -> ops_agent）并纳入检查；
  # 2. 对 ast.Call 检查 importlib.import_module / __import__ 的字面量与动态调用（在 RT-Gateway 内直接禁止动态 import）；
  # 3. 对 ast.Call 检查 open(..., "w"/"a"/"x")（若 mode 为写模式或非只读）及 .write_text / .write_bytes 调用。
  ```
- **④ Design Trade-offs**
  - **备选方案**：在 `RT-Gateway` 运行时通过 `sys.addaudithook` 拦截文件写/导入审计事件。
  - **为何选“强化静态 AST 扫描 +（可选）运行时 audit hook 双保险”**：AST 静态门禁零运行开销、在 CI 提交前即拦截，不必等运行到异常分支才触发。
  - **付出代价**：若未来 `RT-Gateway` 合法读取只读配置 `open(cfg, "r")`，静态规则必须精确区分 `"r"` 模式与写模式，避免误伤正当只读配置加载。
  - **推翻条件**：若未来 `RT-Gateway` 需在容器内向 `tmpfs` 写本地调试 socket/PID 文件，需通过白名单函数隔离而非放宽全局文件写入检查。

---

### 9. `[INF-P0-3]` `SocketCanTransport` / `candecode` 收到 16B 经典 CAN 帧或错误帧即 `struct.error` 崩溃

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`harness/bench_ipc.py:199-215`、`tools/candecode.py:129-131`（同源隐患也在 `harness/sim_mcore_canfd.c:236-244,329-332`）。
  - **实际执行真相**：
    1. 当套接字打开 `CAN_RAW_FD_FRAMES=1` 时，Linux 内核仍会**同时向上交付 16B 经典 `struct can_frame`（`CAN_MTU=16`）和 72B `struct canfd_frame`（`CANFD_MTU=72`）**，例如 CAN 总线上其他模块发出的经典帧或内核生成的 CAN 错误帧（`CAN_ERR_FLAG`）！`bench_ipc.py:213` 与 `candecode.py:130` 无条件调用 `struct.unpack("<IBB2x64s", raw)`（要求严格 `72B`），收到任意一帧 `16B` 帧立刻抛 **`struct.error: unpack requires a buffer of 72 bytes`** 崩溃退出！
    2. `bench_ipc.py:207` 反复调 `self._sock.settimeout(timeout_s)` 修改套接字 `O_NONBLOCK` 标志，高并发或复用时极易漏捕 `send()` 抛出的 `BlockingIOError` / `ENOBUFS`；
    3. `can_id & 0x1FFFFFFF` 会直接抹除 `CAN_ERR_FLAG (0x20000000)` 和 `CAN_RTR_FLAG (0x40000000)`，把物理总线错误帧误当作正常数据帧（若错误帧恰好低 11 位是 `0x201` 且 `len=8` 甚至触发解包误判）；
    4. **【四视角联审新增】**：若经典 CAN 帧携带非法 `DLC=15`（部分硬件错误或恶意帧 `can_dlc` 可达 `15`），而在 `sim_mcore_canfd.c:236,244` 中只检查 `(size_t)nbytes < CAN_MTU (16B)`，未检查 `nbytes == CANFD_MTU`，此时 `frame.data` 第 `8..63` 字节是**未初始化的 C 栈垃圾**，配合 `frame.len <= 15` 会被直接越界读取！
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：用伪造 socket 对象返回 `16B` 经典 CAN 帧（`struct.pack("<IB3x8s", 0x101, 8, b"\x00"*8)`）喂给 `SocketCanTransport.recv()` 与 `candecode` 接收逻辑，复现 `struct.error` 崩溃；再注入 `CAN_ERR_FLAG | 0x201` 帧，复现错误标志位被 `& 0x1FFFFFFF` 静默吞掉。
- **③ 零副作用修复方案设计稿**
  ```python
  # harness/bench_ipc.py & tools/candecode.py 公共逻辑 (补丁设计稿)
  CAN_MTU = 16
  CANFD_MTU = 72
  CAN_ERR_FLAG = 0x20000000
  CAN_RTR_FLAG = 0x40000000
  CAN_EFF_FLAG = 0x80000000

  # 使用 selectors / select.select([self._sock], [], [], timeout_s) 替代修改 socket timeout！
  # 读包后先判长度:
  if len(raw) == CAN_MTU:
      can_id, dlc, data8 = struct.unpack("<IB3x8s", raw)
      payload = data8[:min(dlc, 8)]
  elif len(raw) == CANFD_MTU:
      can_id, length, _flags, data64 = struct.unpack("<IBB2x64s", raw)
      if length > 64:
          return None  # 丢弃畸形长度帧
      payload = data64[:length]
  else:
      return None

  if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG):
      # 错误帧/远程帧/扩展帧绝不当作标准 11-bit 控制/遥测帧喂入状态机
      return None
  ```
- **④ Design Trade-offs**
  - **备选方案**：在内核层用 `CAN_RAW_FILTER` 设 `can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG` 过滤掉所有经典/扩展/RTR 帧。
  - **为何选“内核 Filter 收窄 + 用户态严格校验 MTU 与标志位”双层防御**：内核态 Filter 可能被 `CAN_RAW_ERR_FILTER` 或其他 socket 状态影响，且 `candecode` 嗅探工具本身需要看到总线所有帧并优雅标记异常而非崩溃；用户态用 `select` + 按 `16B/72B` 分派是彻底免疫 `struct.error` 的根本解法。
  - **付出代价**：每次 `recv` 多一次 `select` 系统调用（微秒级，对 100Hz/300fps 测试完全无感）。
  - **推翻条件**：仅在确认硬件底层彻底升级为单一高速专用以太网链路、完全退出 SocketCAN 时才移除。

---

### 10. `[INF-P0-4]` `bench_ipc.py` `run_benchmark()` 坏 CRC 崩盘、`uint16` 溢出及延迟回显误判丢包

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`harness/bench_ipc.py:255-292`（`258`、`278`、`279`、`288` 行）。
  - **实际执行真相**：
    1. `278` 行和 `288` 行直接调 `TlmChassisFast.unpack(...)` 无 `try/except ValueError`，物理 CAN-FD 5Mbps 总线一旦出现单帧噪声坏 CRC，整个基准测试当场崩溃；
    2. `255-258` 行当 `--frames > 65535`（如跑 15 分钟 `100Hz` 耐久压测 `frames=90000`）时，`seq=65536` 传入 `CmdMotionHb(seq_id=seq)` 在 `struct.pack("<H", ...)` 直接报 `struct.error: 'H' format requires 0 <= number <= 65535`；
    3. `279` 行硬要求 `tlm.echo_cmd_seq == seq`（当拍序列号），而在异步 `100Hz` 闭环中（参见 `case-01` 第四节记录的真实双异步拍频漂移），`seq-1` 的回显若在下一周期第 `0.2ms` 到达，`279` 行直接忽略该帧并残留在 `send_times` 中（直到 Stage 1 结束才在 289 行统计，或者若同 `seq` 超时复用/多帧堆积则直接算丢包）。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：
    1. 构造注入坏 CRC `0x201` 帧的 FakeTransport 传给 `run_benchmark(..., frames=10)`，复现 `ValueError: CRC mismatch` 崩溃；
    2. 传入 `frames=65536`（或对 `CmdMotionHb(seq_id=65536).pack()`），复现 `struct.error`；
    3. 模拟 M 核响应延迟半拍（在 `seq=2` 发送后才回显 `echo_cmd_seq=1`），复现当拍未即时确认（且若在 `drain_end` 50ms 之前 `seq` 已被跳过则记录失真）。
- **③ 零副作用修复方案设计稿**
  ```python
  # harness/bench_ipc.py (补丁设计稿)
  # 1. 发送序号回绕处理 + 关联真实发送序号字典:
  wire_seq = seq & 0xFFFF
  # 若需支持 >65535 帧长跑耐久，send_times key 用 wire_seq，并在每次发送同 wire_seq 前清理旧槽计入 drop_count
  # 2. 解包防护:
  try:
      tlm = TlmChassisFast.unpack(data)
  except ValueError:
      crc_error_count += 1
      continue
  # 3. 回显匹配放宽到所有在途序号:
  if tlm.echo_cmd_seq in send_times:
      rtt = (time.perf_counter() - send_times.pop(tlm.echo_cmd_seq)) * 1000.0
      rtts_ms.append(rtt)
  ```
- **④ Design Trade-offs**
  - **备选方案**：增大 `seq_id` 位宽至 `uint32`（需修改 `protocol.json`）。
  - **为何在 Harness 层做 `wire_seq = seq & 0xFFFF` 回绕与 `try/except ValueError`**：`uint16` 在 100Hz 下每 `655.36 秒`（约 11 分钟）回绕一次，足以覆盖任意 500ms RTT 窗口内无二义性，无需浪费宝贵 CAN 帧载荷字节升级 `uint32`。
  - **付出代价**：若连续丢包超过 655 秒且同一 `wire_seq` 刚好重合会发生时间戳覆盖（可通过在 `pop` 之外加年龄清理解决）。
  - **推翻条件**：若总线速率提升至 `10kHz+`（`uint16` 不足 6.5 秒即回绕），再在 `protocol.json` 将 `seq_id` 升格为 `uint32`。

---

### 11. `[INF-P0-5]` `ExperimentLedger` 纯内存账本重启即失忆

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`harness/glassbox_harness.py:134-143`、`215-240`。
  - **实际执行真相**：`ExperimentLedger` 的 `_best_profile`、`_best_score` 和 `_records` 全存放在 Python 进程内存对象中，没有任何磁盘持久化和启动恢复机制。一旦 Tuning Agent 运行容器中途重启、OOM 或脚本中断，之前多轮实验最优参数与回滚历史全部清零丢失。
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：创建 `ExperimentLedger` 提交 2 轮优化使 `best_score` 收敛到 `5.0`，销毁实例后在同一目录重新实例化 `ExperimentLedger`，验证历史最优记录与 `records` 全部消失（`len(records) == 0`）。
- **③ 零副作用修复方案设计稿**
  ```python
  # harness/glassbox_harness.py (补丁设计稿)
  # 为 ExperimentLedger 增加可选 ledger_path: Path | None = None
  # 1. __init__ 若 ledger_path 存在则反序列化加载 best_profile, best_score, records；
  # 2. 每次 evaluate_and_commit 末尾执行原子写盘 (.tmp -> flush -> os.fsync -> os.replace)；
  # 3. 序列化时对 float("inf") 显式编码/还原，避免非标 JSON 兼容问题。
  ```
- **④ Design Trade-offs**
  - **备选方案**：引入 `SQLite` 数据库存实验账本。
  - **为何选“JSON + 原子重命名”**：坚持纯 Python 标准库、人类直接可读（`cat` / `git diff`）、与 `blackbox_recorder` 一致的原子写入原语，且无需维护 SQLite WAL 锁与表结构迁移。
  - **付出代价**：每轮提交全量重写一次账本 JSON（对于几十~几百轮调参实验仅数 KB，耗时亚毫秒）。
  - **推翻条件**：若实验记录规模膨胀到 10 万+ 条高并发多 Agent 写入，再切换至 SQLite WAL 或时序库。

---

### 12. `[INF-P0-6]` `infra-platform/backend/app.py` 任意路径穿越读取 & 无鉴权暴露高危写接口

- **① 源码精确行号与触发机理（反催眠核验）**
  - **源码定位**：`infra-platform/backend/app.py:4`、`56`、`75-103`、`110-115` → `infra-platform/backend/control_service.py:249-250` → `ops-agent/ops_agent/blackbox_recorder.py:121-125`。
  - **实际执行真相**：
    1. **任意路径穿越**：`app.py:110` 接收 URL 参数 `incident_id` 直接透传到 `load_incident(dump_dir, incident_id)`，后者执行 `dump_dir / f"{incident_id}.meta.json"`。当传入如 `..%2F..%2Fsecret` 或绝对/相对路径片段时，FastAPI/Starlette 路径拼接可直接逃逸出 `blackbox_dumps` 目录读取任意可读的 `.meta.json` / `.omni_bb.jsonl` 文件；
    2. **未授权远程遥控**：`app.py:4` 默认示例即监听 `0.0.0.0:8080`，且 `POST /api/drive`、`POST /api/clear-fault`、`POST /api/perception-oom` 没有任何 Bearer Token 鉴权、没有任何 `Origin` / CSRF 校验！同一局域网下的任意设备或用户浏览器打开恶意网页发起的跨域请求，都可以直接遥控机器人底盘高速行驶或清除硬件故障！
- **② 最小复现测试方案**
  - **Python 单元测试（`tests/test_p0_reproductions.py`）**：
    1. 在 `tmp_path` 父目录放置 `../escaped.meta.json` 与 `../escaped.omni_bb.jsonl`，调用 `load_incident(tmp_path / "dumps", "../escaped")`（或 `ControlPlaneService.get_incident_detail("../escaped")`），复现成功越权读取父目录文件；
    2. 检查 `app.py` 高危 POST 路由无鉴权拦截依赖。
- **③ 零副作用修复方案设计稿**
  ```python
  # 1. ops-agent/ops_agent/blackbox_recorder.py:load_incident() 底层纵深防御:
  INCIDENT_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
  if not INCIDENT_ID_RE.fullmatch(incident_id):
      raise ValueError(f"Invalid incident_id: {incident_id!r}")
  base = dump_dir.resolve()
  meta_path = (base / f"{incident_id}.meta.json").resolve()
  data_path = (base / f"{incident_id}.omni_bb.jsonl").resolve()
  if not (meta_path.is_relative_to(base) and data_path.is_relative_to(base)):
      raise ValueError("Path traversal detected")

  # 2. infra-platform/backend/app.py:
  # - FastAPI 路由校验 ValueError -> 400 Bad Request;
  # - 增加 Bearer Token (读取环境变量 OMNI_ADMIN_TOKEN，若未设置仅允许绑定 127.0.0.1) + 严格 CORS/Origin 校验。
  ```
- **④ Design Trade-offs**
  - **备选方案**：仅在 FastAPI 路由层做 `incident_id` 校验，不动 `blackbox_recorder.py`。
  - **为何在 `blackbox_recorder.py` 与 `app.py` 双层拦截**：遵循纵深防御原则，`load_incident` 未来还会被 RCA Agent / LLM 工具调用，LLM 输出一样可能出现提示词注入诱导路径穿越；在核心函数根部用正则 + `resolve().is_relative_to()` 兜底一劳永逸。
  - **付出代价**：限制了 `incident_id` 仅允许 `[A-Za-z0-9_-]`（完全覆盖 `inc_{ms}_{seq}` 格式）。
  - **推翻条件**：仅当需要按日期子目录（如 `2026-12/inc_...`）归档事故时，才改用受控两段白名单解析替代纯单级 ID 正则。

---

## 三、四路联审新捕获的跨层关键隐患与基线纠偏（M1.2 / M2 上机必修）

本节汇总红队初审之外、由四位大厂 Leader 交叉互审最新挖出的 **9 项跨层硬核隐患与文档数据纠偏**：

### 1. 【Zephyr / M7 纠偏】`MCUboot swap-move` 真实可用镜像上限是 `~252KB` 而非 `~380KB`
- **核验定位**：`firmware-zephyr/boards/nucleo_h723zg.overlay:55-77`、`docs/adr/0003-open-tradeoffs-proposal.md:16,26`、`docs/profiling/case-02-m7-canfd-mcuboot-dcache-plan.md:74-75,133`。
- **误判纠偏**：`ADR-0003:16` 声称 `slot0/slot1 (384KB)` 采用 `swap-move` 时“单镜像体积硬上限为 384KB（减去 trailer 约 380KB）”，`case-02:133` 也写成 `384KB`。**这是致命计算错误！**
- **底层物理真相**：STM32H723 片上 Flash 最小擦除扇区为 **128KB**（`0x20000`），`384KB` 恰好是 **3 个物理扇区**。MCUboot 的 **`SWAP_USING_MOVE` 算法在换槽时必须把目标槽最后一个扇区腾空作为临时搬移中继区**（在无独立 `scratch_partition` 时，最高 1 个扇区不能存放有效应用载荷）！因此：
  $$\text{可用净空间} = 384\text{KB} - 128\text{KB} - \text{MCUboot Header/Swap Status/Trailer}(\approx 4\text{KB}) \approx \mathbf{252\text{KB}}$$
- **当前水位与风险**：目前基础固件 `FLASH = 44,368 B (~43.3KB)` 远低于 `252KB` 暂安全，但未来一旦引入 `LwIP + zenoh-pico + MbedTLS` 就可能逼近 `252KB` 红线并被 `imgtool` 直接拒绝签名！必须立刻修正 `ADR-0003` 与 `case-02` 的容量基线认知。

### 2. 【Zephyr / M7 新增】`main.c:297 vs 315` 初始化顺序倒置丢首帧 & `DLC=15` 经典帧越界读栈 & `k_msleep` 相对睡眠锯齿抖动
- **`can_start()` 早于 `can_add_rx_filter_msgq()` (`main.c:297` vs `315`)**：控制器在 `297` 行就已经开启总线收发，直到 `315` 行才挂载接收过滤器，中间窗口（尤其夹杂 `LOG_ERR` 时）收到的首帧 `0x101`/`0x301` 会被 STM32 FDCAN 默认硬件滤波器全部直接丢弃！修复：先挂过滤器，再 `can_start()`。
- **非 FD 帧 / `DLC=15` 越界读栈 (`main.c:215-219,234-237` & `sim_mcore_canfd.c:236,244`)**：`main.c` 未校验 `rx_frame.flags & CAN_FRAME_FDF` 且未拦截 `CAN_FRAME_RTR`；在 `sim_mcore_canfd.c:236` 仅判断 `(size_t)nbytes < CAN_MTU (16B)`，若收到 16B 经典帧且异常字段 `frame.len == 15`（或伪造高长度），`frame.data` 第 `8..63` 字节是未初始化的栈内存，直接 `memcpy(&cmd, frame.data, 16)` 会**越界读栈垃圾**！修复：在 `sim_mcore_canfd.c` 强制检查 `nbytes == (ssize_t)CANFD_MTU && (frame.len <= 64)`。
- **`k_msleep` 相对睡眠锯齿抖动 (`main.c:194-196`)**：注释声称“消除每次循环执行耗时引起的周期漂移”，但代码计算 `sleep_ms = next_tick - k_uptime_get()` 后调**相对睡眠 `k_msleep((int32_t)sleep_ms)`**！在 `k_uptime_get()` 读完到 `k_msleep()` 压入内核等待队列之间，一旦被 CAN ISR 或日志抢占跨过 1 个 1ms SysTick 边界，或者 `k_msleep()` 内部向上补齐 1 个 tick，就会出现 `10ms / 11ms / 9ms` 锯齿抖动。修复：改用 Zephyr 原生内核绝对定时原语 **`k_sleep(K_TIMEOUT_ABS_MS(next_tick))`**，并在严重滞后时执行 `next_tick = now` 重同步防追帧风暴（`FW-P1-4`）。

### 3. 【OS / Linux RT 新增】`CAP_IPC_LOCK` 绕过 `RLIMIT_MEMLOCK`、`CONFIG_RT_GROUP_SCHED` 陷阱与 `sim_mcore_canfd` 假看门狗跳闸
- **`CAP_IPC_LOCK` 绕过机理 (`mm/mlock.c`)**：在 Linux 内核 `can_do_mlock()` 中，只要进程具备 `CAP_IPC_LOCK`，内核直接返回 `1` 放行，**完全忽略 `RLIMIT_MEMLOCK`**！因此生产上不应盲目同时给 `IPC_LOCK` 和 `memlock: -1`，而应以 `ulimits.memlock: 268435456 (256m)` 配合 `mem_limit: 512m` 兜底（若内核策略要求 non-root 锁内存则只配 `ulimits.memlock` 即可，不授予绕过特权）。
- **`CONFIG_RT_GROUP_SCHED` 静默失效风险**：若未来 RDK X5 或其他目标板内核开启 `CONFIG_RT_GROUP_SCHED=y`，每个 Docker cgroup 默认 `cpu.rt_runtime_us = 0`，此时即使容器拥有 `CAP_SYS_NICE`，调 `sched_setscheduler(SCHED_FIFO)` 依然报 **`EPERM`**！上机脚本应显式检查 `/sys/fs/cgroup/.../cpu.rt_runtime_us` 或 `/proc/config.gz`。
- **`sim_mcore_canfd.c:440` `bus_rx_thread` 假看门狗跳闸**：`ctrl_100hz_thread` 配了 `SCHED_FIFO 80`，但 `bus_rx_thread` 保持默认 `SCHED_OTHER` 且未绑定核（`pthread_create(&rx_tid, NULL, ...)`）。在重压测试中，`bus_rx_thread` 可能被持续抢占饿死超过 `200ms` 收不到已经到达内核 SocketCAN 队列的 `0x101` 心跳，从而**误触发 M 核看门狗 `SAFE_STOP`（假看门狗跳闸）**，并在持 `g_state_mtx` 期间引发 `302μs` 优先级反转（已在 `case-01` 观测到部分症状）。修复：为 `bus_rx_thread` 设置受控 `SCHED_FIFO`（略低于 `ctrl` 如 `prio - 5`）并将 `g_state_mtx` 启用 `PTHREAD_PRIO_INHERIT` 或改 SPSC 无锁环。

### 4. 【中间件 / Ops 新增】`blackbox_recorder.py` JSONL 全量字符串化造成 `4x~8x` 峰值内存膨胀
- **核验定位**：`ops-agent/ops_agent/blackbox_recorder.py:264-280` & `blackbox_recorder.py:6,36-42`。
- **实算内存账本**：虽然注释声称受 `max_memory_bytes = 64MB` 保护绝不 OOM，但 `_write_incident_files()` 落盘瞬间会发生剧烈峰值放大：
  1. `pre_frames`（64MB）+ `post_frames`（64MB）+ 队列中待写 `max_pending_dumps=4`（极端 `4 × 128MB`）；
  2. 在 `265-279` 行对 `all_frames` 构造完整 `jsonl_lines` Python `list[str]`（每帧 `payload.hex()` 立即 `2x` 膨胀，加上 `"ts_ms":..., "topic":..., "payload_hex":..., "size":...` 键名与 Python `str` 对象头约 `3x~4x`），紧接着第 `279` 行 `"\n".join(jsonl_lines)` 在内存中再拼接出**第二份同等大小的巨型单字符串**！
  3. **总峰值**：单次 64MB 二进制事件在落盘瞬间产生 **`4x ~ 8x`（`256MB ~ 512MB`）堆内存飙升**，叠加多路积压与 Python GC 碎片，极易击穿 `ops-agent` 的 `mem_limit: 1g`！
- **修复设计**：改为**流式逐行写入临时文件**（`for fr in all_frames: fp.write(json.dumps(...) + "\n")`），消灭 `jsonl_lines` 列表与 `"\n".join` 的双倍巨型字符串常驻；同时严格限制 `max_pending_dumps` 占用的总队列字节预算。

### 5. 【中间件 / ROS 2 新增】`docker-compose.rdkx5.yml` FastDDS SHM 跨独立 `/dev/shm` 命名空间失败陷阱
- **核验定位**：`docker/docker-compose.rdkx5.yml:14-15,32-33,48-49`。
- **底层机理**：三个容器都开了 `network_mode: host`（共享宿主机网络接口 IP/端口），但各自维持**独立的 IPC 命名空间与私有 `shm_size`**（`64m / 512m / 128m`，未开 `ipc: shareable`）。ROS 2 Humble 默认底层 DDS（`FastDDS >= 2.x`）会优先启用 **SHM Transport**：同主机（同 IP）两个节点互相发现后，发布端会在自己容器私有的 `/dev/shm/fastrtps_port*` 创建共享内存段，并通过主机网络广播“请去 `/dev/shm/fastrtps_port*` 取数据”；接收端在**另一个容器自己私有的 `/dev/shm`** 找不到该文件，导致 **跨容器 ROS 2 Topic 建链静默超时、高丢包或报错**！
- **修复设计**：跨容器通信必须明确挂载自定义 `FASTRTPS_DEFAULT_PROFILES_FILE` XML 禁用跨容器 SHM（强制跨容器走 `UDPv4` loopback 或 `zenoh-bridge-ros2dds`），仅保留 `ai-perception` 容器**内部**的 `TROS.B` ION/SHM 零拷贝！

### 6. 【端侧 AI / BPU 新增】`deploy_rdkx5` 校准 `preprocess_on` 矛盾 & Track 5 4ch RGBD 与 `nv12` 零拷贝不兼容
- **`preprocess_on: False/True` 二次 `/255` 陷阱**：
  - `model-lab/deploy_rdkx5/encoder_bayese.yaml:21-23` 设置 `cal_data_dir: "./calib_images_112"`、`cal_data_type: "float32"`、**`preprocess_on: False`**；
  - `model-lab/deploy_rdkx5/tiny_actor_bayese.yaml:20-22` 指向**完全相同的 `./calib_images_112`**、`cal_data_type: "float32"`，却设置为 **`preprocess_on: True`**！
  - 而两个 YAML 又都配了 `norm_type: "data_scale", scale_value: 0.003921568627451 (1/255)`。在 OpenExplorer `hb_mapper` 中，`preprocess_on: True` 表示校准阶段对输入校准样本执行 YAML 中定义的 `norm_type`（即再乘 `1/255`）；若 `./calib_images_112` 存的是已经归一化到 `[0, 1]` 的 `.npy`，`tiny_actor` 会遭遇**二次 `/255`（数值缩到 `~0.0039`）导致 INT8 量化全坍缩为零**；反之若存的是 `[0, 255]` 图片/数组，`encoder` 的 `preprocess_on: False` 会送入未缩放样本导致激活量程扩大 255 倍！**必须拆目录并统一校准数据格式契约**（推荐统一存 `[0, 255] uint8` 或未归一化 `.npy` + `preprocess_on: True`，或 `[0, 1]` 预处理 `.npy` + `preprocess_on: False`）。
- **Track 5 4ch RGB-D (`(1, 4, 64, 64)`) 与 `nv12` 零拷贝不兼容**：
  - `bpu_readiness_analyzer.py:412` 与 `track5_ego_rgbd_rtc_cbf_ood.py` 将第一视角 RGB-D 策略定义成单个 `4` 通道输入 `(1, 4, 64, 64)`。但 RDK X5 BPU 硬件前端 CSC（`nv12 -> rgb`）**仅支持 3 通道图像**，不支持 4 通道 `nv12+D` 硬件融合！若强行拼 4 通道只能走 CPU `featuremap` 拷贝并丧失 `TROS.B` 图像硬件加速。工程正解是拆为 **双输入头：`rgb (input_type_rt: nv12, 1x3x64x64)` + `depth (input_type_rt: featuremap, 1x1x64x64)`**，在 BPU 首层 Conv 前各自做独立特征投影后再 Concatenate。

### 7. 【端侧 AI / RTC 新增】`rtc_chunk_scheduler.py` 冻结前缀偏移基准缺陷
- **核验定位**：`model-lab/tools/rtc_chunk_scheduler.py:73-90, 112-135`。
- **缺陷机理**：`RealTimeChunkScheduler.submit_chunk(actions, issued_at_ms)`（`88-89` 行）把异步推理结果存进 `_pending_chunk` 时，**完全没有记录该次推理“起算时（Observation Snapshot 时刻）”对应旧 `_active_chunk` 的哪个游标位置 `base_cursor`**！第 `113-115` 行硬写：
  - `frozen_done = self._cursor >= self.inference_delay_steps`
  - `overlap_idx = self._cursor - self.inference_delay_steps`
  - 这隐含了一个极脆弱的假设：**每次新推理必定是在旧 chunk 的第 `0` 步发起的**！在实际 100Hz 异步系统里，旧 chunk 可能已经跑到了第 `k=4` 步时 AI 节点才拿到新图像开始推理（耗时 `d=2` 拍，于第 `6` 拍返回新 chunk）：此时新 chunk 的 `index 0` 对应第 `4` 拍、`index 2` 才对应第 `6` 拍！按原代码 `overlap_idx = 6 - 2 = 4` 会错误取用新 chunk 已经过期的 `index 4` 甚至直接跳过融合窗口，引发动作相位错位与阶跃抖动！
- **修复设计**：新增 `start_inference_cursor`（或由 `issued_at_ms` 换算相对 `_chunk_issued_ms` 的步偏移 `infer_start_step`），计算 `elapsed_since_infer = _cursor - infer_start_step`，当 `elapsed_since_infer >= inference_delay_steps` 时才触发融合，`overlap_idx = elapsed_since_infer`（新 chunk 内经过推理延迟后应当对齐的步索引）。

### 8. 【端侧 AI / BPU 新增】`bpu_readiness_analyzer.py` Track 1 CEM 384x 算力低估与 Track 3 MHA 结构错配
- **核验定位**：`model-lab/tools/bpu_readiness_analyzer.py:284-315`、`354-370` vs `model-lab/tracks/track1_lewm_sigreg_fast_shield.py`、`track3_lerobot_pusht_act_qat.py:138-160`。
- **误估纠偏 1（Track 1 384x 低估）**：`bpu_readiness_analyzer.py:284-315` 把 `Fast-LeWM` 仅按“1 次 Encoder + 1 次 Predictor”算成 `13.4M MACs / 0.76ms (1315 Hz)`。但 Track 1 真实使用的是 **CEM（交叉熵法）采样规划**（典型 `6` 轮迭代 × `64` 条候选轨迹 = **`384` 次动力学预测前向**）！若未显式声明 `dynamics_rollout_batch = 384` 并区分“Encoder 1 次 + Predictor 384 次”，其真实延迟被低估了上百倍（串行调用 384 次 `0.65ms` base launch overhead 仅启动开销就高达 `250ms`，根本达不到 `15Hz`！必须改用单次 `batch=64` 批量推理或蒸馏为无 CEM 的单步 Actor）。
- **误估纠偏 2（Track 3 结构错配）**：`bpu_readiness_analyzer.py:364` 给 `t3_edge_act` 建模了一层 `MultiHeadAttention (seq=8, d=256)`（导致原生算子率降为 `94%` 并触发 MHA 告警）；但核对真实源码 `track3_lerobot_pusht_act_qat.py:138-160`，`EdgeACTWithFLARE` 实际结构是纯 `Conv2d + AdaptiveAvgPool2d + Linear MLP`（`128+2 -> 192 -> 192 -> 16`），**根本不含 `MHA`**，真实 `bayes-e` 原生算子率应为 **`100%`**！分析器模型定义与真实训练脚本发生漂移。

---

## 四、后续纵切修复合批建议与用户拍板清单

1. **第一批（M1.2 物理通车前必改 — 安全零容忍）**：
   - 合并修复 `FW-P0-1 / FW-P0-2 / FW-P0-3 / FW-P1-1 / FW-P1-2 / FW-P1-5` 及本次新发现的 **`main.c:297 vs 315` 滤波器顺序与 `k_sleep(K_TIMEOUT_ABS_MS)`**；
   - 修复 `bench_ipc.py / candecode.py / sim_mcore_canfd.c` 经典 16B CAN 帧与 `DLC=15` 越界读栈（`INF-P0-3 / INF-P0-4`），并将 `bus_rx_thread` 纳入受控 RT 优先级与 PI 锁；
   - 同步更正 `ADR-0003` 与 `case-02` 中 `MCUboot swap-move` 有效镜像上限为 **`~252KB`**。
2. **第二批（M2 三容器上线前必改 — 隔离与 OOM 防护）**：
   - 修复 `docker-compose.rdkx5.yml`（移出非网关容器 `network_mode: host` 阻断 `AF_CAN`、用有界 `ulimits.memlock` 替代盲目 `IPC_LOCK`、配置 FastDDS 禁跨容器 SHM XML）；
   - 修复 `blackbox_recorder.py`（`GW-P0-1` 线程异常保活 + `os.fsync` + 流式写盘消除 `4x~8x` 内存膨胀）；
   - 修复 `arbiter.py`（`GW-P0-2` 同模式重入防穿透）与 `gateway_core.py`（`GW-P0-3` `_step_lock`）。
3. **第三批（端侧 AI 与工程门禁闭环）**：
   - 对齐 `encoder_bayese.yaml` 与 `tiny_actor_bayese.yaml` 的 `./calib_images_112` `preprocess_on` 约定；拆分 Track 5 为 `nv12 + depth featuremap` 双输入；修正 `rtc_chunk_scheduler.py` 游标基准及 `bpu_readiness_analyzer.py` Track 1 CEM 批量预算与 Track 3 结构对齐；
   - 收口 `check_all.py`（`INF-P0-2`）、`glassbox_harness.py`（`INF-P0-5`）及 `app.py`（`INF-P0-6`）。
