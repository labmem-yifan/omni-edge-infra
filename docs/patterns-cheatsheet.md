# 系统架构 8 大经典组件速查与面试抽查题库

> **使用方式**：不用一次性死记硬背！后续在 **M1–M3 真机开发或排障** 过程中碰到哪一块，Agent 会从这里抽 1~2 道追问题反考你；答顺了就来把总表里的 `[ ]` 打成 `[x]`，直接攒成 2027 跳槽面试的核心系统架构武器库。

---

## 一、掌握度打卡总表

| # | 组件名称（面试黑话） | 本仓对应位置 | 抽查通关 |
| :--- | :--- | :--- | :--- |
| 1 | Single Source of Truth + Codegen（单一真理源代码生成） | [protocol.json](./contracts/protocol.json) · [gen_protocol.py](../tools/gen_protocol.py) | [ ] |
| 2 | Lease + Fencing Token（租约 + 单调防穿透令牌） | [arbiter.py](../edge-ros2/omni_gateway/arbiter.py) | [ ] |
| 3 | Fail-Fast & Fail-Closed（快速失败 + 故障向安全侧收敛） | [arbiter.py](../edge-ros2/omni_gateway/arbiter.py) · [safety_shield.py](../edge-ros2/omni_gateway/safety_shield.py) | [ ] |
| 4 | Immutable Snapshot + Short Critical Section（不可变快照缩小临界区） | [safety_shield.py](../edge-ros2/omni_gateway/safety_shield.py) | [ ] |
| 5 | Bounded Ring Buffer + Backpressure（有界环形缓冲 + 背压丢弃） | [blackbox_recorder.py](../ops-agent/ops_agent/blackbox_recorder.py) | [ ] |
| 6 | Write-Temp + Atomic Rename（写临时文件 + 原子替换） | [blackbox_recorder.py](../ops-agent/ops_agent/blackbox_recorder.py) | [ ] |
| 7 | Watchdog & Anti-False-Liveness（看门狗与防假活） | [gateway_core.py](../edge-ros2/omni_gateway/gateway_core.py) · [main.c](../firmware-zephyr/src/main.c) | [ ] |
| 8 | Bulkhead Isolation（舱壁隔离） | [docker-compose.rdkx5.yml](../docker/docker-compose.rdkx5.yml) · [check_all.py](../tools/check_all.py) | [ ] |

---

## 二、逐条精要（车祸现场 / 工作原理 / Trade-off / 抽查题）

### #1 Single Source of Truth + Codegen（单一真理源代码生成）
- **没它会出啥车祸**：C 端（M 核）和 Python 端（A 核）各自手写结构体，改一个字段宽度漏改另一边时，**两边编译全绿，一上真车字节错位乱窜**。
- **怎么 Work**：只允许编辑一份 JSON 契约，运行 `gen_protocol.py` 同时吐出 C 头文件（`__attribute__((packed))` + `_Static_assert`）与 Python `struct` 编解码；`check_all.py` 提交前自动重新渲染并逐字比对，防止手改漂移。
- **Trade-off**：代价是改协议要多敲一行生成命令并维护生成器；换来跨核/跨语言零字节错位。
- **Leader 抽查题**：*如果以后要在 CAN-FD 载荷里新增一个字段，如何确保 C 端编译阶段就能拦住超长越界？为什么不能只靠“两边口头对齐结构体”？*

### #2 Lease + Fencing Token（租约 + 单调防穿透令牌）
- **没它会出啥车祸**：跨容器用普通互斥锁，持锁方 OOM 被 `kill -9` 后永不解锁导致底盘死锁；或者旧控制源被踢后迟到 20ms 发出的旧速度覆盖掉当前接管指令。
- **怎么 Work**：每次发权绑定两样东西——**过期时间 TTL**（超时不续自动收回）+ **单调递增 `lease_id`**（Fencing Token，1→2→3…）；每次发速度必须验 `(owner, lease_id)`，旧令牌一律拒回 `ERR_INVALID_TOKEN`。
- **Trade-off**：代价是调用方必须定时续租并透传令牌；换来跨进程防死锁 + 彻底免疫前任迟到包穿透。
- **Leader 抽查题**：*普通进程内 `pthread_mutex` 和跨容器 `Lease` 的本质区别是什么？如果没有递增 `lease_id` 只有 TTL，会发生什么并发穿透事故？*

### #3 Fail-Fast & Fail-Closed（快速失败 + 故障向安全侧收敛）
- **没它会出啥车祸**：仲裁排等待队列导致 3 秒前过时速度突然出队撞墙；或者视觉 OOM 数据停留在 0.5 秒前的“前方 2.5m 无障碍”，护栏继续信旧数据导致盲开。
- **怎么 Work**：`Arbiter` 冲突立刻返回 `ERR_BUSY` 绝不排队（**Fail-Fast**）；外部观测带时间戳，断流超期或出现 `NaN`/负值一律全轴锁零 / 进急停（**Fail-Closed**）。
- **Trade-off**：代价是偶发网络/感知抖动时更容易保守停稳；换来物理世界绝对不失控。
- **Leader 抽查题**：*为什么 Web 后端最爱的“请求排队”放在机器人运动仲裁里是致命设计？`MANUAL` 松手后为什么退回 `IDLE_LOCKED` 而不是自动恢复 `SCRIPT`？*

### #4 Immutable Snapshot + Short Critical Section（不可变快照缩小临界区）
- **没它会出啥车祸**：高优 100Hz 线程抱着互斥锁算复杂几何限速，拖慢感知写入方；或者低优感知线程持锁期间被 OS 切走，引发**优先级反转**。
- **怎么 Work**（简化版 Linux RCU 思想）：传感器观测定义为只读不可变对象（`frozen=True`）；读方仅加锁 1 行拷走对象引用立刻放锁，在锁外慢慢算裁剪。
- **Trade-off**：代价是每次刷新观测多分配一个小只读对象；换来高优控制环持锁时间压缩到最小且无锁内阻塞。
- **Leader 抽查题**：*如果要在多核下把传感器读取临界区压到极短，为什么“锁内拷贝不可变指针、锁外计算”能降低优先级反转风险？*

### #5 Bounded Ring Buffer + Backpressure（有界环形缓冲 + 背压丢弃）
- **没它会出啥车祸**：无限队列遇到异常刷屏或写卡变慢时，几分钟内吃光 8GB 内存引发 Linux OOM Killer 随机杀进程。
- **怎么 Work**：环形缓冲同时卡死时间窗（`30s`）与字节上限（`64MB`），超线 `O(1)` 弹出队头最旧帧；后台落盘队列同样设硬上限，满时直接丢弃新转储并计数（**Backpressure**）。
- **Trade-off**：代价是极端故障风暴下可能丢弃最老帧或重复触发请求；换来观测模块自身永远不 OOM。
- **Leader 抽查题**：*黑匣子既按 `30s` 淘汰、为什么还要额外叠加 `64MB` 字节硬上限和单帧巨帧拒绝？*

### #6 Write-Temp + Atomic Rename（写临时文件 + 原子替换）
- **没它会出啥车祸**：直接 `open("meta.json", "w")` 写到一半设备掉电，磁盘上残留半截损坏 JSON，重启后 RCA 工具直接解析崩溃。
- **怎么 Work**：先写入同目录 `.xxx.tmp` → `flush()` 刷出缓冲 → 调用 `os.replace()`（对应 Linux `rename(2)` 系统调用）原子切换目录项指针。
- **Trade-off**：代价是瞬时多占一份文件空间；换来任何时刻掉电都不会出现半残正式文件。
- **Leader 抽查题**：*Linux 同目录下 `rename(2)` 为什么能保证断电要么见到旧文件要么见到完整新文件？跨文件系统移动能原子吗？*

### #7 Watchdog & Anti-False-Liveness（看门狗与防假活）
- **没它会出啥车祸**：单开一个空转线程每 10ms 往 M7 发心跳；当仲裁或护栏线程早已死锁卡死时，喂狗线程仍在欢快发包，导致 M7 以为系统健康永远不急停（**假活**）。
- **怎么 Work**：把“仲裁 + 护栏 + 发 `0x101` 心跳”合入同一个 `step()` 循环；`AI-Perception` 崩了照常发零速心跳（**策略 X**），网关自己死锁则心跳立刻断流，200ms 后 M7 硬切 `SAFE_STOP`（**策略 Y**）。
- **Trade-off**：代价是 `step()` 路径必须绝对轻、严禁任何磁盘或网络阻塞。
- **Leader 抽查题**：*什么叫“假活”？为什么说合并成单 `step()` 循环天生消灭了假活，但又倒逼我们必须做容器/IO 隔离？*

### #8 Bulkhead Isolation（舱壁隔离）
- **没它会出啥车祸**：视觉推理 OOM 或黑匣子突发写几十 MB 磁盘产生的 Page Cache / 调度抢占毛刺，直接传染给 100Hz 实时控制线程导致心跳抖动超标。
- **怎么 Work**：Docker `cpuset` 硬分核（Core 6-7 给 `RT-Gateway` + `SCHED_FIFO`，Core 2-5 给 `AI-Perception`，Core 0-1 低权重给 `Ops-Agent`）+ 独立 `shm_size` + `check_all.py` 静态禁止网关导入黑匣子模块。
- **Trade-off**：代价是空闲核心不能跨容器借调且跨容器多一层 IPC；换来最坏并发负载下实时核的确定性延迟边界。
- **Leader 抽查题**：*为什么限制 `cgroups` 核数和隔离 `shm` 后，还要把黑匣子写盘拆出 `RT-Gateway` 进程？Linux 页缓存回写（Dirty Page Writeback）是怎么拖垮同核/同进程实时性的？*

---

## 三、附录：C 开发者看本仓 Python 代码的 6 行翻译表

| 本仓 Python 写法 | 等价 C 语言概念 |
| :--- | :--- |
| `@dataclass(frozen=True)` | `const struct { ... }`（只读结构体） |
| `x: int \| None` | `int *x`（允许为 `NULL` 的可选指针） |
| `tuple[str, ...]` | 定长只读数组 |
| `with self._lock:` | `pthread_mutex_lock(&m); ... pthread_mutex_unlock(&m);`（出作用域自动解锁） |
| `deque.popleft()` | 环形队列头指针弹出最旧元素（O(1)） |
| `os.replace(tmp, target)` | POSIX `rename(tmp, target)` 原子改名系统调用 |
