# ADR-0003: 开放系统架构权衡拍板草案（MCUboot / 黑匣子 / SHM 隔离）

## 状态
Proposed（待用户审阅拍板后转为 Accepted）

## 背景
在 `docs/architecture.md` 第八章留存了 3 项影响跨核固件升级可靠性、极值掉电取证与零拷贝容器隔离的系统级开放权衡。本文档结合 `RDK X5 (8GB)` 实机环境与 `NUCLEO-H723ZG (STM32H723)` 物理约束，完整给出各选项的工程代价、边界参数与可验证验收判据，供 M1.2 / M2 阶段最终拍板。

---

## 决策点 1：`MCUboot BOOT_PENDING` 确认权边界

- **问题描述**：`STM32H723` 刷入新固件首次启动处于 `BOOT_PENDING` 状态，若不在窗口期内调用 `boot_write_img_confirmed()`，下次复位将自动回滚。确认权应该完全由 M 核自决，还是必须等收到 A 核合法心跳？
- **物理与 Flash 约束**：
  - `STM32H723ZG` 片上 Flash 擦除最小粒度为 **128KB**，已在 `nucleo_h723zg.overlay` 划分：`boot_partition (128KB @ 0x0)`、`slot0_partition (384KB @ 0x20000)`、`slot1_partition (384KB @ 0x80000)`、`storage_partition (128KB @ 0xe0000)`；
  - 采用 MCUboot `swap-move` 模式无需额外占用 128KB 独立 `scratch` 分区，同时保留完整防变砖回滚能力，但 **`swap-move` 需在 `slot0` 末尾保留 1 个完整 128KB 擦除扇区用于搬移腾挪**，因此 3 扇区 (`384KB`) 的实际可用镜像硬上限为 **`(3 - 1) × 128KB - trailer ≈ 252KB`**（总槽位约 `256KB` 扣减 MCUboot header/swap status/trailer）。
- **备选方案**：
  1. **纯 M 核本地自检确认**：只要 FDCAN 控制器初始化成功 + 100Hz `Thread_Ctrl` 空跑 3 秒无硬错即确认；
     - *缺点*：若新固件存在协议版本号/CRC 算法错位导致永远无法与 A 核通信，本地自检照样通过，形成“无法遥控的合法固件”。
  2. **强依赖 A 核首帧心跳确认**：必须收到 A 核合法 `0x101` 或 `OTA_COMMIT` 才确认；
     - *缺点*：若运维同时升级 A 核系统导致 RDK X5 重启耗时超过 M 核确认窗口，会把正常 M 核固件误回滚。
  3. **推荐方案——两阶段门禁（Local Self-Test + 300s 宽窗口 A-Core 握手）**：
     - Phase A：上电后 M 核运行 `3s` 本地硬件自检（PLL2/FDCAN/Zbus/LED GPIO 无错）并进入允许接收通信的 `BOOT_PENDING` 态；
     - Phase B：拉宽 A 核通信等待窗口至 `300s`（足够 RDK X5 冷重启 + 容器拉起），收到首条合法 CRC16 校验通过的 A 核帧（`0x101` 或 `0x301`）后立即调用 `boot_write_img_confirmed()` 永久转正；若故意埋入错 CAN ID / 坏 CRC 导致 300s 内无法建链并触发看门狗/复位，MCUboot 自动回滚上一版 Golden Image。
- **验收判据**：故意刷入错误协议版本号的镜像进 `slot1` 触发 `TEST` 升级后，验证 2 次复位内自动回滚至 `slot0` 原固件且能恢复 `0x101/0x201` 100Hz 闭环。
- **何时推翻**：仅在独立脱离 A 核的纯单板台架测试期间，通过独立编译开关允许纯本地确认；若应用镜像体积突破 **`~252KB`**（3 扇区 `swap-move` 净上限），需切向外部 QSPI Flash 或改为无回滚 `overwrite-only`。

---

## 决策点 2：触发式黑匣子极端断电持久化策略

- **问题描述**：常规内存环形缓冲在平时做到零写卡开销，但如果机器人在运行中遭遇整机突然掉电或 Linux Kernel Panic，内存里的前 30s 数据会蒸发。
- **时序与 IO 账本**：
  - `Ops-Agent` 内存环硬上限为 `64MB`（`30s` 滚存），而消费级 TF 卡持续随机小块写入寿命短且容易触发内核脏页回写（`pdflush/kworker`）引发全系统 IO 阻塞；
  - 单次故障触发落盘（30s 预触发 + 10s 后置，约 `5~20MB` `.mcap` + `meta.json`）通过同目录 `.tmp` 写入 → `file.flush()` + `os.fsync(fd)` → `os.replace()` + 目录 `fsync` 保证原子切换。
- **备选方案**：
  1. **持续直写磁盘循环文件**：任何 100Hz 数据直写 TF 卡；
     - *缺点*：极快磨穿 TF 卡寿命，且突发内核 pagecache flush 造成 IO 毛刺。
  2. **推荐方案——分层策略（P1–P4 纯内存环 + 原子重命名；P5 装车靠双轨守护提前有序落盘）**：
     - P1–P4 阶段在 `Ops-Agent` 中采用 `RollingRingBuffer`（硬上限 `64MB`）+ 触发后 `.tmp` → `os.replace` 原子落盘，零日常写卡；
     - P5 实体小车依靠独立双电源轨与 M7 `Thread_Pwr`（检测动力轨欠压瞬间保持算力轨延时 `15s`）发 `PRE_SHUTDOWN` 通知 `Ops-Agent` 主动执行 `flush_pending()` 后再回发 `SHUTDOWN_ACK` 安全下电，兼顾 TF 卡寿命与掉电不丢取证包。
- **验收判据**：模拟故障触发或 `PRE_SHUTDOWN` 时，即使在写入中途强制异常中止，正式目录中绝不出现半截损坏 JSON/MCAP；旧正式文件保持完整可读。
- **何时推翻**：若未来切换为带硬件掉电保护电容（PLP）的工业级 NVMe/SSD，可直接启用小容量 `mmap` 循环日志分区，将极端 Kernel Panic 丢失窗口压至毫秒级。

---

## 决策点 3：容器间 `/dev/shm` 独立配额与共享内存隔离

- **问题描述**：`AI-Perception` 内部使用 `TROS.B`（`hbm_img_msgs` 基于共享内存/ION 零拷贝传递图像），而 `RT-Gateway` 与 `Ops-Agent` 需要严格隔离防 OOM 传染与实时锁竞争。
- **容器隔离与内存锁定约束**：
  - `docker-compose.rdkx5.yml` 规划：`rt-gateway`（Core `6-7`, `512m`, `shm_size: 64m`）、`ai-perception`（Core `2-5`, `3g`, `shm_size: 512m`）、`ops-agent`（Core `0-1`, `1g`, `shm_size: 128m`, `cpu_shares: 256`）；
  - **重要工程补丁约束（已在四视角审计中校准 `mm/mlock.c` 语义）**：`rt-gateway` 若在容器内执行 `mlockall(MCL_CURRENT | MCL_FUTURE)` 与 `SCHED_FIFO`，除 `cap_add: SYS_NICE` 外，受 Docker 默认 `64KB` `RLIMIT_MEMLOCK` 限制，`mlockall()` 将返回 `EPERM/ENOMEM`；由于 Linux 内核 `mm/mlock.c` 中 **`CAP_IPC_LOCK` 会直接跳过 `RLIMIT_MEMLOCK` 检查**，配置 `IPC_LOCK` + `ulimits.memlock: -1` 会使进程失去锁内存硬上限保护，因此推荐**优先配置有界 `ulimits.memlock: 268435456`（`256MB`）而不额外授予 `CAP_IPC_LOCK`**（仅当宿主机 `dockerd` 禁止无 cap 抬升 rlimit 时，才退回 `cap_add: IPC_LOCK` 并严格依赖 `mem_limit: 512m` 兜底）；同时建议所有容器加设 `pids_limit` 防 fork/线程泄漏拖垮宿主机。
- **备选方案**：
  1. **全容器共享宿主机 `--ipc=host`**：配置最简单；
     - *缺点*：违背三容器舱壁隔离原则，视觉进程内存或 shm 泄漏直接撑爆宿主机与 `RT-Gateway` 的 `/dev/shm`。
  2. **推荐方案——容器各自独立 `shm_size` 配额，跨容器只走轻量桥接**：
     - `AI-Perception`：独享 `shm_size: 512m` + 仅向其挂载 `/dev/ion`、`/dev/bpu`、`/dev/video*`（满足 `RDK GS130W` 双目图像容器内零拷贝），**绝不暴露给 `RT-Gateway`**；
     - `RT-Gateway`：严格限制 `shm_size: 64m`，不参与任何大图像零拷贝；仅接收轻量级结构化数值（如 `min_dist_m`、目标 3D 坐标，每帧几十字节）；
     - `Ops-Agent`：限制 `shm_size: 128m` 并承载 `blackbox_dumps` 磁盘挂载卷，确保写盘脏页和容器重启只影响 Core `0-1`。
- **验收判据**：在 10 TOPS BPU 满载下执行 `docker kill -s SIGKILL omni_ai_perception` 或触发 `3GB` 容器 OOM 时，`omni_rt_gateway` 的 `100Hz` 心跳波动仍满足 `case-01` 建立的实时抖动上界，不发生容器级联重启。
- **何时推翻**：若未来确认需要 `Ops-Agent` 在黑匣子中直接录制原始高清双目视频帧，仅允许在 `AI-Perception` 与 `Ops-Agent` 之间建立独立的只读定向共享卷/FastDDS SHM 通道，**严禁拉进 `RT-Gateway`**。
