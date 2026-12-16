# M1.2 STM32H723 `MCUboot` 双区签名与防变砖自动回滚实验包

> **隔离边界**：本目录所有配置（`sysbuild.conf`、`mcuboot_slot0.overlay`、`mcuboot_app.conf`）均以**外部叠加层**形式作用于冻结的 `firmware-zephyr/`，不改动生产固件目录内任何文件。

---

## 一、离线静态门禁与双槽回滚状态机校验（无需硬件）

```bash
python -B experiments/m1_2_mcuboot/mcuboot_rollback_verifier.py --verify-static --sim --json
```

该脚本自动完成 3 项硬门禁核查：
1. 解析 [nucleo_h723zg.overlay](../../firmware-zephyr/boards/nucleo_h723zg.overlay) 的 `&flash0` 四分区（`boot_partition 128KB`、`slot0_partition 384KB`、`slot1_partition 384KB`、`storage_partition 128KB`），校验 **128KB (`0x20000`) 扇区对齐**、无重叠与 `slot0 == slot1`；
2. 强制计算并锁死 `swap-move` 可用候选镜像体积上限：**`384KB - 128KB (搬移扇区) - 4KB (trailer) = 252KB (258,048 B)`**；
3. 仿真验证 `IDLE_LOCKED` 写入 `slot1`、`ACTIVE` 态拦截 OTA、未确认 (`BOOT_PENDING`) 触发看门狗自动 `REVERT` 回 Golden，以及 `boot_write_img_confirmed()` 后跨重启持久保留新版。

---

## 二、`west build --sysbuild` 统一编译、签名与烧录命令流

在仓库根目录执行（外部叠加层完全不修改 `firmware-zephyr/`）：

```bash
# 1. 使用外部 sysbuild.conf + mcuboot_app.conf + mcuboot_slot0.overlay 编译并自动签名
west build -b nucleo_h723zg --sysbuild firmware-zephyr -p -- \
  -DSB_CONF_FILE="$(pwd)/experiments/m1_2_mcuboot/sysbuild.conf" \
  -DEXTRA_CONF_FILE="$(pwd)/experiments/m1_2_mcuboot/mcuboot_app.conf" \
  -DEXTRA_DTC_OVERLAY_FILE="$(pwd)/experiments/m1_2_mcuboot/mcuboot_slot0.overlay"

# 2. 若使用量产/本地独立签名私钥（切勿提交进 Git），额外追加：
#   -DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE="/secure/keys/omni_ecdsa_p256.pem"

# 3. 一次性烧录 MCUboot (0x08000000) 与已签名 Golden Image 到 slot0 (0x08020000)
#    注意：开启 MCUboot 后严禁再向 ST-LINK U 盘拖入无头裸 zephyr.bin！
west flash

# 4. 核对 COM3 @ 115200 串口启动日志：
#    I: Starting bootloader
#    I: Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
#    I: Booting image from slot 0
```

---

## 三、坏固件注入与防变砖自动回滚实操步骤

按 [ADR-0003](../../docs/adr/0003-open-tradeoffs-proposal.md) 的两阶段确认门禁验收自动回滚：

1. **确认 Golden 基线已在 `slot0` 转正**：确保当前 `slot0` 镜像在本地硬件自检 + 收到 A 核合法 `0x101` 帧后已调用 `boot_write_img_confirmed()`（`image_ok = 1`）。
2. **构造“协议失联 / 未确认”坏固件**：在临时实验副本中故意把 `OMNI_CAN_ID_CMD_MOTION_HB` 改错或跳过 `boot_write_img_confirmed()`，按上节 `--sysbuild` 命令编译出已签名镜像 `build/firmware-zephyr/zephyr/zephyr.signed.bin`（确认体积 `<= 252KB`）。
3. **刷入 `slot1` 并置位 `TEST` 试跑标记**（二选一）：
   - 方式 A（实机 OTA）：在 `IDLE_LOCKED` 态通过 CAN-FD `0x301`（`OTA_BEGIN / OTA_CHUNK / OTA_COMMIT`）写入 `slot1` 并触发 `boot_request_upgrade(BOOT_UPGRADE_TEST)`；
   - 方式 B（台架注入）：使用 `imgtool sign --pad` 生成带 `TEST` trailer 的镜像，仅向 `slot1` (`0x08080000`) 烧写：
     ```bash
     STM32_Programmer_CLI -c port=SWD -w build/firmware-zephyr/zephyr/zephyr.signed.bin 0x08080000
     ```
4. **两次复位观测零人工救砖回滚**：
   - **第 1 次复位**：MCUboot 执行 `swap-move` 将坏固件换入 `slot0` 启动（`swap_type=TEST`, `image_ok=0`），固件因无法完成 A 核握手停留在 `BOOT_PENDING`；
   - **看门狗 / 超时触发第 2 次复位**：MCUboot 检测到 `slot0` 仍未确认（`image_ok != 1`），自动执行反向 `REVERT` 将原 Golden Image 换回 `slot0`；
   - **串口与总线验收**：`COM3` 恢复打印 Golden 版本号，`0x101 / 0x201` 100Hz 闭环自动恢复。

---

## 四、4 通道 24MHz 逻辑分析仪接法与实测抓波指南

对照 [case-02-m7-canfd-mcuboot-dcache-plan.md](../../docs/profiling/case-02-m7-canfd-mcuboot-dcache-plan.md) 使用 4 通道接入：

| 通道 | 目标引脚 | 信号含义 | 观测与抓波重点 |
| :---: | :--- | :--- | :--- |
| **`CH0`** | `PD1` | `FDCAN1_TX` (3.3V TTL) | 核对 MCUboot 正常/回滚后 M7 恢复发出的 `0x201` 遥测帧、仲裁段 `1Mbps` 与 BRS 切换点 |
| **`CH1`** | `PD0` | `FDCAN1_RX` (3.3V TTL) | 与 `CH0` 对照验证总线 ACK 应答及 A 核 `0x101` / `0x301` 下行脉冲 |
| **`CH2`** | 空闲调试 GPIO（如 `PB0`） | `Thread_Ctrl` `100Hz` 节拍翻转 | 测量 `10ms` 周期脉冲间隔 Min/Avg/Max 抖动，验证双区重定位与回滚后实时性无退化 |
| **`CH3`** | `PB14` | 板载红灯 / `SAFE_STOP` 急停信号 | 抓取断线或坏固件触发看门狗拉高 `PB14` 的绝对时刻，与最后一帧 `PD0` 对减验证 `200ms~215ms` 响应窗口 |

> **24MHz 采样率提示**：24MHz 在 CAN-FD `5Mbps` BRS 数据段仅约 `4.8x` 过采样，PulseView 协议解码建议先在 `1M / 2M` 验通仲裁与 ACK，再切回 `1M / 5M` 重点测量 `CH2` 节拍抖动与 `CH3` 看门狗响应边沿；CAN-FD 报文内容抓包以 `RDK X5` 侧 `candump -ta -x can0` 为准。

---

## 五、Design Trade-offs：`swap-move` vs `swap-scratch`（STM32H7 128KB 扇区约束）

| 维度 | `swap-move`（本方案选用） | `swap-scratch`（备选淘汰） |
| :--- | :--- | :--- |
| **分区布局开销** | **无需独立 `scratch` 分区**：`boot(128K) + slot0(384K) + slot1(384K) + storage(128K) = 1024KB` | 必须额外割出 1 颗 **128KB `scratch` 分区**，1MB Flash 仅剩 `640KB` 给双槽（`slot0/1` 被压到 `256KB` 或不对称） |
| **可用镜像上限** | **`252KB`**（384KB 扣除末尾 1 个 128KB 搬移扇区与 4KB trailer） | 若 `slot0/1` 各 256KB 则上限约 `252KB`，且丧失 128KB 扇区整数倍对称弹性 |
| **Flash 磨损均衡** | 扇区级逐个搬移，无单一热点扇区 | 所有交换数据反复擦写同一个 `scratch` 扇区，加速局部磨损 |
| **代价与推翻条件** | 升级换槽需多做一轮扇区搬移（耗时略增），且应用镜像硬上限锁死 **`252KB`**；若后续引入重型算法/协议栈突破 `252KB`，需推翻重选：改挂外部 QSPI Flash 存放 `slot1`，或降级为无回滚的 `overwrite-only` 模式。 | 仅在擦除粒度极小（如 4KB 扇区）且不缺 Flash 容量时考虑。 |
