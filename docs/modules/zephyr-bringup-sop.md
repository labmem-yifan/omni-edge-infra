# 通用 MCU / Zephyr Board Bring-up 理论与实战 SOP 手册

> **适用对象**：第一次接触嵌入式 Bring-up（起板/点亮）的开发者，或从传统车企库函数/CubeMX 转向 **Zephyr RTOS / 设备树（DeviceTree）体系** 的工程师。  
> **阅读目标**：看完后不仅能听懂“怎么把一块哑巴板子点活”，更能**照着同一套 6 步 SOP 独立完成绝大多数新开发板的 Bring-up**，并在报错时一眼知道“缺什么、去哪本手册/哪个文件查”。  
> **实证样本**：本文每一步均附有本项目 **`NUCLEO-H723ZG`（STM32H723ZGT6, Cortex-M7 @ 550MHz）** 于 `2026-12-12` 晚间真机首启的真实操作与实测输出。

---

## 一、Bring-up 底层理论：一块 MCU 从通电到 `main()` 到底经历了什么？

很多人觉得 Bring-up 神秘，是因为上电后 `main()` 还没执行时，芯片已经悄悄干完了一大堆底层准备工作。不管用裸机、FreeRTOS 还是 Zephyr，**任何一颗单片机从断电到跑起业务代码，物理上都逃不开以下 5 层初始化链条**：

1. **第 1 层：供电、复位与调试链路（Power & Debug）**
   - 芯片的所有 VDD/VDDA 引脚拿到稳定电压（如 `3.3V`），外部或内部复位电路拉高 `NRST` 释放 CPU；调试器（如 ST-LINK / J-Link）通过 `SWDIO + SWCLK` 两根线接管芯片，负责把二进制程序写进 Flash，并通过虚拟串口把芯片的印刷打印传回电脑。
2. **第 2 层：时钟树配置（Clock Tree —— 芯片的心脏）**
   - 单片机上电默认跑在内部低速 RC 振荡器（比如 STM32 上电默认 HSI 64MHz 或更低，精度差且无法满足高速 CAN-FD 采样要求）。
   - 必须把外部或调试器提供的精准基准晶振（`HSE`，例如 `NUCLEO-H723ZG` 上由 ST-LINK 提供的 `8 MHz` 时钟），经过 **PLL（锁相环倍频器）** 倍频到 CPU 额定主频（如 **`550 MHz`**），再分频喂给总线（`HCLK 275MHz`、`APB 137.5MHz`）以及**外设专用内核时钟**（比如给 `FDCAN1` 单独配一颗精准的 `80 MHz` `PLL2_Q` 时钟）。
   - **铁律**：时钟没开或频率算错，外设寄存器压根不工作，或者串口打出一堆乱码。
3. **第 3 层：引脚复用与电气属性（Pinmux / `pinctrl` —— 芯片的嘴与手）**
   - 芯片外面只有一百多个金属引脚，但芯片内部有几十个外设（UART、CAN、SPI、Ethernet），因此**每一个物理引脚都身兼多职（复用功能 AF0~AF15）**。
   - 必须查手册把特定引脚切换到正确复用模式，例如把 `PD8/PD9` 切成 `USART3` 串口、把 `PD0/PD1` 切成 `AF9` 接入 `FDCAN1`、把 `PB0` 切成普通推挽输出接绿灯。
4. **第 4 层：启动地址、内存映射与外设驱动（Memory Map & Peripherals）**
   - 链接脚本必须告诉编译器：“代码放在片上 Flash 的哪个物理起始地址（无 Bootloader 时通常是 `0x08000000`；上了 `MCUboot` 后应用区要往后挪到 `slot0` 如 `0x08020000`）？”
   - 然后外设驱动往控制器寄存器写入波特率、帧格式、硬件过滤器，并打开 NVIC 中断号。
5. **第 5 层：RTOS 内核与业务线程（Kernel & `main()`）**
   - 初始化内核滴答定时器（`SysTick`）、创建空闲线程与业务线程，最后才把接力棒交到你写的 `main()` 函数手里。

---

### Zephyr 是怎么替代传统“手写几千行 `HAL_Init()`”的？—— **三权分立机制**

传统单片机写法是把“引脚号、时钟分频、功能开关、业务逻辑”全揉在 C 代码里；而现代 Zephyr / Linux BSP 用**三件分工极清的工具**在**编译期**把上面 1~4 层全自动化（**零运行期额外开销**）：

| 机制 | 对应的文件 | 核心职责（类比理解） | 最终编译产物 |
| :--- | :--- | :--- | :--- |
| **1. DeviceTree（设备树）** | `芯片.dtsi` + `板子.dts` + **你的 `.overlay`** | **硬件拓扑图纸**：描述芯片有什么外设、晶振几 MHz、哪个引脚接哪、Flash 怎么分区 | 编译期生成 C 宏头文件 `devicetree_generated.h` 与合并总图 `zephyr.dts` |
| **2. Kconfig（功能开关）** | `板子_defconfig` + **你的 `prj.conf`** | **驱动裁剪清单**（类似车企 BSW 开关）：决定编译哪些 C 驱动与内核组件（如 `CONFIG_CAN=y`、`CONFIG_GPIO=y`） | 编译期生成 `autoconf.h` 与总开关表 `.config` |
| **3. `SYS_INIT` 自动初始化链** | Zephyr 内核与驱动内部声明 | **编译期自动排队启动**：不用在 `main()` 里调 `MX_xxx_Init()`，驱动会按优先级在进 `main()` 前自动读取设备树宏完成硬件配置 | 汇编启动后依次跑完：`PRE_KERNEL_1`（时钟/串口）→ `PRE_KERNEL_2`（SysTick）→ `POST_KERNEL`（GPIO/CAN）→ **`main()`** |

> **关键认知**：做 Zephyr 开发板的 Bring-up，**80% 的工作不是写 C 代码，而是读懂官方 `.dts` 缺了什么，然后写一份几十行的 `.overlay` + `prj.conf` 把缺失的时钟、引脚和驱动开关补齐！**

---

## 二、通杀绝大多数开发板的 6 步 Bring-up 通用 SOP

以后拿到任何一块陌生开发板（ST、NXP、TI、ESP32、Nordic 都适用），严格按下面 6 步顺序推进，**绝不跳步**：

### Step 1：物理安全与调试口通断确认（先不接任何外设线！）
- **动作清单**：
  1. **撤走防静电袋**：防静电袋表层导电，严禁垫着板子通电；
  2. **查供电跳线帽（Jumper）**：核对板卡说明图确认当前是从调试器 USB 供电还是外部 VIN 供电；
  3. **找对调试 USB 口**：很多开发板有两个 USB 口——**`ST-LINK / J-Link / UART` 调试口**（连电脑烧录+看日志） vs **`User USB OTG`**（板子芯片自己的 USB）；第一次只插调试口；
  4. **看主机识别结果**：确认电脑设备管理器出现调试器、虚拟串口（`COMx` / `/dev/ttyACMx`），如果是 Nucleo/DAPLink 板卡会弹出虚拟 U 盘。
- **本项目真机落地（`NUCLEO-H723ZG`）**：
  - 撤掉银色防静电袋；确认左上角 `JP2` 跳线处于出厂默认的 `STLINK` 档；
  - 插入左上角紧挨 `STLINK V3` 的 Micro-USB（而非右下角蓝键旁的 User USB）；
  - Windows 成功识别 **`G:\ (NOD_H723ZG)`**（1MB Flash 虚拟盘）与 **`COM3`（STLink Virtual COM Port）**。
- **过关标准**：主机识别串口与烧录器、板上电源灯常亮且无异常发热。

---

### Step 2：摸清官方基线与硬件原理图（绝不闭门造车）
- **动作清单**：先打开 Zephyr 源码树中的板级目录 `zephyr/boards/<厂商>/<板名>/<板名>.dts`，同时对照开发板官方 **User Manual（用户手册，如 ST 的 `UM2407`）**，盘点出 4 张底牌：
  1. **外部时钟源是什么频率**？（如 `clk_hse` 是 8MHz、12MHz 还是 25MHz？）
  2. **Console 调试串口默认挂在哪个外设和引脚**？（波特率是多少？）
  3. **板载 LED / 按键引脚在哪**？（给下一步做最直观的活着证据）
  4. **你需要的外设官方配好了吗**？（有没有 `&fdcan1`、`&spi1`？若官方 `.dts` 里没写，就是你需要在 `.overlay` 里补的缺口！）
- **本项目真机落地**：
  - 查阅 `zephyr/boards/st/nucleo_h723zg/nucleo_h723zg.dts` 瞬间摸清底牌：
    - 时钟：`clk_hse` = `8 MHz`（`hse-bypass`，ST-LINK 输入），`pll` 将主频拉至 `550 MHz`；
    - 串口：`zephyr,console = &usart3`（`PD8=TX, PD9=RX`, `115200 8N1`）；
    - LED：`led0 = &green_led (PB0)`、`led1 = &yellow_led (PE1)`、`led2 = &red_led (PB14)`；
    - **重大发现**：官方板级文件里**压根没配 `&fdcan1` 和 `&pll2`**（但在兄弟板 `nucleo_h743zi.dts` 里有现成标准写法）！

---

### Step 3：计算时钟树与配置引脚复用（Pinmux）
- **动作清单**：
  1. **查芯片可复用引脚表**：去 Zephyr HAL 模块目录找对应芯片的 `*-pinctrl.dtsi`（如 `modules/hal/stm32/dts/st/h7/stm32h723zgtx-pinctrl.dtsi`），查出你的目标外设支持哪几组引脚；
  2. **避开板载冲突引脚**：对照官方 `.dts` 和 User Manual 的焊锡桥（Solder Bridge）表，确认你选的引脚没有被板上 Ethernet、SPI、USB 占走（例如 Nucleo 上 `PA11/PA12` 连了 USB OTG，所以 CAN1 必须避开 `PA11/PA12` 而选 **`PD0/PD1`**）；
  3. **算准外设专用时钟**：确认外设所选时钟源（如 `FDCAN_SEL`），保证算出来的频率能被目标波特率整除，消除采样点偏移。
- **本项目真机落地（[nucleo_h723zg.overlay](../../firmware-zephyr/boards/nucleo_h723zg.overlay)）**：
  - 引脚选定：`pinctrl-0 = <&fdcan1_rx_pd0 &fdcan1_tx_pd1>;`（ST Zio 排针引出，无冲突）；
  - 时钟算账（基于 `8 MHz` HSE）：
    $$\text{PLL2\_Q} = \frac{8\text{ MHz}}{\text{div-m}(4)} \times \text{mul-n}(120) \div \text{div-q}(3) = 80\text{ MHz}$$
    `80 MHz` 刚好被 `1 Mbps`（80 TQ）和 `5 Mbps`（16 TQ）整除，采样点 `87.5% / 75.0%` 零误差！

---

### Step 4：核对启动地址与内存分区（Flash / Bootloader / RAM）
- **动作清单**：
  1. 确认当前是否已经刷入了 Bootloader（如 `MCUboot`）；
  2. **未刷 Bootloader 时**：绝对不要把 `zephyr,code-partition` 指到 `0x20000` 之类的后半段分区，必须让链接脚本从 Flash 物理起始地址（如 `0x08000000`）生成向量表；
  3. **引入 Bootloader 后**：Bootloader 独占首块扇区（如 `boot_partition @ 0x0`），应用程序才通过独立 overlay 切到 `slot0_partition`；
  4. 编译后养成习惯读一遍内存账本：`FLASH`、`RAM`、`DTCM`、`ITCM` 是否超限、有没有冗余占用。
- **本项目真机坑与实测**：
  - 事先预留的 `.overlay` 一度写了 `zephyr,code-partition = &slot0_partition;`，我们在第 1 拍直烧 `G:\` 前及时注释掉它，使固件从 `0x08000000` 直启；
  - 实测编译内存占用：`FLASH: 44368 B / 1 MB (4.23%)`，`RAM: 14592 B / 320 KB (4.45%)`。

---

### Step 5：最小可观测固件点火（先“会说话、会闪灯”，再谈业务）
- **动作清单**：写一个极简点火固件（不要一上来塞几百行复杂控制）：
  1. 开串口日志 `CONFIG_LOG=y` + `CONFIG_LOG_MODE_IMMEDIATE=n`（用缓冲日志，别让打印卡死实时周期）；
  2. 在 `main()` 里打印开机横幅，并**显式检查目标外设每个初始化 API 的返回值**（`device_is_ready()`、`can_set_mode()`、`can_start()`、`can_add_rx_filter_msgq()`），哪怕出错也要把错误码打出来；
  3. 主循环或周期线程**每秒打 1 行心跳计数 + 翻转 1 颗板载绿灯 `led0`**，若进入安全停机状态则点亮红灯 `led2`；
  4. 启用 `CONFIG_THREAD_ANALYZER=y`，每 10 秒打印一次各线程栈高水位和 CPU 周期。
- **本项目真机实测结果（`COM3 @ 115200`）**：
  - 开机打出 `*** Booting Zephyr OS build 57da87f98cc4 ***` 与 `omni-edge-infra M-core P0 booted (watchdog=200ms, rx_filters=0/1)`；
  - 随后从 `00.991s` 到 `11.991s` 连续 12 秒稳稳输出 `ctrl 100Hz alive: ticks=100..1200`，零毫秒漂移，且 `ctrl_tid` 栈水位仅 `504 / 2048 B (24%)`、`idle` CPU 占 `97%`。

---

### Step 6：外设物理连通与对抗验证（下一拍 M1.2 实操执行）
- **动作清单**（切忌一通电就盲连物理总线）：
  1. 核对双方**逻辑电平**（3.3V vs 5V，绝对禁止 5V TX 直接灌入不耐压 3.3V IO）；
  2. 核对**收发器接线与共地**：MCU `TX→收发器TXD`、`RX→RXD`（**交叉还是直连看收发器丝印！**）、总线侧 `CAN_H↔CAN_H`、`CAN_L↔CAN_L`、以及**三方共地 `GND`**；
  3. 核对**终端电阻**：CAN-FD 1M/5Mbps 高速段必须在总线物理两端各挂 120Ω 终端电阻（合阻约 60Ω）；
  4. **先测正常通信，再做破坏性测试**（如手动拔掉物理 CAN 线验证 200ms 看门狗变红灯 `SAFE_STOP`、用逻辑分析仪抓差分/逻辑波形、注入损坏镜像验证 `MCUboot` 回滚）。

---

## 三、“卡住了怎么办？”Bring-up 排障速查表

当你自己起一块新板子卡在某一步时，对照现象直接按表找对应文件查原因：

| 你遇到的症状 | 大概率缺什么 / 错在哪 | 马上去看什么文件 / 工具 | 怎么一步验证或定位 |
| :--- | :--- | :--- | :--- |
| **1. 插 USB 电脑完全没反应 / 没串口也没盘符** | 线只是充电线（缺 D+/D-）；插错成 User USB 口；供电跳线帽选错 | 开发板 **User Manual**（跳线帽表与接口图） | 换一根确定能传数据的 USB 线；核对调试口丝印（如 `STLINK`）与电源跳线 `JP2` |
| **2. CMake / DTS 编译报错（`undefined node` / `required property missing`）** | 引脚名写错、漏了 `pinctrl-0`、或芯片/板级 `.dts` 根本没定义该节点 | 编译目录下 `build/zephyr/zephyr.dts` + HAL 的 `*-pinctrl.dtsi` + 绑定文件 `dts/bindings/<外设>/*.yaml` | 打开 `zephyr.dts` 看你写的 `.overlay` 有没有合并进去；去 `*-pinctrl.dtsi` 搜索准确的引脚节点名 |
| **3. 拖入 U 盘烧录后报 `FAIL.TXT` 或串口一个字都没有** | ① 编译目标选错板子；② 镜像链接地址写成了 `slot0 (0x20000)` 但片上没刷 Bootloader；③ 时钟树 `HSE`/`PLL` 配炸卡死在 `SystemClock_Config` | `build/zephyr/.config` + `build/zephyr/zephyr.dts` 里的 `chosen` 与 `&clk_hse`/`&pll` | 确认 `zephyr,code-partition` 没指错位置；查看板子实际晶振频率是否与 `.dts` 一致；拿裸机 `blinky` 例程交叉对比 |
| **4. 串口能打印，但全是一堆乱码 `▒▒▒`** | 波特率不匹配，或 `clk_hse` 基准频率设错导致所有分频全偏 | `build/zephyr/zephyr.dts` 中的 `&usartX { current-speed = ... }` 与 `&clk_hse` | 串口工具强制切 `115200 8N1`；若仍乱码，核对 `.dts` 里 `HSE` 频率与板载晶振是否差了倍数（如 8M vs 25M） |
| **5. 跑进 `main()` 但 `device_is_ready(dev)` 返回 false** | 驱动开关 `CONFIG_XXX=y` 没开；外设缺少时钟节点 `clocks = ...`；或者设备树里忘了写 `status = "okay";` | `build/zephyr/.config`（搜索你的驱动宏）+ `build/zephyr/zephyr.dts` | 先在 `.config` 搜对应 `CONFIG_CAN` / `CONFIG_GPIO` 是否为 `y`；再去 `zephyr.dts` 看该外设节点 `status` 是 `"okay"` 还是 `"disabled"` |
| **6. 驱动就绪了但发不出数据 / 收不到包** | 引脚冲突被别的外设抢占；`RX/TX` 接反；对端速率或采样点不一致；缺少共地 `GND` 或终端电阻 `120Ω` | 开发板 **Schematic 原理图 / UM 引脚冲突表** + **逻辑分析仪 / 万用表** | 先用逻辑分析仪夹住 MCU 的 `TX` 引脚看有没有波形发出：有波说明 MCU 内部全对（问题在外部收发器/线缆），没波查 Pinmux 冲突 |
| **7. 跑几秒突然死机 / 进 HardFault** | 线程栈分配太小溢出了；ISR 里调了阻塞 API；指针强转未对齐字节引发对齐异常 | 串口 `Fatal error` 地址 + `CONFIG_THREAD_ANALYZER=y` + `arm-zephyr-eabi-addr2line` | 用 `addr2line -e zephyr.elf <pc地址>` 秒定位崩在哪一行 C 代码；把栈调大一倍看 `unused` 裕度 |
| **8. 上了 `MCUboot` 后重启进不去新固件或死循环** | 镜像没带 `MCUboot` 头部签名（烧成了裸 `zephyr.bin` 而非 `zephyr.signed.bin`）；分区未按 Flash 物理擦除块对齐 | `flash0` 固定分区表 + 芯片 Reference Manual 的 Flash 扇区表（如 STM32H7 必须 **128KB** 对齐） | 用 `west build --sysbuild` 统一编译并烧录 `signed` 镜像，核对各分区起始地址与大小是否为擦除粒度的整数倍 |

---

## 四、Design Trade-off 与“遇到纯自研裸板”怎么扩展

### 1. Zephyr DeviceTree 体系 vs 传统 CubeMX / 手写寄存器
- **选型理由**：在多硬件平台演进场景（如 `STM32H7` ↔ 未来其他 MCU）下，把硬件描述剥离到 `.overlay` 可以做到上层业务代码（[main.c](../../firmware-zephyr/src/main.c)）**零修改复用**。
- **付出代价**：配置链路变深（`.dtsi` → `.dts` → `.overlay` → 宏头文件；`defconfig` → `prj.conf` → `.config`），一旦配错不会像 C 代码那样直接报“第几行函数调用错”，必须学会看 `build/zephyr/zephyr.dts` 和 `.config` 这两张“编译后最终图纸”。
- **何时不该用 Zephyr**：若产品只是几毛钱的 8 位/极小 Flash（16KB 以下）单片机、只闪个灯读个按键，直接裸机寄存器的开发成本和体积远低于上 Zephyr。

### 2. 如果以后进公司面对的是一块“官方目录里根本没有的自研 PCB”怎么办？
这套 6 步 SOP 依然 90% 通用，你只需要在 **Step 2** 多做 2 件事：
1. 在 `zephyr/boards/` 里找一颗**完全相同 SoC 型号**（如同样是 `STM32H723ZGT6`）的官方开发板目录，复制一份改名为自家板名（定制板级目录）；
2. 拿着自家硬件工程师画的 **原理图 PDF**，把官方 `.dts` 里的 4 个东西逐项改成自家连线：**① 晶振真实频率与是否 bypass、② 调试串口号和引脚、③ 电源芯片/PHY 复位脚、④ 删掉官方板有但自家板没焊的外设节点（改成 `disabled`）** —— 之后 Step 3~Step 6 完全照本手册跑完即可！
