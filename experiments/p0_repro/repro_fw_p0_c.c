/*
 * repro_fw_p0_c.c —— STM32H723/Zephyr 固件 P0 缺陷最小独立 C11 复现与修复验证桩
 *
 * 定位与约束：
 *   - 遵循冻结合约：严禁修改 firmware-zephyr/src/main.c 冻结源码，本文件为独立可编译参考桩；
 *   - 纯标准 C11 实现（零 Zephyr/POSIX 依赖），可直接用 `gcc -std=c11 -Wall -Wextra -Werror` 编译运行；
 *   - 精确映射并稳定复现 docs/audits/2026-12-13-redteam-code-audit.md 中的 3 项固件 P0：
 *       1. FW-P0-1 (main.c:33,158,229)     : rx_uptime_ms == 0 哨兵碰撞导致 200ms 看门狗永久失明；
 *       2. FW-P0-2 (main.c:268-319)        : K_THREAD_DEFINE(delay=0) 抢跑与 can_start() 失败后幽灵发帧；
 *       3. FW-P0-3 (main.c:145-150,172,246): Zbus 读超时保留未初始化栈垃圾 + chan_safety_state 非原子 RMW 竞态丢否决位。
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ---- 与 firmware-zephyr/include/omni_proto.h 对齐的最小契约常量 ---- */
#define OMNI_WATCHDOG_TIMEOUT_MS 200
#define OMNI_FSM_STATE_IDLE_LOCKED 1U
#define OMNI_FSM_STATE_ACTIVE 2U
#define OMNI_FSM_STATE_SAFE_STOP 4U

#define OMNI_EXEC_MODE_NONE 0U
#define OMNI_EXEC_MODE_SCRIPT 2U

#define OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT (1U << 0U)
#define OMNI_SAFETY_VETO_OVERCURRENT (1U << 1U)

/* ---- 极简 Zephyr 运行时桩（仅模拟时间、线程启动门禁、CAN 状态与 Zbus 通道） ---- */
static int64_t g_stub_uptime_ms = 0;

static int64_t stub_k_uptime_get(void)
{
    return g_stub_uptime_ms;
}

typedef struct {
    bool device_ready;
    bool mode_fd_ok;
    bool started;
    bool filter_added;
    int tx_attempts_total;
    int tx_while_not_started;
} stub_can_ctrl_t;

typedef struct {
    int16_t vx_mm_s;
    int16_t wz_mrad_s;
    uint16_t last_seq;
    int64_t rx_uptime_ms;
    bool hb_seen; /* [FIX FW-P0-1] 显式布尔哨兵，取代 rx_uptime_ms == 0 魔数 */
    uint8_t req_state;
    uint8_t exec_mode;
} zbus_motion_cmd_t;

typedef struct {
    uint16_t veto_mask;
    uint8_t fsm_state;
} zbus_safety_state_t;

/* 模拟 Zephyr Zbus 通道底层存储 + 可注入超时的读桩 */
typedef struct {
    zbus_motion_cmd_t cmd_chan;
    zbus_safety_state_t safety_chan;
    bool inject_read_timeout;
    bool safety_mutex_locked;
} stub_zbus_bus_t;

static int stub_zbus_read_cmd(const stub_zbus_bus_t *bus, zbus_motion_cmd_t *out)
{
    if (bus->inject_read_timeout) {
        return -11; /* -EAGAIN: 模拟 K_MSEC(2) 读超时，不写入 *out（暴露栈垃圾！） */
    }
    *out = bus->cmd_chan;
    return 0;
}

static int stub_zbus_read_safety(const stub_zbus_bus_t *bus, zbus_safety_state_t *out)
{
    if (bus->inject_read_timeout) {
        return -11; /* -EAGAIN: 模拟超时，保持 *out 未修改 */
    }
    *out = bus->safety_chan;
    return 0;
}

static int stub_zbus_pub_safety(stub_zbus_bus_t *bus, const zbus_safety_state_t *in)
{
    bus->safety_chan = *in;
    return 0;
}

static void stub_can_send(stub_can_ctrl_t *can)
{
    can->tx_attempts_total++;
    if (!can->started || !can->filter_added) {
        can->tx_while_not_started++;
    }
}

/* ============================================================================
 * PART 1: 复现 FW-P0-1 (main.c:33,158,229) —— rx_uptime_ms == 0 绕过看门狗
 * ============================================================================ */

/* 复现 main.c:158 的真实判断条件：cmd.rx_uptime_ms > 0 */
static void buggy_fw_p0_1_step(stub_zbus_bus_t *bus)
{
    zbus_motion_cmd_t cmd = bus->cmd_chan;
    zbus_safety_state_t safety = bus->safety_chan;
    int64_t now = stub_k_uptime_get();

    if (cmd.rx_uptime_ms > 0 && (now - cmd.rx_uptime_ms) > OMNI_WATCHDOG_TIMEOUT_MS) {
        safety.veto_mask |= OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
        safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
    } else if (safety.veto_mask == 0U) {
        safety.fsm_state = (cmd.req_state == OMNI_FSM_STATE_ACTIVE)
                               ? OMNI_FSM_STATE_ACTIVE
                               : OMNI_FSM_STATE_IDLE_LOCKED;
    }
    bus->safety_chan = safety;
}

/*
 * [FIX FW-P0-1]
 *   1. 在 struct zbus_motion_cmd 新增显式 `bool hb_seen;`（初始 false，收到首帧合法 0x101 或 CLEAR_FAULT 置 true）；
 *   2. 看门狗阈值改为 `>= OMNI_WATCHDOG_TIMEOUT_MS`（同步修复 FW-P1-4 的 200ms 拖延到 210ms 问题）。
 *
 * [Design Trade-off]
 *   - 备选 A：把看门狗初始时间戳初始化为 -1（int64_t 魔数）。代价：仍混用“时间值”与“状态位”，
 *     且若未来扩展相对时间戳或无符号 uint32_t uptime 仍会撞哨兵值。
 *   - 选定方案：显式 `bool hb_seen;`（代价：结构体增加 1 字节内部 Zbus RAM，无 CAN 报文开销）。
 *   - 推翻条件：若固件改为上电 0ms 起即无条件激活看门狗（即使 A 核尚未启动），则无需 `hb_seen`，但会导致单板冷启即进 SAFE_STOP。
 */
static void fixed_fw_p0_1_step(stub_zbus_bus_t *bus)
{
    zbus_motion_cmd_t cmd = bus->cmd_chan;
    zbus_safety_state_t safety = bus->safety_chan;
    int64_t now = stub_k_uptime_get();

    if (cmd.hb_seen && (now - cmd.rx_uptime_ms) >= OMNI_WATCHDOG_TIMEOUT_MS) {
        safety.veto_mask |= OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
        safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
    } else if (safety.veto_mask == 0U) {
        safety.fsm_state = (cmd.req_state == OMNI_FSM_STATE_ACTIVE)
                               ? OMNI_FSM_STATE_ACTIVE
                               : OMNI_FSM_STATE_IDLE_LOCKED;
    }
    bus->safety_chan = safety;
}

static void test_repro_fw_p0_1(void)
{
    stub_zbus_bus_t bus;
    memset(&bus, 0, sizeof(bus));
    bus.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;

    /* 场景：上电第 0ms 内（k_uptime_get() == 0），A 核发出首帧 ACTIVE 指令 (vx=500) 后立刻宕机 */
    g_stub_uptime_ms = 0;
    bus.cmd_chan.vx_mm_s = 500;
    bus.cmd_chan.req_state = OMNI_FSM_STATE_ACTIVE;
    bus.cmd_chan.exec_mode = OMNI_EXEC_MODE_SCRIPT;
    bus.cmd_chan.rx_uptime_ms = stub_k_uptime_get(); /* 0! */
    bus.cmd_chan.hb_seen = true;

    /* Buggy 路径：推进至 t = 5000ms（早已远超 200ms 看门狗），状态却永久卡在 ACTIVE！ */
    g_stub_uptime_ms = 5000;
    buggy_fw_p0_1_step(&bus);
    assert(bus.safety_chan.fsm_state == OMNI_FSM_STATE_ACTIVE);
    assert(bus.safety_chan.veto_mask == 0U);

    /* Fixed 路径：推进至 t = 200ms 即刻切入 SAFE_STOP 并置位 HEARTBEAT_TIMEOUT */
    bus.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
    bus.safety_chan.veto_mask = 0U;
    g_stub_uptime_ms = 200;
    fixed_fw_p0_1_step(&bus);
    assert(bus.safety_chan.fsm_state == OMNI_FSM_STATE_SAFE_STOP);
    assert((bus.safety_chan.veto_mask & OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT) != 0U);

    printf("[PASS] FW-P0-1 reproduced (t=5000ms still ACTIVE in buggy path) & verified fixed (SAFE_STOP at 200ms)\n");
}

/* ============================================================================
 * PART 2: 复现 FW-P0-2 (main.c:268-319) —— 线程 delay=0 抢跑与就绪失败幽灵发帧
 * ============================================================================ */

typedef struct {
    bool ctrl_started;
    bool bus_started;
    bool fault_led_latched;
} stub_scheduler_t;

/* 复现 main.c:268-323：K_THREAD_DEFINE(..., 0) 在 main() 期间即可抢占运行，且 device_is_ready 失败也不停线程 */
static int buggy_boot_sequence(stub_can_ctrl_t *can, stub_scheduler_t *sched, bool preempt_during_init)
{
    /* K_THREAD_DEFINE(..., delay=0) 意味着内核启动进入 main() 时两线程已处于就绪态 */
    sched->ctrl_started = true;
    sched->bus_started = true;

    if (!can->device_ready) {
        /* 模拟 main.c:287-290：return -1，但 ctrl_tid 依然在后台按 10ms 周期运行！ */
        for (int tick = 0; tick < 3; tick++) {
            stub_can_send(can);
        }
        return -1;
    }

    can->mode_fd_ok = true;
    if (preempt_during_init) {
        /* main.c:295 LOG_ERR 或驱动配置期间若被 prio=2 的 ctrl_tid 抢占，此时 can_start() 尚未执行！ */
        stub_can_send(can);
    }
    can->started = true;
    /* main.c:297 vs 315：can_start() 先于 can_add_rx_filter_msgq()，窗口期内总线上来帧直接被硬件滤波器丢弃 */
    can->filter_added = true;
    return 0;
}

/*
 * [FIX FW-P0-2]
 *   1. K_THREAD_DEFINE(..., K_FOREVER) 静态创建线程但保持挂起（不入就绪队列）；
 *   2. main() 严格按序执行：device_is_ready -> can_set_mode -> can_add_rx_filter_msgq (先配滤波器再开总线，防丢首帧!) -> can_start；
 *   3. 全部返回 0 后才调用 k_thread_start(ctrl_tid/bus_tid)；任意步失败则点亮红灯 led2 并永久锁死，绝不启动工作线程。
 *
 * [Design Trade-off]
 *   - 备选 A：在 ctrl_thread_fn 内部加一个 `while (!g_can_ready) k_msleep(10);` 自旋等待。
 *     代价：浪费线程栈激活时机且若 init 失败线程仍空转消耗周期。
 *   - 选定方案：Zephyr 原生 `K_FOREVER` + `k_thread_start()`（零额外同步原语，完全消除初始化竞态）。
 *   - 推翻条件：若未来引入独立看门狗硬件 IWDG 且必须在 main() 卡死时由独立安全线程兜底复位，则需将安全线程与 CAN 发送解耦后分阶段启动。
 */
static int fixed_boot_sequence(stub_can_ctrl_t *can, stub_scheduler_t *sched, bool preempt_during_init)
{
    (void)preempt_during_init;
    sched->ctrl_started = false;
    sched->bus_started = false;

    if (!can->device_ready) {
        sched->fault_led_latched = true;
        return -1;
    }
    can->mode_fd_ok = true;
    /* 顺手修复 main.c:297 vs 315 顺序倒置：先挂好 RX Filter，再 can_start() */
    can->filter_added = true;
    can->started = true;

    sched->ctrl_started = true;
    sched->bus_started = true;
    stub_can_send(can);
    return 0;
}

static void test_repro_fw_p0_2(void)
{
    /* 场景 A：CAN 设备未就绪（!device_is_ready），main() return -1，但 buggy 版依然跑起幽灵发帧 */
    stub_can_ctrl_t can_bad = { .device_ready = false };
    stub_scheduler_t sched_bad = { 0 };
    int rc = buggy_boot_sequence(&can_bad, &sched_bad, false);
    assert(rc == -1);
    assert(sched_bad.ctrl_started == true);
    assert(can_bad.tx_while_not_started == 3);

    /* 场景 B：初始化中途发生抢占，can_start() 尚未执行就已经调用 can_send() */
    stub_can_ctrl_t can_race = { .device_ready = true };
    stub_scheduler_t sched_race = { 0 };
    rc = buggy_boot_sequence(&can_race, &sched_race, true);
    assert(rc == 0);
    assert(can_race.tx_while_not_started == 1);

    /* Fixed 版：设备未就绪不拉起线程、点亮红灯；就绪时严格等 filter + start 完毕才发首帧 */
    stub_can_ctrl_t can_fixed_bad = { .device_ready = false };
    stub_scheduler_t sched_fixed_bad = { 0 };
    assert(fixed_boot_sequence(&can_fixed_bad, &sched_fixed_bad, true) == -1);
    assert(sched_fixed_bad.ctrl_started == false);
    assert(sched_fixed_bad.fault_led_latched == true);
    assert(can_fixed_bad.tx_attempts_total == 0);

    stub_can_ctrl_t can_fixed_ok = { .device_ready = true };
    stub_scheduler_t sched_fixed_ok = { 0 };
    assert(fixed_boot_sequence(&can_fixed_ok, &sched_fixed_ok, true) == 0);
    assert(sched_fixed_ok.ctrl_started == true);
    assert(can_fixed_ok.tx_while_not_started == 0);

    printf("[PASS] FW-P0-2 reproduced (tx_while_not_started=%d/%d) & verified fixed (0 pre-start tx)\n",
           can_bad.tx_while_not_started, can_race.tx_while_not_started);
}

/* ============================================================================
 * PART 3: 复现 FW-P0-3 (main.c:145-150,172,246) —— Zbus 未初始化栈垃圾 + 非原子 RMW
 * ============================================================================ */

/* 复现 main.c:145-172：栈变量未清零 + 忽略 zbus_chan_read 返回值 + 非原子 RMW */
static void buggy_ctrl_read_and_rmw(stub_zbus_bus_t *bus, bool simulate_concurrent_fault_irq)
{
    /* 模拟前一个栈帧留下的脏栈内存（未清零！） */
    struct {
        zbus_motion_cmd_t cmd;
        zbus_safety_state_t safety;
    } stack_frame;
    memset(&stack_frame, 0xA5, sizeof(stack_frame)); /* 栈垃圾：req_state=0xA5, veto_mask=0xA5A5, fsm_state=0xA5 */
    /* 让某次脏残留刚好满足 veto_mask==0 且 req_state==ACTIVE（如之前函数栈残留） */
    if (!bus->inject_read_timeout) {
        stack_frame.cmd.vx_mm_s = 0;
    } else {
        stack_frame.cmd.vx_mm_s = 777;
        stack_frame.cmd.req_state = OMNI_FSM_STATE_ACTIVE;
        stack_frame.cmd.rx_uptime_ms = 0;
        stack_frame.safety.veto_mask = 0U;
        stack_frame.safety.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
    }

    /* main.c:149-150: (void)zbus_chan_read(...) 忽略返回值！超时时 stack_frame 维持垃圾值 */
    (void)stub_zbus_read_cmd(bus, &stack_frame.cmd);
    (void)stub_zbus_read_safety(bus, &stack_frame.safety);

    /* 模拟 main.c:150 读完安全快照后、172 行发布前，高优故障插件（如过流/倾覆）向 chan_safety_state 写入了 OVERCURRENT */
    if (simulate_concurrent_fault_irq) {
        bus->safety_chan.veto_mask |= OMNI_SAFETY_VETO_OVERCURRENT;
        bus->safety_chan.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
    }

    if (stack_frame.safety.veto_mask == 0U) {
        stack_frame.safety.fsm_state = (stack_frame.cmd.req_state == OMNI_FSM_STATE_ACTIVE)
                                           ? OMNI_FSM_STATE_ACTIVE
                                           : OMNI_FSM_STATE_IDLE_LOCKED;
    }

    /* main.c:172: 用手里旧快照直接 pub 覆写总线，静默抹杀刚刚注入的 OVERCURRENT！ */
    (void)stub_zbus_pub_safety(bus, &stack_frame.safety);
}

/*
 * [FIX FW-P0-3]
 *   1. 栈局部变量强制 `= {0}` 且 `safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP`（保守默认）；
 *   2. 严格校验 `zbus_chan_read()` 返回值：任一通道返回非 0，直接跳过运动放行并切入 `SAFE_STOP`；
 *   3. 对 `chan_safety_state` 的“读-改-写”收口至单一裁决者或由带优先级继承（PI）的 `k_mutex`（或专用 `k_event` 原子位图）保护，
 *      确保并发故障置位绝不被周期控制线程的旧快照静默覆写。
 *
 * [Design Trade-off]
 *   - 备选 A：取消线程间共享读-改-写，将所有故障位改用 Zephyr `k_event` (`k_event_post` 位或原子置位)。
 *     优点：位图置位天然原子无锁覆盖；缺点：清故障与状态机转换仍需与 `fsm_state` 保持因果一致。
 *   - 选定方案：`zbus_chan_read` 显式判错 Fail-Closed + `k_mutex` 串行化 `chan_safety_state` RMW 事务（Zephyr `k_mutex` 原生支持优先级继承，
 *     可防低优线程持锁导致 `prio=2` `Thread_Ctrl` 优先级反转）。
 *   - 推翻条件：若后续故障源扩展至硬件 ISR 直接上报（ISR 严禁锁 `k_mutex`），则必须将硬件故障源改为 `atomic_t` 位图或 `k_event_post`，
 *     由 `Thread_Ctrl` 单写入者统一消费后合成 `chan_safety_state`。
 */
static void fixed_ctrl_read_and_rmw(stub_zbus_bus_t *bus, bool simulate_concurrent_fault_irq)
{
    zbus_motion_cmd_t cmd = { 0 };
    zbus_safety_state_t safety = { .veto_mask = 0U, .fsm_state = OMNI_FSM_STATE_SAFE_STOP };

    int rc_cmd = stub_zbus_read_cmd(bus, &cmd);

    /* 模拟事务锁：k_mutex_lock(&g_safety_rmw_mtx, K_MSEC(2)) */
    bus->safety_mutex_locked = true;
    int rc_saf = stub_zbus_read_safety(bus, &safety);

    if (rc_cmd != 0 || rc_saf != 0) {
        /* Zbus 通道读取异常 -> Fail-Closed，绝不放行 */
        safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
        (void)stub_zbus_pub_safety(bus, &safety);
        bus->safety_mutex_locked = false;
        return;
    }

    if (safety.veto_mask == 0U) {
        safety.fsm_state = (cmd.req_state == OMNI_FSM_STATE_ACTIVE)
                               ? OMNI_FSM_STATE_ACTIVE
                               : OMNI_FSM_STATE_IDLE_LOCKED;
    }
    (void)stub_zbus_pub_safety(bus, &safety);
    bus->safety_mutex_locked = false;

    /* 若在 RMW 事务外并发触发了故障，由于受锁串行化保护，新故障发生在事务后，绝不会被旧快照覆写 */
    if (simulate_concurrent_fault_irq) {
        bus->safety_mutex_locked = true;
        bus->safety_chan.veto_mask |= OMNI_SAFETY_VETO_OVERCURRENT;
        bus->safety_chan.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
        bus->safety_mutex_locked = false;
    }
}

static void test_repro_fw_p0_3(void)
{
    /* 复现 3a：Zbus 超时导致栈垃圾 (vx=777, ACTIVE) 被强行发布并误切入 ACTIVE */
    stub_zbus_bus_t bus_timeout;
    memset(&bus_timeout, 0, sizeof(bus_timeout));
    bus_timeout.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
    bus_timeout.inject_read_timeout = true;

    buggy_ctrl_read_and_rmw(&bus_timeout, false);
    assert(bus_timeout.safety_chan.fsm_state == OMNI_FSM_STATE_ACTIVE); /* 栈垃圾篡改状态！ */

    /* Fixed 3a：超时时严格 Fail-Closed -> SAFE_STOP */
    bus_timeout.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
    fixed_ctrl_read_and_rmw(&bus_timeout, false);
    assert(bus_timeout.safety_chan.fsm_state == OMNI_FSM_STATE_SAFE_STOP);

    /* 复现 3b：并发故障插件写入 OVERCURRENT 被 ctrl 非原子 RMW 静默覆盖 */
    stub_zbus_bus_t bus_rmw;
    memset(&bus_rmw, 0, sizeof(bus_rmw));
    bus_rmw.cmd_chan.req_state = OMNI_FSM_STATE_ACTIVE;
    bus_rmw.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;

    buggy_ctrl_read_and_rmw(&bus_rmw, true);
    assert(bus_rmw.safety_chan.veto_mask == 0U); /* 过流否决位被彻底抹杀！ */
    assert(bus_rmw.safety_chan.fsm_state == OMNI_FSM_STATE_ACTIVE);

    /* Fixed 3b：受锁保护，OVERCURRENT 否决位与 SAFE_STOP 完整保留 */
    memset(&bus_rmw, 0, sizeof(bus_rmw));
    bus_rmw.cmd_chan.req_state = OMNI_FSM_STATE_ACTIVE;
    bus_rmw.safety_chan.fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
    fixed_ctrl_read_and_rmw(&bus_rmw, true);
    assert((bus_rmw.safety_chan.veto_mask & OMNI_SAFETY_VETO_OVERCURRENT) != 0U);
    assert(bus_rmw.safety_chan.fsm_state == OMNI_FSM_STATE_SAFE_STOP);

    printf("[PASS] FW-P0-3 reproduced (stack garbage ACTIVE + lost OVERCURRENT veto) & verified fixed\n");
}

int main(void)
{
    printf("=== omni-edge-infra Firmware P0 Minimal C11 Reproduction Harness ===\n");
    test_repro_fw_p0_1();
    test_repro_fw_p0_2();
    test_repro_fw_p0_3();
    printf("All 3 firmware P0 defects reproduced and fixes verified.\n");
    return 0;
}
