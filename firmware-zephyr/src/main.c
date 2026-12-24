/*
 * main.c —— M-core (STM32H723 / Zephyr native_sim) 极薄 RTOS 外壳
 *
 * SOA 职责边界：
 *   - 本文件只负责线程生命周期、CAN-FD 过滤器注册、Zbus 收件箱搬运、异步发送与 LED；
 *   - 所有协议解析、握手门禁、200ms 看门狗与安全铁笼裁决均下沉至 mcore_fsm.c（单写者）；
 *   - 修复 FW-P0-2：ctrl_tid / bus_tid 均采用挂起创建（K_FOREVER），待 CAN 过滤器注册、
 *     can_start() 及本体适配器初始化全部完成后，再由 main() 显式 k_thread_start()；
 *   - 修复 FW-P0-3：栈结构体全部零初始化、检查 zbus_chan_read 返回值、bus_tid 严禁写安全状态。
 */

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/zbus/zbus.h>
#include <string.h>

#include "mcore_fsm.h"
#if defined(CONFIG_OMNI_BODY_TENTACLE_STS3215)
#include "body_adapter_sts3215.h"
#include "zephyr_sts3215_bus.h"
#else
extern void omni_tentacle_sim_reset(void);
extern omni_body_adapter_ops_t omni_tentacle_sim_ops(void);
#endif

LOG_MODULE_REGISTER(omni_mcore, LOG_LEVEL_INF);

/* ---- 单向 Zbus 通道：bus_tid 只写收件箱 chan_rx_inbox；ctrl_tid 只写安全快照 chan_safety_state ---- */
struct zbus_safety_state {
    uint16_t veto_mask;
    uint8_t fsm_state;
};

ZBUS_CHAN_DEFINE(chan_rx_inbox,
                 mcore_inbox_t,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(.hb_seen = false));

ZBUS_CHAN_DEFINE(chan_safety_state,
                 struct zbus_safety_state,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(.veto_mask = 0, .fsm_state = OMNI_FSM_STATE_IDLE_LOCKED));

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
CAN_MSGQ_DEFINE(can_rx_msgq, 16);

static mcore_fsm_t g_fsm;
static atomic_t m_can_tx_drop_cnt = ATOMIC_INIT(0);
static atomic_t m_can_tx_err_cnt = ATOMIC_INIT(0);
static atomic_t m_bad_crc_cnt = ATOMIC_INIT(0);
static atomic_t m_zbus_pub_err_cnt = ATOMIC_INIT(0);

static void can_tx_async_cb(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);
    if (error != 0) {
        atomic_inc(&m_can_tx_err_cnt);
    }
}

#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
static const struct gpio_dt_spec status_led_green = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool status_led_green_ready = false;
#endif

#if DT_NODE_HAS_STATUS(DT_ALIAS(led2), okay)
static const struct gpio_dt_spec fault_led_red = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static bool fault_led_red_ready = false;
#endif

static void set_fault_led(bool on)
{
#if DT_NODE_HAS_STATUS(DT_ALIAS(led2), okay)
    if (fault_led_red_ready) {
        (void)gpio_pin_set_dt(&fault_led_red, on ? 1 : 0);
    }
#else
    ARG_UNUSED(on);
#endif
}

static void send_fd_frame_async(uint32_t id, const void *payload, size_t len)
{
    struct can_frame tx_frame = {0};
    tx_frame.id = id;
    tx_frame.flags = CAN_FRAME_FDF | CAN_FRAME_BRS;
    tx_frame.dlc = can_bytes_to_dlc(len);
    memcpy(tx_frame.data, payload, len);

    /* 严禁传 NULL 回调，避免总线断线无 ACK 时永久阻塞 100Hz 安全控制线程 */
    int rc = can_send(can_dev, &tx_frame, K_NO_WAIT, can_tx_async_cb, NULL);
    if (rc != 0) {
        atomic_inc(&m_can_tx_drop_cnt);
    }
}

/* ---- Thread_Ctrl (prio=2): 唯一安全状态写者，100Hz 硬周期驱动 mcore_fsm_step ---- */
static void ctrl_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    int64_t next_tick = k_uptime_get();
    uint32_t ctrl_ticks = 0U;
    bool led_state = false;
    mcore_inbox_t last_good_inbox = {0};

    while (true) {
        next_tick += 10;
        mcore_inbox_t inbox = {0};
        if (zbus_chan_read(&chan_rx_inbox, &inbox, K_MSEC(2)) == 0) {
            last_good_inbox = inbox;
        } else {
            /* 读取超时：沿用上次已验证快照，禁止使用未初始化栈内存（FW-P0-3） */
            inbox = last_good_inbox;
        }

        const int64_t now_ms = k_uptime_get();
        mcore_tick_output_t out = {0};
#if defined(CONFIG_OMNI_EMIT_LEGACY_V1_TLM)
        const bool emit_v1 = true;
#else
        const bool emit_v1 = false;
#endif
        mcore_fsm_step(&g_fsm, &inbox, now_ms, emit_v1, &out);

        struct zbus_safety_state safety = {
            .veto_mask = g_fsm.veto_mask,
            .fsm_state = g_fsm.fsm_state,
        };
        if (zbus_chan_pub(&chan_safety_state, &safety, K_MSEC(2)) != 0) {
            atomic_inc(&m_zbus_pub_err_cnt);
        }

        /* STM32H7 FDCAN1 默认 TX FIFO 仅 3 槽：管理应答 0x302 必须最先入队，严禁被遥测帧挤丢 */
        if (out.has_mgmt_rsp) {
            send_fd_frame_async(OMNI_CAN_ID_SYS_MGMT_RSP, &out.mgmt_rsp, sizeof(out.mgmt_rsp));
        }
        if (out.emit_v2_tlm) {
            send_fd_frame_async(OMNI_CAN_ID_TLM_ACTUATOR_FAST, &out.tlm_act, sizeof(out.tlm_act));
            send_fd_frame_async(OMNI_CAN_ID_TLM_SENSOR_SYNC, &out.tlm_sen, sizeof(out.tlm_sen));
        }
        if (out.emit_legacy_v1) {
            send_fd_frame_async(OMNI_CAN_ID_TLM_CHASSIS_FAST, &out.tlm_v1, sizeof(out.tlm_v1));
        }

        ctrl_ticks++;
        if ((ctrl_ticks % 100U) == 0U) {
            LOG_INF("ctrl 100Hz: ticks=%u fsm=%u veto=0x%04x hs=%u tx_drop=%ld tx_err=%ld zbus_err=%ld bad_crc=%ld",
                    ctrl_ticks, g_fsm.fsm_state, g_fsm.veto_mask, g_fsm.handshake_ok ? 1U : 0U,
                    (long)atomic_get(&m_can_tx_drop_cnt), (long)atomic_get(&m_can_tx_err_cnt),
                    (long)atomic_get(&m_zbus_pub_err_cnt), (long)atomic_get(&m_bad_crc_cnt));
#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
            if (status_led_green_ready) {
                led_state = !led_state;
                (void)gpio_pin_set_dt(&status_led_green, led_state ? 1 : 0);
            }
#endif
        }
        set_fault_led(g_fsm.fsm_state == (uint8_t)OMNI_FSM_STATE_SAFE_STOP);

        int64_t sleep_ms = next_tick - k_uptime_get();
        if (sleep_ms > 0) {
            k_msleep((int32_t)sleep_ms);
        } else {
            /* Zephyr 中 k_yield() 不让位给低优先级线程，必须 k_msleep(1) 才能放行 prio=3 的 bus_tid */
            next_tick = k_uptime_get();
            k_msleep(1);
        }
    }
}

/* ---- Thread_Bus (prio=3): 只负责验签并写入 chan_rx_inbox，绝不碰 chan_safety_state ---- */
static void bus_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    mcore_inbox_t inbox = {0};
    struct can_frame rx_frame = {0};
    while (true) {
        if (k_msgq_get(&can_rx_msgq, &rx_frame, K_FOREVER) != 0) {
            continue;
        }
        uint32_t crc_err = 0U;
        const int rc = mcore_fsm_ingest_can_rx(
            &inbox, rx_frame.id, rx_frame.data, can_dlc_to_bytes(rx_frame.dlc), k_uptime_get(), &crc_err);
        if (crc_err > 0U) {
            atomic_add(&m_bad_crc_cnt, (atomic_val_t)crc_err);
            LOG_WRN("CRC mismatch dropped on id=0x%03x", rx_frame.id);
            continue;
        }
        if (rc == 0) {
            if (zbus_chan_pub(&chan_rx_inbox, &inbox, K_MSEC(2)) != 0) {
                LOG_WRN("chan_rx_inbox publish timeout");
            }
        }
    }
}

/* 静态栈 + k_thread_create(..., K_FOREVER) 挂起创建：兼容 Zephyr 3.x/4.x 类型契约（修复 P0-1 / FW-P0-2） */
K_THREAD_STACK_DEFINE(ctrl_stack, 3072);
K_THREAD_STACK_DEFINE(bus_stack, 2048);
static struct k_thread ctrl_thread_data;
static struct k_thread bus_thread_data;
static k_tid_t ctrl_tid;
static k_tid_t bus_tid;

static int init_body_backend(omni_body_adapter_ops_t *out_ops)
{
#if defined(CONFIG_OMNI_BODY_TENTACLE_STS3215)
    sts3215_bus_ops_t bus_ops = {0};
    void *bus_ctx = NULL;
    if (omni_zephyr_sts3215_bus_init(&bus_ops, &bus_ctx) != 0) {
        return -1;
    }
    sts3215_adapter_cfg_t cfg = sts3215_adapter_default_cfg();
    if (omni_sts3215_adapter_configure(&cfg, &bus_ops, bus_ctx) != 0) {
        return -2;
    }
    *out_ops = omni_sts3215_adapter_ops();
    return 0;
#else
    omni_tentacle_sim_reset();
    *out_ops = omni_tentacle_sim_ops();
    return 0;
#endif
}

int main(void)
{
#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
    if (gpio_is_ready_dt(&status_led_green) &&
        gpio_pin_configure_dt(&status_led_green, GPIO_OUTPUT_INACTIVE) == 0) {
        status_led_green_ready = true;
    }
#endif
#if DT_NODE_HAS_STATUS(DT_ALIAS(led2), okay)
    if (gpio_is_ready_dt(&fault_led_red) &&
        gpio_pin_configure_dt(&fault_led_red, GPIO_OUTPUT_INACTIVE) == 0) {
        fault_led_red_ready = true;
    }
#endif

    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN device not ready");
        set_fault_led(true);
        return -1;
    }

    int rc = can_set_mode(can_dev, CAN_MODE_FD);
    if (rc != 0) {
        LOG_ERR("can_set_mode(CAN_MODE_FD) failed: %d", rc);
        set_fault_led(true);
        return -2;
    }

    /* 必须在 can_start() 之前挂齐全部 RX 硬件过滤器（修复 FW-P0-2） */
    const struct can_filter filters[] = {
        {.id = OMNI_CAN_ID_CMD_MOTION_HB, .mask = CAN_STD_ID_MASK, .flags = 0U},
        {.id = OMNI_CAN_ID_CMD_ACTUATOR_VEC, .mask = CAN_STD_ID_MASK, .flags = 0U},
        {.id = OMNI_CAN_ID_SYS_MGMT_REQ, .mask = CAN_STD_ID_MASK, .flags = 0U},
    };
    for (size_t i = 0U; i < sizeof(filters) / sizeof(filters[0]); ++i) {
        int fid = can_add_rx_filter_msgq(can_dev, &can_rx_msgq, &filters[i]);
        if (fid < 0) {
            LOG_ERR("can_add_rx_filter_msgq(0x%03x) failed: %d", filters[i].id, fid);
            set_fault_led(true);
            return -3;
        }
    }

    rc = can_start(can_dev);
    if (rc != 0) {
        LOG_ERR("can_start failed: %d", rc);
        set_fault_led(true);
        return -4;
    }

    omni_body_adapter_ops_t ops = {0};
    if (init_body_backend(&ops) != 0 || mcore_fsm_init(&g_fsm, &ops) != 0) {
        LOG_ERR("Body adapter / mcore_fsm init failed, refusing to arm threads");
        set_fault_led(true);
        return -5;
    }

    bus_tid = k_thread_create(
        &bus_thread_data, bus_stack, K_THREAD_STACK_SIZEOF(bus_stack),
        bus_thread_fn, NULL, NULL, NULL, 3, 0, K_FOREVER);
    ctrl_tid = k_thread_create(
        &ctrl_thread_data, ctrl_stack, K_THREAD_STACK_SIZEOF(ctrl_stack),
        ctrl_thread_fn, NULL, NULL, NULL, 2, 0, K_FOREVER);
#if defined(CONFIG_THREAD_NAME)
    (void)k_thread_name_set(bus_tid, "omni_bus");
    (void)k_thread_name_set(ctrl_tid, "omni_ctrl");
#endif
    k_thread_start(bus_tid);
    k_thread_start(ctrl_tid);
    LOG_INF("omni-edge-infra M-core v0.2.0 booted (emb=%u, dof=%u, watchdog=%dms)",
            g_fsm.cage.manifest.embodiment_id, g_fsm.cage.manifest.dof_count, OMNI_WATCHDOG_TIMEOUT_MS);
    return 0;
}
