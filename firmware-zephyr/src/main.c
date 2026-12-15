/*
 * main.c —— M-core (STM32H723 / Zephyr native_sim) 实时安全与运动控制固件主程序
 *
 * 架构定位（对应 Domain A）：
 *   1. 使用 Zephyr Zbus 在编译期静态分配内部通道（零 malloc），把“CAN 总线收发”与“100Hz 实时控制”彻底解耦；
 *   2. 严格区分线程优先级：
 *        - 硬件/驱动 ISR  : 只把 CAN RX 帧压入无锁环形队列 can_rx_msgq，严禁阻塞或计算 CRC；
 *        - Thread_Ctrl (prio=2, 最高应用线程): 100Hz 硬周期检查 200ms 看门狗与 Safety Veto 位图，维护状态机并回发遥测；
 *        - Thread_Bus  (prio=3, 次优先级)    : 阻塞消费 RX 队列、校验 CRC16、喂狗更新指令或处理 CLEAR_FAULT 恢复事务；
 *   3. 即使 CAN 总线发生刷屏风暴或断线，Thread_Ctrl 也能按优先级抢占并准时触发 SAFE_STOP，守住物理安全底线。
 */

#include <zephyr/kernel.h>       /* k_uptime_get / k_msleep / k_msgq / K_THREAD_DEFINE */
#include <zephyr/device.h>       /* DEVICE_DT_GET / device_is_ready */
#include <zephyr/drivers/can.h>  /* can_send / can_add_rx_filter_msgq / CAN_FRAME_FDF | CAN_FRAME_BRS */
#include <zephyr/drivers/gpio.h> /* 板载状态指示灯控制（绿灯 1Hz 存活、红灯 SAFE_STOP 告警） */
#include <zephyr/logging/log.h>  /* Zephyr 日志宏 LOG_INF / LOG_WRN / LOG_ERR */
#include <zephyr/zbus/zbus.h>    /* 静态零动态分配发布-订阅事件总线 */
#include <zephyr/sys/atomic.h>   /* ISR 异步发送回调与线程间并发计数器 */
#include <string.h>              /* memcpy（避免非对齐指针强转引发 HardFault） */

#include "omni_proto.h"          /* 自动生成的 CAN-FD 跨核协议头，严禁手改 */

/* 注册名为 omni_mcore 的 Zephyr 日志模块，默认输出级别为 INFO */
LOG_MODULE_REGISTER(omni_mcore, LOG_LEVEL_INF);

/* ---- Zbus 解耦状态通道（类比车企 RTE / 静态全局主题，内部自带并发保护） ---- */

/* 通道 1 载荷：A-core 下发并经 CRC16 验签通过的最新运动指令与喂狗时间戳 */
struct zbus_motion_cmd {
    int16_t vx_mm_s;      /* 期望线速度 (mm/s) */
    int16_t wz_mrad_s;    /* 期望角速度 (mrad/s) */
    uint16_t last_seq;    /* 最近收到的合法指令序号，用于回填 echo_cmd_seq 计算 RTT */
    int64_t rx_uptime_ms; /* 最近一次成功喂狗时的系统开机毫秒数（0 表示上电后尚未收到首帧） */
    uint8_t req_state;    /* 上位机请求的目标状态机状态（IDLE_LOCKED / ACTIVE） */
    uint8_t exec_mode;    /* 指令来源模式（NONE / SCRIPT / VLA / MANUAL_OVERRIDE） */
};

/* 通道 2 载荷：M-core 唯一权威裁决出的安全否决位图与当前 FSM 状态 */
struct zbus_safety_state {
    uint16_t veto_mask; /* 安全否决位图：任意 bit 为 1 时强制禁止输出速度并锁死 SAFE_STOP */
    uint8_t fsm_state;  /* 当前实际状态机状态（上电默认 IDLE_LOCKED） */
};

/* 编译期静态声明 chan_motion_cmd 通道，禁止运行期 malloc */
ZBUS_CHAN_DEFINE(chan_motion_cmd,
                 struct zbus_motion_cmd,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(.vx_mm_s = 0, .wz_mrad_s = 0, .last_seq = 0,
                               .rx_uptime_ms = 0, .req_state = OMNI_FSM_STATE_IDLE_LOCKED,
                               .exec_mode = OMNI_EXEC_MODE_NONE));

/* 编译期静态声明 chan_safety_state 通道（未来加装 IMU/倾覆等插件可直接向安全状态关联模块发布事件） */
ZBUS_CHAN_DEFINE(chan_safety_state,
                 struct zbus_safety_state,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(.veto_mask = 0, .fsm_state = OMNI_FSM_STATE_IDLE_LOCKED));

/* 从设备树 chosen.zephyr,canbus 节点获取当前绑定的 CAN-FD 控制器句柄 */
static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/* 深度为 16 帧的 CAN RX 消息队列：ISR 仅入队，Thread_Bus 阻塞消费 */
CAN_MSGQ_DEFINE(can_rx_msgq, 16);

/* M-core 发出底盘遥测帧的单调递增序列号（仅 Thread_Ctrl 单写者维护） */
static uint16_t m_tx_seq = 0U;

/* CAN 异步发送统计：由 ISR 回调与 ctrl/bus 线程并发递增，须用原子操作 */
static atomic_t m_can_tx_drop_cnt = ATOMIC_INIT(0);
static atomic_t m_can_tx_err_cnt = ATOMIC_INIT(0);

/*
 * Zephyr can_send() API 约束：
 *   - timeout=K_NO_WAIT 仅限制等待空闲硬件 TX 邮箱的时间；
 *   - 若 callback==NULL，驱动拿到邮箱后会在内部信号量上 K_FOREVER 同步阻塞等待总线 ACK，
 *     断线无 ACK（Error Passive 无限重传）时会永久卡死 100Hz 安全控制与看门狗线程。
 *   - 必须传入非空异步回调，使邮箱满时立即返回 -EAGAIN，零阻塞放行看门狗检查。
 */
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

/* 打包并发送 0x201 (TLM_CHASSIS_FAST) 快速底盘遥测帧到 A-core */
static void send_chassis_tlm(const struct zbus_motion_cmd *cmd,
                             const struct zbus_safety_state *safety)
{
    omni_tlm_chassis_fast_t tlm = {0};
    struct can_frame tx_frame = {0};

    tlm.seq_id = ++m_tx_seq;
    tlm.m_ts_ms = (uint32_t)k_uptime_get();
    tlm.echo_cmd_seq = cmd->last_seq; /* 原样回显最新控制序号，供 A-core 在同一时钟域算往返 RTT */
    /* 只有当前 FSM 真正处于 ACTIVE 态才回显目标速度；SAFE_STOP/IDLE_LOCKED 时强制物理归零 */
    tlm.vx_act_mm_s = (safety->fsm_state == OMNI_FSM_STATE_ACTIVE) ? cmd->vx_mm_s : 0;
    tlm.wz_act_mrad_s = (safety->fsm_state == OMNI_FSM_STATE_ACTIVE) ? cmd->wz_mrad_s : 0;
    tlm.fsm_state = safety->fsm_state;
    tlm.fault_bits = safety->veto_mask;
    /* 尾部的 2 字节 crc16 不参与自身校验计算 */
    tlm.crc16 = omni_crc16_ccitt((const uint8_t *)&tlm, sizeof(tlm) - sizeof(uint16_t));

    tx_frame.id = OMNI_CAN_ID_TLM_CHASSIS_FAST;
    tx_frame.flags = CAN_FRAME_FDF | CAN_FRAME_BRS; /* 启用 CAN-FD 帧格式 + 数据段高速比特率切换(BRS) */
    tx_frame.dlc = can_bytes_to_dlc(sizeof(tlm));   /* 26B 自动向上映射到 CAN-FD 离散 DLC=32B */
    memcpy(tx_frame.data, &tlm, sizeof(tlm));

    /*
     * 必须使用 K_NO_WAIT + 非空异步回调 can_tx_async_cb：
     *   1. 禁止传 callback=NULL（否则在硬件邮箱已拿到但总线无 ACK 时会 K_FOREVER 阻塞等待）；
     *   2. 邮箱满时立即返回 -EAGAIN 并累加 m_can_tx_drop_cnt，确保 100Hz 看门狗不被总线拖死。
     */
    int rc = can_send(can_dev, &tx_frame, K_NO_WAIT, can_tx_async_cb, NULL);
    if (rc != 0) {
        atomic_inc(&m_can_tx_drop_cnt);
    }
}

/* 打包并回发 0x302 (SYS_MGMT_RSP) 系统管理应答帧 */
static void send_mgmt_rsp(uint8_t msg_type, uint8_t status, uint16_t seq_id, uint32_t arg_u32)
{
    omni_sys_mgmt_rsp_t rsp = {0};
    struct can_frame tx_frame = {0};

    rsp.msg_type = msg_type;
    rsp.status = status;
    rsp.seq_id = seq_id;
    rsp.arg_u32 = arg_u32;
    rsp.crc16 = omni_crc16_ccitt((const uint8_t *)&rsp, sizeof(rsp) - sizeof(uint16_t));

    tx_frame.id = OMNI_CAN_ID_SYS_MGMT_RSP;
    tx_frame.flags = CAN_FRAME_FDF | CAN_FRAME_BRS;
    tx_frame.dlc = can_bytes_to_dlc(sizeof(rsp)); /* 58B 自动向上映射到 CAN-FD 离散 DLC=64B */
    memcpy(tx_frame.data, &rsp, sizeof(rsp));

    int rc = can_send(can_dev, &tx_frame, K_NO_WAIT, can_tx_async_cb, NULL);
    if (rc != 0) {
        atomic_inc(&m_can_tx_drop_cnt);
    }
}

/* ---- Thread_Ctrl: 100Hz 实时安全裁判与运动闭环线程（优先级 2，高于 Thread_Bus） ---- */
static void ctrl_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    int64_t next_tick = k_uptime_get();
    uint32_t ctrl_ticks = 0U;
    bool led_state = false;
    while (true) {
        /* 累加绝对期望唤醒时刻，消除每次循环执行耗时引起的周期漂移 */
        next_tick += 10;
        struct zbus_motion_cmd cmd;
        struct zbus_safety_state safety;

        /* 从 Zbus 读取当前指令快照与安全状态快照（短超时兜底防止极端死等） */
        (void)zbus_chan_read(&chan_motion_cmd, &cmd, K_MSEC(2));
        (void)zbus_chan_read(&chan_safety_state, &safety, K_MSEC(2));

        int64_t now = k_uptime_get();
        /*
         * 200ms 心跳看门狗裁决：
         * 只要已经开始接收上位机心跳（rx_uptime_ms > 0）且距上次合法喂狗超过 200ms，
         * 立刻置位 HEARTBEAT_TIMEOUT 否决位，无条件强行切入 SAFE_STOP 抱死输出。
         */
        if (cmd.rx_uptime_ms > 0 && (now - cmd.rx_uptime_ms) > OMNI_WATCHDOG_TIMEOUT_MS) {
            if ((safety.veto_mask & OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT) == 0U) {
                LOG_ERR("Watchdog timeout (>%dms): entering SAFE_STOP", OMNI_WATCHDOG_TIMEOUT_MS);
            }
            safety.veto_mask |= OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
            safety.fsm_state = OMNI_FSM_STATE_SAFE_STOP;
        } else if (safety.veto_mask == 0U) {
            /* 只有在全局 Safety Veto 全为 0 时，才允许响应 A-core 切换 ACTIVE 或 IDLE_LOCKED 的请求 */
            safety.fsm_state = (cmd.req_state == OMNI_FSM_STATE_ACTIVE)
                                   ? OMNI_FSM_STATE_ACTIVE
                                   : OMNI_FSM_STATE_IDLE_LOCKED;
        }

        /* 发布裁决后的安全状态并发送本周期遥测（P1 后在此步前加入编码器读取与轮速闭环） */
        (void)zbus_chan_pub(&chan_safety_state, &safety, K_MSEC(2));
        send_chassis_tlm(&cmd, &safety);

        ctrl_ticks++;
        if ((ctrl_ticks % 100U) == 0U) {
            LOG_INF("ctrl 100Hz alive: ticks=%u fsm=%u veto=0x%04x tx_seq=%u tx_drop=%ld tx_err=%ld",
                    ctrl_ticks, safety.fsm_state, safety.veto_mask, m_tx_seq,
                    (long)atomic_get(&m_can_tx_drop_cnt), (long)atomic_get(&m_can_tx_err_cnt));
#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
            if (status_led_green_ready) {
                led_state = !led_state;
                (void)gpio_pin_set_dt(&status_led_green, led_state ? 1 : 0);
            }
#endif
        }
#if DT_NODE_HAS_STATUS(DT_ALIAS(led2), okay)
        if (fault_led_red_ready) {
            (void)gpio_pin_set_dt(&fault_led_red,
                                  (safety.fsm_state == OMNI_FSM_STATE_SAFE_STOP) ? 1 : 0);
        }
#endif

        /* 睡到下一个 10ms 绝对时刻；若本次超帧则不额外睡眠立即赶帧 */
        int64_t sleep_ms = next_tick - k_uptime_get();
        if (sleep_ms > 0) {
            k_msleep((int32_t)sleep_ms);
        }
    }
}

/* ---- Thread_Bus: CAN-FD 接收解码与协议校验线程（优先级 3） ---- */
static void bus_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct can_frame rx_frame;
    while (true) {
        /* 阻塞挂起等待硬件过滤后的合法帧到达，无帧时不占 CPU */
        if (k_msgq_get(&can_rx_msgq, &rx_frame, K_FOREVER) != 0) {
            continue;
        }

        if (rx_frame.id == OMNI_CAN_ID_CMD_MOTION_HB &&
            can_dlc_to_bytes(rx_frame.dlc) >= sizeof(omni_cmd_motion_hb_t)) {
            /* 先 memcpy 到栈对齐结构体再解析，防止 Cortex-M7 等架构开启严格对齐时总线异常 */
            omni_cmd_motion_hb_t pkt;
            memcpy(&pkt, rx_frame.data, sizeof(pkt));
            uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - sizeof(uint16_t));
            if (pkt.crc16 != exp_crc) {
                LOG_WRN("CRC mismatch on CMD_MOTION_HB");
                continue; /* 坏帧绝不喂狗，也不覆盖历史合法指令 */
            }
            struct zbus_motion_cmd cmd = {
                .vx_mm_s = pkt.vx_mm_s,
                .wz_mrad_s = pkt.wz_mrad_s,
                .last_seq = pkt.seq_id,
                .rx_uptime_ms = k_uptime_get(), /* 刷新喂狗时间戳 */
                .req_state = pkt.req_state,
                .exec_mode = pkt.exec_mode,
            };
            (void)zbus_chan_pub(&chan_motion_cmd, &cmd, K_MSEC(2));
        } else if (rx_frame.id == OMNI_CAN_ID_SYS_MGMT_REQ &&
                   can_dlc_to_bytes(rx_frame.dlc) >= sizeof(omni_sys_mgmt_req_t)) {
            omni_sys_mgmt_req_t req;
            memcpy(&req, rx_frame.data, sizeof(req));
            uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&req, sizeof(req) - sizeof(uint16_t));
            if (req.crc16 == exp_crc && req.msg_type == OMNI_MGMT_MSG_TYPE_CLEAR_FAULT) {
                /*
                 * CLEAR_FAULT 并发顺序铁律（防止高优 ctrl_thread_fn 抢占导致二次误触发看门狗）：
                 *   1. 先清零残留速度、复位 req_state 为 IDLE_LOCKED（防恢复瞬间按断线前速度窜车）；
                 *   2. 把 rx_uptime_ms 刷新为当前时间戳并先发布 chan_motion_cmd；
                 *   3. 最后才清零 chan_safety_state.veto_mask，并回发 0x302 应答帧。
                 */
                struct zbus_motion_cmd cmd = {0};
                (void)zbus_chan_read(&chan_motion_cmd, &cmd, K_MSEC(2));
                cmd.vx_mm_s = 0;
                cmd.wz_mrad_s = 0;
                cmd.req_state = OMNI_FSM_STATE_IDLE_LOCKED;
                cmd.exec_mode = OMNI_EXEC_MODE_NONE;
                cmd.rx_uptime_ms = k_uptime_get();
                (void)zbus_chan_pub(&chan_motion_cmd, &cmd, K_MSEC(2));

                struct zbus_safety_state safety = {
                    .veto_mask = 0U,
                    .fsm_state = OMNI_FSM_STATE_IDLE_LOCKED,
                };
                (void)zbus_chan_pub(&chan_safety_state, &safety, K_MSEC(2));
                send_mgmt_rsp(req.msg_type, 0U, req.seq_id, 0U);
                LOG_INF("Fault cleared via SYS_MGMT");
            }
        }
    }
}

/* 编译期静态创建两个线程（各分配 2048B 栈），数字越小优先级越高（prio 2 > prio 3） */
K_THREAD_DEFINE(ctrl_tid, 2048, ctrl_thread_fn, NULL, NULL, NULL, 2, 0, 0);
K_THREAD_DEFINE(bus_tid, 2048, bus_thread_fn, NULL, NULL, NULL, 3, 0, 0);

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

    /* 检查设备树绑定的 CAN 控制器是否初始化就绪 */
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN device not ready");
        return -1;
    }

    /* 切换控制器为 CAN-FD 模式并启动总线收发 */
    int rc = can_set_mode(can_dev, CAN_MODE_FD);
    if (rc != 0) {
        LOG_ERR("can_set_mode(CAN_MODE_FD) failed: %d", rc);
    }
    rc = can_start(can_dev);
    if (rc != 0) {
        LOG_ERR("can_start failed: %d", rc);
    }

    /* 配置硬件级标准 11 位 ID 接收过滤器：只接收控制心跳 0x101 与管理请求 0x301，其余帧硬件直接丢弃 */
    const struct can_filter cmd_filter = {
        .id = OMNI_CAN_ID_CMD_MOTION_HB,
        .mask = CAN_STD_ID_MASK,
        .flags = 0U,
    };
    const struct can_filter mgmt_filter = {
        .id = OMNI_CAN_ID_SYS_MGMT_REQ,
        .mask = CAN_STD_ID_MASK,
        .flags = 0U,
    };

    /* 将两条过滤器直接绑定到 can_rx_msgq（ISR 回调自动由 Zephyr CAN 子系统托管） */
    int fid_cmd = can_add_rx_filter_msgq(can_dev, &can_rx_msgq, &cmd_filter);
    int fid_mgmt = can_add_rx_filter_msgq(can_dev, &can_rx_msgq, &mgmt_filter);
    if (fid_cmd < 0 || fid_mgmt < 0) {
        LOG_ERR("can_add_rx_filter_msgq failed: cmd=%d mgmt=%d", fid_cmd, fid_mgmt);
    }

    LOG_INF("omni-edge-infra M-core P0 booted (watchdog=%dms, rx_filters=%d/%d)",
            OMNI_WATCHDOG_TIMEOUT_MS, fid_cmd, fid_mgmt);
    return 0;
}
