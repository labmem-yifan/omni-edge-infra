/*
 * sim_mcore_canfd.c —— Linux SocketCAN 版 M-core 实时模拟器（用于 Mode B / WSL2 沙盒联调）
 *
 * 它在整套架构里扮演“外部 STM32 M 核”的替身：
 *   1. 拉起 2 个 POSIX 线程：
 *      - ctrl_100hz_thread：按严格 10ms (100Hz) 周期唤醒，检查 200ms 心跳看门狗并向外发 0x201 遥测；
 *      - bus_rx_thread    ：阻塞读取 vcan0 上的 0x101 (控制+心跳) 与 0x301 (系统管理/清故障)，校验 CRC16 并更新状态。
 *   2. 直接 #include 自动生成的 "omni_proto.h"，验证 C 端契约头文件在真实 Linux GCC 下零警告编译通过。
 *   3. 自带 --sched-fifo 与 --cpu 参数，方便配合 stress-ng 直观对比“普通调度 vs 实时调度+绑核”的唤醒抖动。
 */

#define _GNU_SOURCE /* 必须在所有头文件之前定义，用于解锁 Linux 专属的 CPU_SET / pthread_attr_setaffinity_np 绑核 API */

/* 标准 C 与 POSIX 基础头文件 */
#include <errno.h>       /* 错误码 errno（如 EINTR / EAGAIN / EWOULDBLOCK） */
#include <inttypes.h>    /* PRId64 等跨平台打印 64 位整数的格式宏 */
#include <stdatomic.h>   /* C11 原子类型（如 atomic_bool，跨线程无锁安全读写标志位） */
#include <stdbool.h>     /* bool / true / false */
#include <stdint.h>      /* uint8_t / int16_t / uint32_t / int64_t 定宽整数 */
#include <stdio.h>       /* fprintf / perror / snprintf */
#include <stdlib.h>      /* atoi */
#include <string.h>      /* memset / memcpy / strcmp / strerror */

/* Linux 多线程、实时调度、锁内存、定时器与信号头文件 */
#include <pthread.h>     /* pthread_create / pthread_join / pthread_mutex_t / pthread_attr_t */
#include <sched.h>       /* SCHED_FIFO / struct sched_param / CPU_ZERO / CPU_SET */
#include <signal.h>      /* sigaction / SIGINT (Ctrl+C) / SIGTERM */
#include <sys/mman.h>    /* mlockall（把物理内存锁死在 RAM，禁止换页抖动） */
#include <time.h>        /* clock_gettime / clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME) */
#include <unistd.h>      /* read / write / close */

/* Linux 内核 SocketCAN 网络套接字头文件（CAN 在 Linux 里被抽象成网络 Socket） */
#include <linux/can.h>     /* struct canfd_frame / CANFD_MTU / CANFD_BRS / CAN_SFF_MASK */
#include <linux/can/raw.h> /* CAN_RAW / CAN_RAW_FD_FRAMES / CAN_RAW_FILTER / struct can_filter */
#include <net/if.h>        /* struct ifreq / IFNAMSIZ（用来把网卡名 "vcan0" 查成内核编号） */
#include <sys/ioctl.h>     /* ioctl(SIOCGIFINDEX) */
#include <sys/socket.h>    /* socket(PF_CAN, ...) / setsockopt / bind */
#include <sys/time.h>      /* struct timeval（用于设置 SO_RCVTIMEO 接收超时） */

/* 由 tools/gen_protocol.py 从 docs/contracts/protocol.json 自动生成的 C 契约头文件 */
#include "omni_proto.h"

/* 全局退出开关：设为 false 后两个工作线程会在下次循环优雅退出（不用暴力 pthread_cancel） */
static atomic_bool g_running = true;

/* 两把互斥锁（职责分离，避免收发阻塞影响状态读取）：
 * - g_state_mtx：保护下面所有被 ctrl 和 rx 两个线程共享的状态变量（类比 Zephyr Zbus / 车企 RTE 保护）
 * - g_tx_mtx   ：保护 write(g_can_sock) 串行发帧（因为 ctrl 线程发 0x201，rx 线程也发 0x302 应答）
 */
static pthread_mutex_t g_state_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_tx_mtx = PTHREAD_MUTEX_INITIALIZER;

/* ---- 被 g_state_mtx 保护的 M-core 内部状态（等价于 main.c 里的 Zbus 通道内容） ---- */
static int g_can_sock = -1;                                    /* SocketCAN 文件描述符（fd） */
static uint8_t g_fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;       /* 当前状态机，默认上电锁止 */
static uint16_t g_veto_mask = 0U;                              /* 安全否决位图（全 0 才允许进入 ACTIVE） */
static uint16_t g_last_cmd_seq = 0U;                           /* 最近收到的合法 0x101 序号，回填进 echo_cmd_seq 供对端算 RTT */
static int64_t g_last_hb_ns = 0;                               /* 最近一次喂狗的单调时间戳（纳秒；0 表示尚未收到过首帧心跳） */
static int16_t g_vx_cmd = 0;                                   /* 上位机期望线速度 (mm/s) */
static int16_t g_wz_cmd = 0;                                   /* 上位机期望角速度 (mrad/s) */
static uint8_t g_req_state = OMNI_FSM_STATE_IDLE_LOCKED;       /* 上位机请求切换的目标状态 */
static int16_t g_vx_act = 0;                                   /* 模拟输出线速度（仅 ACTIVE 态生效，否则强制归 0） */
static int16_t g_wz_act = 0;                                   /* 模拟输出角速度 */
static uint16_t g_tx_seq = 0U;                                 /* M-core 发出遥测的递增序列号 */
static int64_t g_max_jitter_us = 0;                            /* 记录 100Hz 定时唤醒出现过的最大延迟抖动（微秒） */

/* 信号处理函数：当终端按下 Ctrl+C (SIGINT) 或收到 kill (SIGTERM) 时触发，只改原子标志位 */
static void handle_signal(int sig)
{
    (void)sig; /* 消除未使用参数警告 */
    atomic_store(&g_running, false);
}

/* CAN-FD 物理规范离散长度对齐：
 * 传统 CAN-FD 协议的 DLC 只允许 0..8, 12, 16, 20, 24, 32, 48, 64 这几档长度；
 * 比如 26B 的 TLM_CHASSIS_FAST 必须向上对齐到 32B，58B 的 SYS_MGMT 必须对齐到 64B。
 */
static uint8_t canfd_discrete_len(size_t n)
{
    if (n <= 8U) {
        return (uint8_t)n;
    }
    static const uint8_t dlc_lens[] = {12U, 16U, 20U, 24U, 32U, 48U, 64U};
    for (size_t i = 0; i < sizeof(dlc_lens); i++) {
        if (n <= dlc_lens[i]) {
            return dlc_lens[i];
        }
    }
    return 64U;
}

/* 给 struct timespec 安全加上指定纳秒数（把超过 1 秒 = 10^9 纳秒的部分进位到 tv_sec） */
static void timespec_add_ns(struct timespec *ts, int64_t ns)
{
    ts->tv_nsec += (long)ns;
    while (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec += 1;
    }
}

/* 把 timespec 转成纯 int64 纳秒时间戳，方便做时间差计算 */
static int64_t timespec_to_ns(const struct timespec *ts)
{
    return (int64_t)ts->tv_sec * 1000000000LL + (int64_t)ts->tv_nsec;
}

/* 打包并发送一帧 CAN-FD 报文到 SocketCAN */
static int send_canfd_frame(uint32_t can_id, const void *payload, size_t len)
{
    struct canfd_frame frame;
    memset(&frame, 0, sizeof(frame));            /* 先整帧清零，保证多余补齐字节都是 0x00 */
    frame.can_id = can_id;                       /* 填入标准 11 位 CAN ID（如 0x201 / 0x302） */
    frame.len = canfd_discrete_len(len);         /* 向上对齐到合法 CAN-FD 离散长度 */
    frame.flags = CANFD_BRS;                     /* Bit Rate Switch：数据段启用高速率（5Mbps）标志 */
    memcpy(frame.data, payload, len);            /* 把打包好的协议结构体拷贝进 64B 数据区 */

    pthread_mutex_lock(&g_tx_mtx);               /* 加发送锁防止两个线程并发写 socket */
    ssize_t nbytes = write(g_can_sock, &frame, CANFD_MTU); /* 必须整整写入 CANFD_MTU (72 字节) 内核才当成 CAN-FD 帧 */
    pthread_mutex_unlock(&g_tx_mtx);
    return (nbytes == (ssize_t)CANFD_MTU) ? 0 : -1;
}

/* 构造并回复 0x302 SYS_MGMT_RSP 管理应答帧 */
static void send_mgmt_rsp(uint8_t msg_type, uint8_t status, uint16_t seq_id, uint32_t arg_u32)
{
    omni_sys_mgmt_rsp_t rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.msg_type = msg_type;
    rsp.status = status;                         /* 0 = OK */
    rsp.seq_id = seq_id;                         /* 回显请求方的事务序号 */
    rsp.arg_u32 = arg_u32;
    /* 对除末尾 2 字节 crc16 之外的所有字段计算 CRC-16/CCITT-FALSE */
    rsp.crc16 = omni_crc16_ccitt((const uint8_t *)&rsp, sizeof(rsp) - sizeof(uint16_t));
    (void)send_canfd_frame(OMNI_CAN_ID_SYS_MGMT_RSP, &rsp, sizeof(rsp));
}

/* ---- 线程 1：100Hz 硬实时安全控制与遥测发送线程（等价于 Zephyr 的 Thread_Ctrl） ---- */
static void *ctrl_100hz_thread(void *arg)
{
    (void)arg;
    struct timespec next_tick;
    /* 永远使用 CLOCK_MONOTONIC（系统启动后的单调时钟，不会被联网校时 NTP 跳变搞乱） */
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    while (atomic_load(&g_running)) {
        /* 推进下一次唤醒的绝对时刻：+10ms (10,000,000 ns) -> 100Hz */
        timespec_add_ns(&next_tick, 10LL * 1000LL * 1000LL);

        /* TIMER_ABSTIME = 绝对时间睡眠（等价于 RTOS vTaskDelayUntil，消除代码耗时带来的周期累积漂移） */
        int rc;
        do {
            rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL);
        } while (rc == EINTR && atomic_load(&g_running)); /* 若睡眠中途被系统信号打断，只要没要求退出就继续睡到点 */

        if (!atomic_load(&g_running)) {
            break;
        }

        /* 刚睡醒，立刻打表：实际醒来时刻 - 计划唤醒时刻 = 本周期调度抖动（微秒） */
        struct timespec now_ts;
        clock_gettime(CLOCK_MONOTONIC, &now_ts);
        int64_t now_ns = timespec_to_ns(&now_ts);
        int64_t jitter_us = (now_ns - timespec_to_ns(&next_tick)) / 1000LL;

        omni_tlm_chassis_fast_t tlm;
        memset(&tlm, 0, sizeof(tlm));

        /* ---- 临界区开始：读/改共享状态并拍下遥测快照（绝对禁止在持锁期间做系统调用写 socket） ---- */
        pthread_mutex_lock(&g_state_mtx);
        if (jitter_us > g_max_jitter_us) {
            g_max_jitter_us = jitter_us;
        }

        /* 1. 200ms 看门狗判决：一旦开始接收过心跳 (g_last_hb_ns > 0) 且超过 200ms 没收到新心跳 */
        if (g_last_hb_ns > 0 &&
            (now_ns - g_last_hb_ns) > (int64_t)OMNI_WATCHDOG_TIMEOUT_MS * 1000000LL) {
            /* 仅在首次超时切入时打印一次错误日志，避免 100Hz 疯狂刷屏 */
            if ((g_veto_mask & OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT) == 0U) {
                fprintf(stderr, "[mcore] watchdog timeout (>%ums): SAFE_STOP\n",
                        OMNI_WATCHDOG_TIMEOUT_MS);
            }
            g_veto_mask |= OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
            g_fsm_state = OMNI_FSM_STATE_SAFE_STOP;
            g_vx_act = 0; /* 强行归零执行速度 */
            g_wz_act = 0;
        } else if (g_veto_mask == 0U) {
            /* 2. 只有当安全否决位图全 0 时，才响应上位机的状态请求 */
            if (g_req_state == OMNI_FSM_STATE_ACTIVE) {
                g_fsm_state = OMNI_FSM_STATE_ACTIVE;
                g_vx_act = g_vx_cmd;
                g_wz_act = g_wz_cmd;
            } else {
                g_fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
                g_vx_act = 0;
                g_wz_act = 0;
            }
        }

        /* 3. 把当前状态填进待发送的 0x201 遥测结构体 */
        tlm.seq_id = ++g_tx_seq;
        tlm.m_ts_ms = (uint32_t)(now_ns / 1000000LL);
        tlm.echo_cmd_seq = g_last_cmd_seq;
        tlm.vx_act_mm_s = g_vx_act;
        tlm.wz_act_mrad_s = g_wz_act;
        tlm.fsm_state = g_fsm_state;
        tlm.fault_bits = g_veto_mask;
        pthread_mutex_unlock(&g_state_mtx);
        /* ---- 临界区结束 ---- */

        /* 锁外算 CRC 并往 vcan0 发帧，减少持锁时间 */
        tlm.crc16 = omni_crc16_ccitt((const uint8_t *)&tlm, sizeof(tlm) - sizeof(uint16_t));
        (void)send_canfd_frame(OMNI_CAN_ID_TLM_CHASSIS_FAST, &tlm, sizeof(tlm));
    }
    return NULL;
}

/* ---- 线程 2：CAN-FD 接收与协议解析线程（等价于 Zephyr 的 Thread_Bus） ---- */
static void *bus_rx_thread(void *arg)
{
    (void)arg;
    struct canfd_frame frame;

    while (atomic_load(&g_running)) {
        /* 从 SocketCAN 阻塞读 1 帧；因为前面配了 100ms SO_RCVTIMEO，没帧时每 100ms 会醒来检查 g_running */
        ssize_t nbytes = read(g_can_sock, &frame, sizeof(frame));
        if (nbytes < 0) {
            /* EAGAIN/EWOULDBLOCK 代表 100ms 超时正常醒来，EINTR 代表被信号中断，都继续循环查退出标志 */
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                continue;
            }
            perror("[mcore] read");
            break;
        }
        /* 保护性检查：至少得是一个完整的经典 CAN 帧大小 (16B) */
        if ((size_t)nbytes < CAN_MTU) {
            continue;
        }

        /* 用 CAN_SFF_MASK (0x7FF) 屏蔽掉高位标志位，取出纯粹的 11 位标准 CAN ID */
        uint32_t can_id = frame.can_id & CAN_SFF_MASK;

        /* 分支 A：收到 0x101 CMD_MOTION_HB（运动控制 + 心跳帧） */
        if (can_id == OMNI_CAN_ID_CMD_MOTION_HB && frame.len >= sizeof(omni_cmd_motion_hb_t)) {
            omni_cmd_motion_hb_t cmd;
            /* 安全做法：先 memcpy 到栈变量再访问，防止某些架构下直接指针强转触发非对齐访问异常 */
            memcpy(&cmd, frame.data, sizeof(cmd));
            uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&cmd, sizeof(cmd) - sizeof(uint16_t));

            struct timespec now_ts;
            clock_gettime(CLOCK_MONOTONIC, &now_ts);
            int64_t now_ns = timespec_to_ns(&now_ts);

            pthread_mutex_lock(&g_state_mtx);
            if (cmd.crc16 != exp_crc) {
                /* 软件 CRC 校验失败：立刻拉响 CRC_ERROR_BURST 否决并紧急停车 */
                g_veto_mask |= OMNI_SAFETY_VETO_CRC_ERROR_BURST;
                g_fsm_state = OMNI_FSM_STATE_SAFE_STOP;
                g_vx_act = 0;
                g_wz_act = 0;
                fprintf(stderr, "[mcore] CRC mismatch on CMD_MOTION_HB\n");
            } else {
                /* 合法帧：刷新指令序号、最新运动目标与看门狗喂狗时间戳 */
                g_last_cmd_seq = cmd.seq_id;
                g_last_hb_ns = now_ns;
                g_vx_cmd = cmd.vx_mm_s;
                g_wz_cmd = cmd.wz_mrad_s;
                g_req_state = cmd.req_state;
            }
            pthread_mutex_unlock(&g_state_mtx);

        /* 分支 B：收到 0x301 SYS_MGMT_REQ（系统管理请求，如 CLEAR_FAULT） */
        } else if (can_id == OMNI_CAN_ID_SYS_MGMT_REQ &&
                   frame.len >= sizeof(omni_sys_mgmt_req_t)) {
            omni_sys_mgmt_req_t req;
            memcpy(&req, frame.data, sizeof(req));
            uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&req, sizeof(req) - sizeof(uint16_t));

            if (req.crc16 == exp_crc && req.msg_type == OMNI_MGMT_MSG_TYPE_CLEAR_FAULT) {
                struct timespec now_ts;
                clock_gettime(CLOCK_MONOTONIC, &now_ts);
                int64_t now_ns = timespec_to_ns(&now_ts);

                /* ★ 关键并发顺序（和 main.c 修复的隐患完全一致）：
                 * 在同一把 g_state_mtx 锁内先清零残留速度目标并把 g_last_hb_ns 刷新成当前时刻，
                 * 再清零 g_veto_mask 切回 IDLE_LOCKED，防止 ctrl 线程一醒来看到过期时间戳立刻二次超时！
                 */
                pthread_mutex_lock(&g_state_mtx);
                g_vx_cmd = 0;
                g_wz_cmd = 0;
                g_req_state = OMNI_FSM_STATE_IDLE_LOCKED;
                g_last_hb_ns = now_ns;
                g_veto_mask = 0U;
                g_fsm_state = OMNI_FSM_STATE_IDLE_LOCKED;
                g_vx_act = 0;
                g_wz_act = 0;
                pthread_mutex_unlock(&g_state_mtx);

                /* 锁外回发 0x302 SYS_MGMT_RSP 确认故障已清除 */
                send_mgmt_rsp(req.msg_type, 0U, req.seq_id, 0U);
                fprintf(stderr, "[mcore] CLEAR_FAULT -> IDLE_LOCKED\n");
            }
        }
    }
    return NULL;
}

/* 打开并配置 Linux SocketCAN CAN-FD 套接字 */
static int open_canfd_socket(const char *iface)
{
    /* 1. 创建原始 CAN 协议族套接字（PF_CAN + SOCK_RAW + CAN_RAW） */
    int sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock < 0) {
        perror("socket(PF_CAN)");
        return -1;
    }

    /* 2. 必须开启 CAN_RAW_FD_FRAMES，否则内核只允许收发传统 8 字节 CAN 2.0 帧 */
    int enable_canfd = 1;
    if (setsockopt(sock, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) < 0) {
        perror("setsockopt(CAN_RAW_FD_FRAMES)");
        close(sock);
        return -1;
    }

    /* 3. 配置内核级接收过滤器（等价于 MCU FDCAN 硬件过滤器）：
     *    只接收 0x101 与 0x301；自己发出去回环上来的 0x201/0x302 由内核直接丢弃，不唤醒 rx 线程！
     */
    struct can_filter filters[2] = {
        { .can_id = OMNI_CAN_ID_CMD_MOTION_HB, .can_mask = CAN_SFF_MASK },
        { .can_id = OMNI_CAN_ID_SYS_MGMT_REQ, .can_mask = CAN_SFF_MASK },
    };
    if (setsockopt(sock, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters)) < 0) {
        perror("setsockopt(CAN_RAW_FILTER)");
        close(sock);
        return -1;
    }

    /* 4. 设置 100ms 接收超时，保证按 Ctrl+C 后 bus_rx_thread 最多 100ms 就能醒来退出 */
    struct timeval tv = { .tv_sec = 0, .tv_usec = 100000 };
    if (setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        perror("setsockopt(SO_RCVTIMEO)");
        close(sock);
        return -1;
    }

    /* 5. 通过网卡名字（如 "vcan0" 或真机 "can0"）查出内核分配的网卡索引号 ifindex */
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", iface);
    if (ioctl(sock, SIOCGIFINDEX, &ifr) < 0) {
        perror("ioctl(SIOCGIFINDEX)");
        close(sock);
        return -1;
    }

    /* 6. 把套接字绑定到该 CAN 网卡上，正式开始收发 */
    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind(AF_CAN)");
        close(sock);
        return -1;
    }
    return sock;
}

int main(int argc, char **argv)
{
    const char *iface = "vcan0";
    int sched_fifo_prio = 0; /* 0 = 使用默认 SCHED_OTHER；>0 = 启用 SCHED_FIFO 实时优先级 (1~99) */
    int pin_cpu = -1;        /* -1 = 不绑核；>=0 = 绑定 ctrl 线程到指定 CPU 核心号 */

    /* 1. 解析命令行参数 */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            iface = argv[++i];
        } else if (strcmp(argv[i], "--sched-fifo") == 0 && i + 1 < argc) {
            sched_fifo_prio = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--cpu") == 0 && i + 1 < argc) {
            pin_cpu = atoi(argv[++i]);
        } else {
            fprintf(stderr, "Usage: %s [--iface vcan0] [--sched-fifo PRIO] [--cpu CORE]\n", argv[0]);
            return 2;
        }
    }

    /* 2. 注册 Ctrl+C (SIGINT) 和 kill (SIGTERM) 信号处理器，实现优雅退出 */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* 3. 打开 CAN-FD 网卡 */
    g_can_sock = open_canfd_socket(iface);
    if (g_can_sock < 0) {
        return 1;
    }

    /* 4. 实时模式下锁定当前及未来所有虚拟内存页到物理 RAM，避免缺页中断引发几十 ms 卡顿 */
    if (sched_fifo_prio > 0) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
            perror("[mcore] mlockall warning");
        }
    }

    /* 5. 配置 ctrl_100hz_thread 的线程属性（调度策略 + 优先级 + CPU 绑核） */
    pthread_attr_t ctrl_attr;
    pthread_attr_init(&ctrl_attr);

    if (sched_fifo_prio > 0) {
        struct sched_param sp = { .sched_priority = sched_fifo_prio };
        pthread_attr_setschedpolicy(&ctrl_attr, SCHED_FIFO);
        pthread_attr_setschedparam(&ctrl_attr, &sp);
        /* ★ 必踩大坑防护：必须设 PTHREAD_EXPLICIT_SCHED，否则默认会继承主线程的 SCHED_OTHER 而静默失效！ */
        pthread_attr_setinheritsched(&ctrl_attr, PTHREAD_EXPLICIT_SCHED);
    }

    if (pin_cpu >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET((size_t)pin_cpu, &cpuset); /* 只把第 pin_cpu 号核加进允许集合 */
        pthread_attr_setaffinity_np(&ctrl_attr, sizeof(cpuset), &cpuset);
    }

    /* 6. 启动两个工作线程（先启动 ctrl，再启动 rx；rx 用默认普通属性即可） */
    pthread_t ctrl_tid, rx_tid;
    int rc = pthread_create(&ctrl_tid, &ctrl_attr, ctrl_100hz_thread, NULL);
    pthread_attr_destroy(&ctrl_attr); /* 属性模板用完即可销毁，不影响已创建的线程 */
    if (rc != 0) {
        fprintf(stderr, "pthread_create(ctrl): %s (tip: --sched-fifo requires sudo or CAP_SYS_NICE)\n",
                strerror(rc));
        close(g_can_sock);
        return 1;
    }

    rc = pthread_create(&rx_tid, NULL, bus_rx_thread, NULL);
    if (rc != 0) {
        fprintf(stderr, "pthread_create(rx): %s\n", strerror(rc));
        atomic_store(&g_running, false);
        pthread_join(ctrl_tid, NULL);
        close(g_can_sock);
        return 1;
    }

    fprintf(stderr, "[mcore] SocketCAN simulator ready on %s (fifo=%d, cpu=%d, watchdog=%ums)\n",
            iface, sched_fifo_prio, pin_cpu, OMNI_WATCHDOG_TIMEOUT_MS);

    /* 7. 优雅退出的第 2 拍：主线程阻塞等待两个工人线程全部安全下班 */
    pthread_join(ctrl_tid, NULL);
    pthread_join(rx_tid, NULL);

    /* 8. 第 3 拍：全员下班后再打印最大抖动、关闭 socket 并销毁互斥锁 */
    fprintf(stderr, "[mcore] stopped. max_ctrl_jitter_us=%" PRId64 "\n", g_max_jitter_us);
    close(g_can_sock);
    pthread_mutex_destroy(&g_state_mtx);
    pthread_mutex_destroy(&g_tx_mtx);
    return 0;
}
