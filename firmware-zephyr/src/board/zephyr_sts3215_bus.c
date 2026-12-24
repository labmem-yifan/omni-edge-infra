/*
 * Zephyr 板级 HAL 插件：封装 NUCLEO-H723ZG USART6 (1Mbps) 中断缓冲舵机总线与低优先级 BMI160 采样。
 *
 * 关键硬件防坑：
 *   - 1Mbps 下轮询加 k_busy_wait 必触发 STM32H7 USART6 ORE（Overrun Error）锁死 RX；
 *     故采用中断驱动 SPSC 环形缓冲 + uart_err_check() 清错 + 收齐应答帧/300us 静默提前返回。
 *   - BMI160 I2C 采样下放至系统工作队列 k_work_delayable（非阻塞发布快照），严禁卡住 100Hz 安全线程；
 *     陀螺仪量纲按 0.1 dps/LSB（ddeg/s）打包 int16_t，完整覆盖 ±2000 dps 量程无削顶。
 */
#include "zephyr_sts3215_bus.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <string.h>

#if defined(CONFIG_I2C)
#include <zephyr/drivers/i2c.h>
#endif

LOG_MODULE_REGISTER(omni_sts_hal, LOG_LEVEL_INF);

#define STS_RX_RING_SIZE 128U
#define STS_INTERFRAME_QUIET_US 300U
#define STS_EXPECTED_TLM_RSP_LEN 21U
#define STS_TX_GAP_US 150U

#define BMI160_ADDR_PRIMARY 0x68U
#define BMI160_ADDR_ALT     0x69U
#define BMI160_REG_CHIP_ID  0x00U
#define BMI160_CHIP_ID_VAL  0xD1U
#define BMI160_REG_DATA_GYR 0x0CU
#define BMI160_REG_CMD      0x7EU
#define BMI160_CMD_ACC_NORM 0x11U
#define BMI160_CMD_GYR_NORM 0x15U
#define IMU_STALE_MS        200

struct zephyr_sts_ctx {
    const struct device *uart_dev;
    const struct device *i2c_dev;
    uint16_t imu_addr;
    bool imu_ready;

    uint8_t rx_ring[STS_RX_RING_SIZE];
    atomic_t rx_head;
    atomic_t rx_tail;

    struct k_spinlock imu_lock;
    int16_t imu_accel_mg[3];
    int16_t imu_gyro_ddeg_s[3]; /* 单位：0.1 dps/LSB（±20000 覆盖 ±2000°/s 满量程） */
    int64_t imu_last_ok_ms;
    bool imu_valid;
    struct k_work_delayable imu_work;
};

static struct zephyr_sts_ctx g_ctx;

static void rx_ring_reset(struct zephyr_sts_ctx *c)
{
    atomic_set(&c->rx_head, 0);
    atomic_set(&c->rx_tail, 0);
}

static bool rx_ring_pop(struct zephyr_sts_ctx *c, uint8_t *out)
{
    const uint32_t tail = (uint32_t)atomic_get(&c->rx_tail);
    const uint32_t head = (uint32_t)atomic_get(&c->rx_head);
    if (tail == head) {
        return false;
    }
    *out = c->rx_ring[tail & (STS_RX_RING_SIZE - 1U)];
    atomic_set(&c->rx_tail, (atomic_val_t)(tail + 1U));
    return true;
}

#if defined(CONFIG_UART_INTERRUPT_DRIVEN)
static void sts_uart_isr(const struct device *dev, void *user_data)
{
    struct zephyr_sts_ctx *c = (struct zephyr_sts_ctx *)user_data;
    while (uart_irq_update(dev) > 0 && uart_irq_rx_ready(dev) > 0) {
        uint8_t byte = 0U;
        while (uart_fifo_read(dev, &byte, 1) == 1) {
            const uint32_t head = (uint32_t)atomic_get(&c->rx_head);
            const uint32_t tail = (uint32_t)atomic_get(&c->rx_tail);
            if ((head - tail) < STS_RX_RING_SIZE) {
                c->rx_ring[head & (STS_RX_RING_SIZE - 1U)] = byte;
                atomic_set(&c->rx_head, (atomic_val_t)(head + 1U));
            }
        }
    }
}
#endif

static int hal_uart_tx_only(void *ctx, const uint8_t *tx, size_t tx_len, uint32_t timeout_ms)
{
    ARG_UNUSED(timeout_ms);
    struct zephyr_sts_ctx *c = (struct zephyr_sts_ctx *)ctx;
    if (c == NULL || c->uart_dev == NULL || tx == NULL || tx_len == 0U) {
        return -1;
    }
    for (size_t i = 0U; i < tx_len; ++i) {
        uart_poll_out(c->uart_dev, tx[i]);
    }
    /* 广播帧间留 150us 静默，避免连续发帧时舵机 MCU 吞掉第 2 帧 */
    k_busy_wait(STS_TX_GAP_US);
    return 0;
}

static int hal_uart_tx_rx(
    void *ctx,
    const uint8_t *tx,
    size_t tx_len,
    uint8_t *rx,
    size_t rx_cap,
    size_t *rx_len,
    uint32_t timeout_ms)
{
    struct zephyr_sts_ctx *c = (struct zephyr_sts_ctx *)ctx;
    if (c == NULL || c->uart_dev == NULL || tx == NULL || rx == NULL || rx_len == NULL) {
        return -1;
    }
    *rx_len = 0U;

    /* 先清 STM32H7 ORE/FE/NE 错误标志，避免硬件接收移位寄存器锁死 */
    (void)uart_err_check(c->uart_dev);
    rx_ring_reset(c);

    for (size_t i = 0U; i < tx_len; ++i) {
        uart_poll_out(c->uart_dev, tx[i]);
    }

    const int64_t deadline = k_uptime_get() + (int64_t)((timeout_ms > 0U) ? timeout_ms : 2U);
    uint32_t last_rx_cyc = k_cycle_get_32();
    size_t got = 0U;
    const size_t full_tlm_with_echo = tx_len + STS_EXPECTED_TLM_RSP_LEN;

    while (got < rx_cap) {
        uint8_t ch = 0U;
        bool progressed = false;
#if defined(CONFIG_UART_INTERRUPT_DRIVEN)
        while (got < rx_cap && rx_ring_pop(c, &ch)) {
            rx[got++] = ch;
            progressed = true;
        }
#else
        while (got < rx_cap && uart_poll_in(c->uart_dev, &ch) == 0) {
            rx[got++] = ch;
            progressed = true;
        }
#endif
        if (progressed) {
            last_rx_cyc = k_cycle_get_32();
            if (got >= full_tlm_with_echo) {
                break; /* 已收齐回显 + 15B 遥测应答，立刻提前返回 */
            }
            continue;
        }
        const uint32_t quiet_us = k_cyc_to_us_floor32(k_cycle_get_32() - last_rx_cyc);
        if (got >= (tx_len + 6U) && quiet_us >= STS_INTERFRAME_QUIET_US) {
            break; /* 短帧（如 Reg33 单字节读）静默 300us 后提前返回 */
        }
        if (k_uptime_get() >= deadline) {
            break;
        }
        k_busy_wait(20U);
    }

    *rx_len = got;
    return (got > 0U) ? 0 : -2;
}

static int hal_imu_read(void *ctx, int16_t accel_mg[3], int16_t gyro_ddeg_s[3])
{
    struct zephyr_sts_ctx *c = (struct zephyr_sts_ctx *)ctx;
    if (c == NULL || !c->imu_ready) {
        return -1;
    }

    /* 100Hz 控制线程仅做无阻塞快照读取，I2C 故障或超时绝不卡死看门狗 */
    k_spinlock_key_t key = k_spin_lock(&c->imu_lock);
    const bool ok = c->imu_valid && ((k_uptime_get() - c->imu_last_ok_ms) <= IMU_STALE_MS);
    if (ok) {
        memcpy(accel_mg, c->imu_accel_mg, sizeof(c->imu_accel_mg));
        memcpy(gyro_ddeg_s, c->imu_gyro_ddeg_s, sizeof(c->imu_gyro_ddeg_s));
    }
    k_spin_unlock(&c->imu_lock, key);
    return ok ? 0 : -2;
}

#if defined(CONFIG_I2C)
static int16_t le_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static void imu_work_handler(struct k_work *work)
{
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct zephyr_sts_ctx *c = CONTAINER_OF(dwork, struct zephyr_sts_ctx, imu_work);
    if (c->imu_ready && c->i2c_dev != NULL) {
        uint8_t raw[12] = {0};
        if (i2c_burst_read(c->i2c_dev, c->imu_addr, BMI160_REG_DATA_GYR, raw, sizeof(raw)) == 0) {
            int16_t acc[3];
            int16_t gyr[3];
            for (int i = 0; i < 3; ++i) {
                const int32_t g_raw = (int32_t)le_i16(&raw[i * 2]);
                const int32_t a_raw = (int32_t)le_i16(&raw[6 + i * 2]);
                /* ±2000 dps (16.4 LSB/(°/s)) -> 0.1 dps/LSB (±20000 不溢 int16_t) */
                gyr[i] = (int16_t)((g_raw * 100) / 164);
                acc[i] = (int16_t)((a_raw * 1000) / 16384);
            }
            k_spinlock_key_t key = k_spin_lock(&c->imu_lock);
            memcpy(c->imu_accel_mg, acc, sizeof(acc));
            memcpy(c->imu_gyro_ddeg_s, gyr, sizeof(gyr));
            c->imu_last_ok_ms = k_uptime_get();
            c->imu_valid = true;
            k_spin_unlock(&c->imu_lock, key);
        } else {
            k_spinlock_key_t key = k_spin_lock(&c->imu_lock);
            c->imu_valid = false;
            k_spin_unlock(&c->imu_lock, key);
        }
    }
    (void)k_work_schedule(&c->imu_work, K_MSEC(20));
}

static void probe_bmi160(struct zephyr_sts_ctx *c)
{
    c->imu_ready = false;
    c->imu_valid = false;
    if (c->i2c_dev == NULL || !device_is_ready(c->i2c_dev)) {
        LOG_WRN("BMI160 I2C bus not ready, running without IMU");
        return;
    }

    const uint16_t candidates[2] = {BMI160_ADDR_PRIMARY, BMI160_ADDR_ALT};
    for (size_t i = 0U; i < 2U; ++i) {
        uint8_t chip_id = 0U;
        if (i2c_reg_read_byte(c->i2c_dev, candidates[i], BMI160_REG_CHIP_ID, &chip_id) == 0 &&
            chip_id == BMI160_CHIP_ID_VAL) {
            c->imu_addr = candidates[i];
            if (i2c_reg_write_byte(c->i2c_dev, c->imu_addr, BMI160_REG_CMD, BMI160_CMD_ACC_NORM) != 0) {
                LOG_WRN("BMI160 accel wakeup write failed");
                return;
            }
            k_msleep(10);
            if (i2c_reg_write_byte(c->i2c_dev, c->imu_addr, BMI160_REG_CMD, BMI160_CMD_GYR_NORM) != 0) {
                LOG_WRN("BMI160 gyro wakeup write failed");
                return;
            }
            /* BMI160 陀螺仪从 Suspend 切 Normal 模式手册要求最长约 80ms */
            k_msleep(85);
            c->imu_ready = true;
            k_work_init_delayable(&c->imu_work, imu_work_handler);
            (void)k_work_schedule(&c->imu_work, K_MSEC(10));
            LOG_INF("BMI160 online at I2C 0x%02x (50Hz async workqueue)", c->imu_addr);
            return;
        }
    }
    LOG_WRN("BMI160 not detected on 0x68/0x69, continuing with graceful degradation");
}
#endif

int omni_zephyr_sts3215_bus_init(sts3215_bus_ops_t *out_ops, void **out_ctx)
{
    if (out_ops == NULL || out_ctx == NULL) {
        return -1;
    }
#if !DT_NODE_HAS_STATUS(DT_ALIAS(servo_uart), okay)
    LOG_ERR("DT alias servo_uart missing or disabled");
    return -2;
#else
    g_ctx.uart_dev = DEVICE_DT_GET(DT_ALIAS(servo_uart));
    if (!device_is_ready(g_ctx.uart_dev)) {
        LOG_ERR("servo_uart device not ready");
        return -3;
    }
    rx_ring_reset(&g_ctx);
#if defined(CONFIG_UART_INTERRUPT_DRIVEN)
    uart_irq_rx_disable(g_ctx.uart_dev);
    uart_irq_callback_user_data_set(g_ctx.uart_dev, sts_uart_isr, &g_ctx);
    uart_irq_rx_enable(g_ctx.uart_dev);
#endif
#if defined(CONFIG_I2C) && DT_NODE_HAS_STATUS(DT_ALIAS(imu_i2c), okay)
    g_ctx.i2c_dev = DEVICE_DT_GET(DT_ALIAS(imu_i2c));
    probe_bmi160(&g_ctx);
#else
    g_ctx.i2c_dev = NULL;
    g_ctx.imu_ready = false;
#endif
    out_ops->uart_tx_rx = hal_uart_tx_rx;
    out_ops->uart_tx_only = hal_uart_tx_only;
    out_ops->imu_read = hal_imu_read;
    *out_ctx = &g_ctx;
    return 0;
#endif
}
