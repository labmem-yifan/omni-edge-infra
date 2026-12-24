/*
 * Zephyr 板级 HAL 插件：封装 NUCLEO-H723ZG USART6 (1Mbps) 舵机总线与 I2C1 BMI160 读取。
 *
 * SOA 边界：仅在 CONFIG_OMNI_BODY_TENTACLE_STS3215=y 时参与编译；
 * 零动态分配、全操作带 uptime 截止超时；IMU 掉线仅返回 -1 交由适配器优雅降级。
 */
#include "zephyr_sts3215_bus.h"

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(omni_sts_hal, LOG_LEVEL_INF);

#define BMI160_ADDR_PRIMARY 0x68U
#define BMI160_ADDR_ALT     0x69U
#define BMI160_REG_CHIP_ID  0x00U
#define BMI160_CHIP_ID_VAL  0xD1U
#define BMI160_REG_DATA_GYR 0x0CU
#define BMI160_REG_CMD      0x7EU
#define BMI160_CMD_ACC_NORM 0x11U
#define BMI160_CMD_GYR_NORM 0x15U

struct zephyr_sts_ctx {
    const struct device *uart_dev;
    const struct device *i2c_dev;
    uint16_t imu_addr;
    bool imu_ready;
};

static struct zephyr_sts_ctx g_ctx;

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

    /* 发送前先排空残留 RX FIFO 字节，防止上一拍迟到噪声污染本拍 */
    uint8_t dump = 0U;
    while (uart_poll_in(c->uart_dev, &dump) == 0) {
    }

    for (size_t i = 0U; i < tx_len; ++i) {
        uart_poll_out(c->uart_dev, tx[i]);
    }

    const int64_t deadline = k_uptime_get() + (int64_t)((timeout_ms > 0U) ? timeout_ms : 3U);
    size_t got = 0U;
    while (got < rx_cap) {
        uint8_t ch = 0U;
        if (uart_poll_in(c->uart_dev, &ch) == 0) {
            rx[got++] = ch;
            continue;
        }
        if (k_uptime_get() >= deadline) {
            break;
        }
        k_busy_wait(15U);
    }
    *rx_len = got;
    return (got > 0U) ? 0 : -2;
}

static int16_t le_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static int hal_imu_read(void *ctx, int16_t accel_mg[3], int16_t gyro_mdps[3])
{
    struct zephyr_sts_ctx *c = (struct zephyr_sts_ctx *)ctx;
    if (c == NULL || !c->imu_ready || c->i2c_dev == NULL) {
        return -1;
    }

    /* BMI160 寄存器 0x0C..0x17 连续存放 GYR(X/Y/Z) 与 ACC(X/Y/Z)，共 12 字节 */
    uint8_t raw[12] = {0};
    if (i2c_burst_read(c->i2c_dev, c->imu_addr, BMI160_REG_DATA_GYR, raw, sizeof(raw)) != 0) {
        return -2;
    }

    /* 默认量程换算：±2000dps -> ~61 mdps/LSB；±2g -> 1000/16384 mg/LSB */
    for (int i = 0; i < 3; ++i) {
        const int32_t g_raw = (int32_t)le_i16(&raw[i * 2]);
        const int32_t a_raw = (int32_t)le_i16(&raw[6 + i * 2]);
        const int32_t g_mdps = (g_raw * 61) / 1;
        gyro_mdps[i] = (g_mdps > 32767) ? 32767 : ((g_mdps < -32768) ? -32768 : (int16_t)g_mdps);
        accel_mg[i] = (int16_t)((a_raw * 1000) / 16384);
    }
    return 0;
}

static void probe_bmi160(struct zephyr_sts_ctx *c)
{
    c->imu_ready = false;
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
            (void)i2c_reg_write_byte(c->i2c_dev, c->imu_addr, BMI160_REG_CMD, BMI160_CMD_ACC_NORM);
            k_msleep(5);
            (void)i2c_reg_write_byte(c->i2c_dev, c->imu_addr, BMI160_REG_CMD, BMI160_CMD_GYR_NORM);
            k_msleep(10);
            c->imu_ready = true;
            LOG_INF("BMI160 online at I2C 0x%02x", c->imu_addr);
            return;
        }
    }
    LOG_WRN("BMI160 not detected on 0x68/0x69, continuing with graceful degradation");
}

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
#if DT_NODE_HAS_STATUS(DT_ALIAS(imu_i2c), okay)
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
