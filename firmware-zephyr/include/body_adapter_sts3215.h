/*
 * 3-DOF 飞特 STS3215 物理触手 Body Adapter 接口（严格遵循 4 函数安全铁笼契约）。
 *
 * 物理安全设计要点：
 *   1. 开机读取 3 颗舵机真实绝对位置作为 zero_pos[i]，并拒绝对落入 0/4095 接缝禁区的位置上电使能；
 *   2. 向铁笼声明相对安全窗口 [max(seam, zero-release), min(4095-seam, zero+pull)]，杜绝错指令崩断鱼线；
 *   3. 辅助 IMU（如末端 BMI160）短暂掉线时仅清零 OMNI_SENSOR_MASK_IMU_OK 并继续返回 0，防止触手突然失力砸落。
 */
#ifndef OMNI_BODY_ADAPTER_STS3215_H_
#define OMNI_BODY_ADAPTER_STS3215_H_

#include <stddef.h>
#include <stdint.h>

#include "body_adapter.h"

#define OMNI_STS3215_DOF 3U

/* 由底层板级驱动（Zephyr USART 半双工 / 宿主仿真）注入的最小 IO 虚表 */
typedef struct {
    int (*uart_tx_rx)(
        void *ctx,
        const uint8_t *tx,
        size_t tx_len,
        uint8_t *rx,
        size_t rx_cap,
        size_t *rx_len,
        uint32_t timeout_ms);
    int (*uart_tx_only)(void *ctx, const uint8_t *tx, size_t tx_len, uint32_t timeout_ms);
    /* 可选辅助传感器回调（可为 NULL；返回非零仅清 IMU 有效位，不触发急停） */
    int (*imu_read)(void *ctx, int16_t accel_mg[3], int16_t gyro_mdps[3]);
} sts3215_bus_ops_t;

typedef struct {
    uint8_t servo_ids[OMNI_STS3215_DOF];
    int16_t safe_release_ticks;
    int16_t safe_pull_ticks;
    int16_t seam_margin_ticks;
    int16_t max_delta_per_tick;
    uint16_t max_load_pm;
    uint16_t contact_load_pm;
    int16_t max_temp_dc;
    uint16_t min_bus_mv;
    uint16_t max_total_curr_ma;
    uint16_t move_speed_tps;
    uint32_t io_timeout_ms;
} sts3215_adapter_cfg_t;

/* 返回保守桌面学步默认配置（ID=1/2/3，±250 ticks，避开 0/4095 接缝 64 ticks） */
sts3215_adapter_cfg_t sts3215_adapter_default_cfg(void);

/* 在调用 omni_cage_init 之前绑定配置与底层传输回调 */
int omni_sts3215_adapter_configure(
    const sts3215_adapter_cfg_t *cfg,
    const sts3215_bus_ops_t *bus_ops,
    void *bus_ctx);

omni_body_adapter_ops_t omni_sts3215_adapter_ops(void);

/* 只读查询开机捕获的 3 路零位刻度（未完成 init 返回 -1） */
int omni_sts3215_adapter_get_zero_pos(int16_t out_zero[OMNI_STS3215_DOF]);

#endif /* OMNI_BODY_ADAPTER_STS3215_H_ */
