/*
 * 3-DOF 飞特 STS3215 物理触手 Body Adapter 实现（纯 C11，零动态分配）。
 * 依赖底层板级 HAL（zephyr_sts3215_bus.c）提供有界超时的 UART 中断缓冲与非阻塞 IMU 快照。
 */
#include "body_adapter_sts3215.h"
#include "sts3215_proto.h"

#include <string.h>

static struct {
    sts3215_adapter_cfg_t cfg;
    sts3215_bus_ops_t bus;
    void *ctx;
    bool configured;
    bool initialized;
    bool torque_armed;
    int16_t zero_pos[OMNI_STS3215_DOF];
} g_sts;

sts3215_adapter_cfg_t sts3215_adapter_default_cfg(void)
{
    sts3215_adapter_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.servo_ids[0] = 1U;
    cfg.servo_ids[1] = 2U;
    cfg.servo_ids[2] = 3U;
    cfg.safe_release_ticks = 250;
    cfg.safe_pull_ticks = 250;
    cfg.seam_margin_ticks = 64;
    cfg.max_delta_per_tick = 10;     /* 100Hz * 10 = 1000 ticks/s，匹配 move_speed_tps 防积分超前 */
    cfg.max_load_pm = 700U;
    cfg.contact_load_pm = 350U;
    cfg.max_temp_dc = 600;
    cfg.min_bus_mv = 9500U;          /* 12V 舵机欠压红线 9.5V */
    cfg.max_total_curr_ma = 4500U;   /* 12V 5A 电源适配器过流红线 4.5A */
    cfg.move_speed_tps = 1000U;
    cfg.io_timeout_ms = 2U;
    return cfg;
}

static bool ids_are_unique_valid(const uint8_t ids[OMNI_STS3215_DOF])
{
    for (uint8_t i = 0U; i < OMNI_STS3215_DOF; ++i) {
        if (ids[i] > 253U) {
            return false;
        }
        for (uint8_t j = (uint8_t)(i + 1U); j < OMNI_STS3215_DOF; ++j) {
            if (ids[i] == ids[j]) {
                return false;
            }
        }
    }
    return true;
}

int omni_sts3215_adapter_configure(
    const sts3215_adapter_cfg_t *cfg,
    const sts3215_bus_ops_t *bus_ops,
    void *bus_ctx)
{
    if (cfg == NULL || bus_ops == NULL ||
        bus_ops->uart_tx_rx == NULL || bus_ops->uart_tx_only == NULL) {
        return -1;
    }
    if (!ids_are_unique_valid(cfg->servo_ids)) {
        return -2;
    }
    if (cfg->safe_release_ticks <= 0 || cfg->safe_pull_ticks <= 0 ||
        cfg->seam_margin_ticks < 0 || cfg->seam_margin_ticks >= 1024 ||
        cfg->max_delta_per_tick <= 0 || cfg->io_timeout_ms == 0U) {
        return -3;
    }

    memset(&g_sts, 0, sizeof(g_sts));
    g_sts.cfg = *cfg;
    g_sts.bus = *bus_ops;
    g_sts.ctx = bus_ctx;
    g_sts.configured = true;
    return 0;
}

static int read_single_reg_u8_once(uint8_t id, uint8_t reg, uint8_t *out_val)
{
    uint8_t tx[8];
    uint8_t rx[64];
    size_t rx_len = 0U;

    int tx_n = sts3215_encode_read(id, reg, 1U, tx, sizeof(tx));
    if (tx_n <= 0) {
        return -1;
    }
    if (g_sts.bus.uart_tx_rx(g_sts.ctx, tx, (size_t)tx_n, rx, sizeof(rx), &rx_len, g_sts.cfg.io_timeout_ms) != 0) {
        return -2;
    }
    if (rx_len == 0U || rx_len > sizeof(rx)) {
        return -3;
    }

    size_t offset = 0U;
    if (rx_len >= (size_t)tx_n && memcmp(rx, tx, (size_t)tx_n) == 0) {
        offset = (size_t)tx_n;
    }
    while (offset < rx_len) {
        uint8_t err = 0U;
        uint8_t param = 0U;
        size_t param_len = 0U;
        size_t consumed = 0U;
        int rc = sts3215_parse_status_frame(&rx[offset], rx_len - offset, id, &err, &param, 1U, &param_len, &consumed);
        if (rc == 0 && param_len == 1U) {
            if (err != 0U) {
                return -5;
            }
            *out_val = param;
            return 0;
        }
        if (consumed == 0U) {
            break;
        }
        offset += consumed;
    }
    return -4;
}

static int read_single_servo_tlm_once(uint8_t id, sts3215_telemetry_t *out_tlm)
{
    uint8_t tx[8];
    uint8_t rx[64];
    size_t rx_len = 0U;

    int tx_n = sts3215_encode_read(id, STS3215_TLM_START_ADDR, STS3215_TLM_LEN, tx, sizeof(tx));
    if (tx_n <= 0) {
        return -1;
    }
    if (g_sts.bus.uart_tx_rx(g_sts.ctx, tx, (size_t)tx_n, rx, sizeof(rx), &rx_len, g_sts.cfg.io_timeout_ms) != 0) {
        return -2;
    }
    if (rx_len == 0U || rx_len > sizeof(rx)) {
        return -3;
    }

    /* 单线半双工总线常把刚发出的 TX 字节回显到 RX 前端，先跳过完全一致的前缀 */
    size_t offset = 0U;
    if (rx_len >= (size_t)tx_n && memcmp(rx, tx, (size_t)tx_n) == 0) {
        offset = (size_t)tx_n;
    }

    while (offset < rx_len) {
        uint8_t err = 0U;
        uint8_t params[STS3215_TLM_LEN];
        size_t param_len = 0U;
        size_t consumed = 0U;
        int rc = sts3215_parse_status_frame(
            &rx[offset], rx_len - offset, id, &err, params, sizeof(params), &param_len, &consumed);
        if (rc == 0) {
            if (param_len == STS3215_TLM_LEN) {
                if (err != 0U) {
                    return -5;
                }
                return sts3215_decode_telemetry(params, out_tlm);
            }
            /* 跳过与期望长度不符的残留回显帧，继续扫描后续应答 */
            offset += (consumed > 0U) ? consumed : 1U;
            continue;
        }
        if (rc == -3 && consumed > 0U) {
            offset += consumed;
            continue;
        }
        return -4;
    }
    return -4;
}

static int read_single_servo_tlm(uint8_t id, sts3215_telemetry_t *out_tlm)
{
    /* 1Mbps 杜邦线偶发 1bit EMI 噪声时允许同拍立即重试 1 次；硬件真失联或错误位仍立刻返回失败 */
    int rc = read_single_servo_tlm_once(id, out_tlm);
    if (rc == 0 || rc == -5) {
        return rc;
    }
    return read_single_servo_tlm_once(id, out_tlm);
}

static int sts_body_init(omni_body_manifest_t *out_manifest)
{
    if (!g_sts.configured || out_manifest == NULL) {
        return -1;
    }
    memset(out_manifest, 0, sizeof(*out_manifest));
    g_sts.initialized = false;
    g_sts.torque_armed = false;

    const int32_t min_allowed = (int32_t)g_sts.cfg.seam_margin_ticks;
    const int32_t max_allowed = (int32_t)STS3215_POS_MAX_TICKS - (int32_t)g_sts.cfg.seam_margin_ticks;

    for (uint8_t i = 0U; i < OMNI_STS3215_DOF; ++i) {
        /* 强制校验 Reg 33 == 0（位置伺服模式），防止舵机误留轮式速度模式上电失控狂转 */
        uint8_t mode = 0xFFU;
        if (read_single_reg_u8_once(g_sts.cfg.servo_ids[i], STS3215_REG_MODE, &mode) != 0 || mode != 0U) {
            return -5;
        }
        sts3215_telemetry_t tlm;
        if (read_single_servo_tlm(g_sts.cfg.servo_ids[i], &tlm) != 0) {
            return -2;
        }
        const int32_t zero = (int32_t)tlm.pos_ticks;
        /* 单圈绝对位置模式下若初始位置落入 0/4095 接缝禁区，拒绝上电防止整圈狂转拧断鱼线 */
        if (zero <= min_allowed || zero >= max_allowed) {
            return -3;
        }

        int32_t lo = zero - (int32_t)g_sts.cfg.safe_release_ticks;
        int32_t hi = zero + (int32_t)g_sts.cfg.safe_pull_ticks;
        if (lo < min_allowed) {
            lo = min_allowed;
        }
        if (hi > max_allowed) {
            hi = max_allowed;
        }
        if (lo >= hi) {
            return -4;
        }

        g_sts.zero_pos[i] = (int16_t)zero;
        out_manifest->cmd_min[i] = (int16_t)lo;
        out_manifest->cmd_max[i] = (int16_t)hi;
        out_manifest->max_delta_per_tick[i] = g_sts.cfg.max_delta_per_tick;
    }

    out_manifest->embodiment_id = (uint8_t)OMNI_EMBODIMENT_TYPE_TENDON_TENTACLE_3DOF;
    out_manifest->dof_count = OMNI_STS3215_DOF;
    out_manifest->ctrl_space = (uint8_t)OMNI_CTRL_SPACE_POSITION_TICKS;
    out_manifest->tactile_channels = 0U; /* SEN0705 接在 RDK X5 USB-TTL 侧 */
    out_manifest->max_load_pm = g_sts.cfg.max_load_pm;
    out_manifest->max_temp_dc = g_sts.cfg.max_temp_dc;
    out_manifest->min_bus_mv = g_sts.cfg.min_bus_mv;
    out_manifest->max_total_curr_ma = g_sts.cfg.max_total_curr_ma;
    g_sts.initialized = true;
    return 0;
}

static int sts_body_apply_cmd(const int16_t safe_vec[], uint8_t dof_count)
{
    if (!g_sts.configured || !g_sts.initialized || safe_vec == NULL || dof_count != OMNI_STS3215_DOF) {
        return -1;
    }

    if (!g_sts.torque_armed) {
        uint8_t arm_tx[8];
        int arm_n = sts3215_encode_write_u8(
            STS3215_BROADCAST_ID, STS3215_REG_TORQUE_ENABLE, 1U, arm_tx, sizeof(arm_tx));
        if (arm_n <= 0) {
            return -2;
        }
        if (g_sts.bus.uart_tx_only(g_sts.ctx, arm_tx, (size_t)arm_n, g_sts.cfg.io_timeout_ms) != 0) {
            return -3;
        }
        g_sts.torque_armed = true;
    }

    uint16_t pos_u16[OMNI_STS3215_DOF];
    uint16_t spd_u16[OMNI_STS3215_DOF];
    for (uint8_t i = 0U; i < OMNI_STS3215_DOF; ++i) {
        int32_t v = (int32_t)safe_vec[i];
        if (v < 0) {
            v = 0;
        } else if (v > (int32_t)STS3215_POS_MAX_TICKS) {
            v = (int32_t)STS3215_POS_MAX_TICKS;
        }
        pos_u16[i] = (uint16_t)v;
        spd_u16[i] = g_sts.cfg.move_speed_tps;
    }

    uint8_t tx[32];
    int tx_n = sts3215_encode_sync_write_pos(
        g_sts.cfg.servo_ids, pos_u16, spd_u16, OMNI_STS3215_DOF, tx, sizeof(tx));
    if (tx_n <= 0) {
        return -4;
    }
    if (g_sts.bus.uart_tx_only(g_sts.ctx, tx, (size_t)tx_n, g_sts.cfg.io_timeout_ms) != 0) {
        return -5;
    }
    return 0;
}

static int sts_body_read_state(omni_body_state_t *out_state, uint8_t dof_count)
{
    if (!g_sts.configured || out_state == NULL || dof_count != OMNI_STS3215_DOF) {
        return -1;
    }
    memset(out_state, 0, sizeof(*out_state));

    uint16_t min_bus_mv = 0xFFFFU;
    uint32_t total_curr_ma = 0U;
    uint16_t max_load_pm = 0U;
    int16_t max_temp_dc = -32768;

    for (uint8_t i = 0U; i < OMNI_STS3215_DOF; ++i) {
        /* 强制校验 Reg 33 == 0（位置伺服模式），防止舵机误留轮式速度模式上电失控狂转 */
        uint8_t mode = 0xFFU;
        if (read_single_reg_u8_once(g_sts.cfg.servo_ids[i], STS3215_REG_MODE, &mode) != 0 || mode != 0U) {
            return -5;
        }
        sts3215_telemetry_t tlm;
        if (read_single_servo_tlm(g_sts.cfg.servo_ids[i], &tlm) != 0) {
            return -2;
        }
        out_state->pos_vec[i] = (int16_t)tlm.pos_ticks;
        if (tlm.bus_mv < min_bus_mv) {
            min_bus_mv = tlm.bus_mv;
        }
        total_curr_ma += tlm.curr_ma;
        if (tlm.load_pm > max_load_pm) {
            max_load_pm = tlm.load_pm;
        }
        if (tlm.temp_dc > max_temp_dc) {
            max_temp_dc = tlm.temp_dc;
        }
    }

    out_state->bus_mv = (min_bus_mv == 0xFFFFU) ? 0U : min_bus_mv;
    out_state->total_curr_ma = (total_curr_ma > 65535U) ? 65535U : (uint16_t)total_curr_ma;
    out_state->max_load_pm = max_load_pm;
    out_state->max_temp_dc = max_temp_dc;
    out_state->sensor_mask = OMNI_SENSOR_MASK_ACTUATORS_3DOF;

    if (max_load_pm >= g_sts.cfg.contact_load_pm) {
        out_state->event_flags |= (uint8_t)OMNI_EVENT_FLAG_CONTACT_DETECTED;
    }

    /* 末端 IMU 属于可选辅助传感器：掉线只清有效位、不触发主执行器急停 */
    if (g_sts.bus.imu_read != NULL) {
        int16_t accel_mg[3] = {0, 0, 0};
        int16_t gyro_mdps[3] = {0, 0, 0};
        if (g_sts.bus.imu_read(g_sts.ctx, accel_mg, gyro_mdps) == 0) {
            memcpy(out_state->imu_accel_mg, accel_mg, sizeof(accel_mg));
            memcpy(out_state->imu_gyro_mdps, gyro_mdps, sizeof(gyro_mdps));
            out_state->sensor_mask |= OMNI_SENSOR_MASK_IMU_OK;
        }
    }
    return 0;
}

static void sts_body_emergency_stop(void)
{
    uint8_t relax_tx[8];
    int tx_n = sts3215_encode_write_u8(
        STS3215_BROADCAST_ID, STS3215_REG_TORQUE_ENABLE, 0U, relax_tx, sizeof(relax_tx));
    if (tx_n > 0 && g_sts.configured && g_sts.bus.uart_tx_only != NULL) {
        /* 连续广播两次 Torque Enable = 0，降低半双工瞬态干扰导致软卸力丢包的概率 */
        (void)g_sts.bus.uart_tx_only(g_sts.ctx, relax_tx, (size_t)tx_n, g_sts.cfg.io_timeout_ms);
        (void)g_sts.bus.uart_tx_only(g_sts.ctx, relax_tx, (size_t)tx_n, g_sts.cfg.io_timeout_ms);
    }
    g_sts.torque_armed = false;
}

omni_body_adapter_ops_t omni_sts3215_adapter_ops(void)
{
    omni_body_adapter_ops_t ops = {
        .body_init = sts_body_init,
        .body_apply_cmd = sts_body_apply_cmd,
        .body_read_state = sts_body_read_state,
        .body_emergency_stop = sts_body_emergency_stop,
    };
    return ops;
}

int omni_sts3215_adapter_get_zero_pos(int16_t out_zero[OMNI_STS3215_DOF])
{
    if (!g_sts.initialized || out_zero == NULL) {
        return -1;
    }
    memcpy(out_zero, g_sts.zero_pos, sizeof(g_sts.zero_pos));
    return 0;
}
