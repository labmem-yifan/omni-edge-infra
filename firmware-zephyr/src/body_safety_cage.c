/*
 * 人工审核的冻结安全铁笼实现（纯 C11，零动态分配，可同时在宿主 GCC 与 Zephyr 编译）。
 */
#include "body_adapter.h"

#include <string.h>

static int16_t clamp_i16(int16_t val, int16_t lo, int16_t hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static bool manifest_is_valid(const omni_body_manifest_t *m)
{
    if (m->dof_count == 0U || m->dof_count > OMNI_MAX_DOF) {
        return false;
    }
    if (m->tactile_channels > OMNI_MAX_TACTILE_CH) {
        return false;
    }
    for (uint8_t i = 0U; i < m->dof_count; ++i) {
        if (m->cmd_min[i] > m->cmd_max[i]) {
            return false;
        }
        if (m->max_delta_per_tick[i] <= 0) {
            return false;
        }
    }
    return true;
}

int omni_cage_init(omni_safety_cage_t *cage, const omni_body_adapter_ops_t *ops)
{
    if (cage == NULL || ops == NULL) {
        return -1;
    }
    memset(cage, 0, sizeof(*cage));

    if (ops->body_init == NULL || ops->body_apply_cmd == NULL ||
        ops->body_read_state == NULL || ops->body_emergency_stop == NULL) {
        return -2;
    }

    omni_body_manifest_t manifest;
    memset(&manifest, 0, sizeof(manifest));
    if (ops->body_init(&manifest) != 0) {
        return -3;
    }
    if (!manifest_is_valid(&manifest)) {
        return -4;
    }

    cage->ops = *ops;
    cage->manifest = manifest;
    cage->initialized = true;
    cage->has_last_cmd = false;
    return 0;
}

uint16_t omni_cage_step(
    omni_safety_cage_t *cage,
    bool handshake_ok,
    bool watchdog_ok,
    uint8_t fsm_state,
    const int16_t raw_cmd_vec[OMNI_MAX_DOF],
    uint8_t cmd_dof_count,
    int16_t out_safe_vec[OMNI_MAX_DOF],
    omni_body_state_t *out_state)
{
    if (out_safe_vec != NULL) {
        memset(out_safe_vec, 0, sizeof(int16_t) * OMNI_MAX_DOF);
    }
    if (out_state != NULL) {
        memset(out_state, 0, sizeof(*out_state));
    }
    if (cage == NULL || !cage->initialized || out_safe_vec == NULL || out_state == NULL) {
        return (uint16_t)OMNI_SAFETY_VETO_ESTOP_HW;
    }

    const uint8_t dof = cage->manifest.dof_count;
    if (cage->ops.body_read_state(out_state, dof) != 0) {
        cage->latched_veto_bits |= (uint16_t)OMNI_SAFETY_VETO_ESTOP_HW;
        cage->ops.body_emergency_stop();
        cage->estop_invocations += 1U;
        cage->has_last_cmd = false;
        return cage->latched_veto_bits;
    }

    uint16_t veto = 0U;
    if (!watchdog_ok) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
    }
    if (!handshake_ok) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_VERSION_MISMATCH;
    }
    if (cmd_dof_count != dof) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_DOF_MISMATCH;
    }
    if (out_state->max_load_pm > cage->manifest.max_load_pm) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_TENDON_OVERLOAD;
    }
    if (out_state->max_temp_dc > cage->manifest.max_temp_dc) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_SERVO_OVERTEMP;
    }
    if (cage->manifest.min_bus_mv > 0U && out_state->bus_mv < cage->manifest.min_bus_mv) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_UNDERVOLTAGE;
    }
    if (cage->manifest.max_total_curr_ma > 0U && out_state->total_curr_ma > cage->manifest.max_total_curr_ma) {
        veto |= (uint16_t)OMNI_SAFETY_VETO_OVERCURRENT;
    }

    cage->latched_veto_bits |= veto;
    if (cage->latched_veto_bits != 0U || fsm_state != (uint8_t)OMNI_FSM_STATE_ACTIVE || raw_cmd_vec == NULL) {
        cage->ops.body_emergency_stop();
        cage->estop_invocations += 1U;
        cage->has_last_cmd = false;
        return cage->latched_veto_bits;
    }

    for (uint8_t i = 0U; i < dof; ++i) {
        const int16_t lo = cage->manifest.cmd_min[i];
        const int16_t hi = cage->manifest.cmd_max[i];
        const int16_t max_step = cage->manifest.max_delta_per_tick[i];
        const int16_t target = clamp_i16(raw_cmd_vec[i], lo, hi);
        /* 首次上力从实测物理位置（不提前夹紧）起步，防止卸力被外力拽出窗口后首拍阶跃猛回弹 */
        const int16_t prev = cage->has_last_cmd
            ? cage->last_safe_cmd[i]
            : out_state->pos_vec[i];

        /* 用 int32_t 计算差值，避免极限有符号整数相减触发 int16_t 溢出。 */
        int32_t diff = (int32_t)target - (int32_t)prev;
        if (diff > (int32_t)max_step) {
            diff = (int32_t)max_step;
        } else if (diff < -(int32_t)max_step) {
            diff = -(int32_t)max_step;
        }
        out_safe_vec[i] = (int16_t)((int32_t)prev + diff);
    }

    if (cage->ops.body_apply_cmd(out_safe_vec, dof) != 0) {
        memset(out_safe_vec, 0, sizeof(int16_t) * OMNI_MAX_DOF);
        cage->latched_veto_bits |= (uint16_t)OMNI_SAFETY_VETO_ESTOP_HW;
        cage->ops.body_emergency_stop();
        cage->estop_invocations += 1U;
        cage->has_last_cmd = false;
        return cage->latched_veto_bits;
    }

    memcpy(cage->last_safe_cmd, out_safe_vec, sizeof(int16_t) * OMNI_MAX_DOF);
    cage->has_last_cmd = true;
    return 0U;
}

void omni_cage_clear_latched_veto(omni_safety_cage_t *cage)
{
    if (cage == NULL) {
        return;
    }
    cage->latched_veto_bits = 0U;
    cage->has_last_cmd = false;
}
