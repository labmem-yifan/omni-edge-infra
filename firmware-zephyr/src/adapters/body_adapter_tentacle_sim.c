/*
 * 参考 4-DOF STS3215 绳驱柔性触手仿真 adapter（严格实现 4 函数安全铁笼契约）。
 * 严禁使用动态内存分配、K_FOREVER、阻塞 can_send、建线程/中断或直接操作 Flash。
 */
#include "body_adapter.h"

#include <string.h>

static struct {
    int16_t pos_vec[OMNI_MAX_DOF];
    uint16_t injected_load_pm;
    int16_t injected_temp_dc;
    int injected_apply_rc;
    int injected_read_rc;
    bool torque_enabled;
    uint32_t apply_count;
    uint32_t estop_count;
} g_sim;

void omni_tentacle_sim_reset(void)
{
    memset(&g_sim, 0, sizeof(g_sim));
    for (uint8_t i = 0U; i < 4U; ++i) {
        g_sim.pos_vec[i] = 2048;
    }
    g_sim.injected_load_pm = 120U;
    g_sim.injected_temp_dc = 320;
    g_sim.torque_enabled = true;
}

void omni_tentacle_sim_inject_faults(uint16_t load_pm, int16_t temp_dc, int apply_rc, int read_rc)
{
    g_sim.injected_load_pm = load_pm;
    g_sim.injected_temp_dc = temp_dc;
    g_sim.injected_apply_rc = apply_rc;
    g_sim.injected_read_rc = read_rc;
}

bool omni_tentacle_sim_torque_enabled(void)
{
    return g_sim.torque_enabled;
}

uint32_t omni_tentacle_sim_estop_count(void)
{
    return g_sim.estop_count;
}

uint32_t omni_tentacle_sim_apply_count(void)
{
    return g_sim.apply_count;
}

static int tentacle_init(omni_body_manifest_t *out_manifest)
{
    if (out_manifest == NULL) {
        return -1;
    }
    memset(out_manifest, 0, sizeof(*out_manifest));
    out_manifest->embodiment_id = (uint8_t)OMNI_EMBODIMENT_TYPE_TENDON_TENTACLE_4DOF;
    out_manifest->dof_count = 4U;
    out_manifest->ctrl_space = (uint8_t)OMNI_CTRL_SPACE_POSITION_TICKS;
    out_manifest->tactile_channels = 4U;
    for (uint8_t i = 0U; i < 4U; ++i) {
        out_manifest->cmd_min[i] = 0;
        out_manifest->cmd_max[i] = 4095;
        out_manifest->max_delta_per_tick[i] = 120;
    }
    out_manifest->max_load_pm = 850U;
    out_manifest->max_temp_dc = 650;
    return 0;
}

static int tentacle_apply_cmd(const int16_t safe_vec[], uint8_t dof_count)
{
    if (safe_vec == NULL || dof_count != 4U) {
        return -1;
    }
    if (g_sim.injected_apply_rc != 0) {
        return g_sim.injected_apply_rc;
    }
    g_sim.torque_enabled = true;
    for (uint8_t i = 0U; i < dof_count; ++i) {
        g_sim.pos_vec[i] = safe_vec[i];
    }
    g_sim.apply_count += 1U;
    return 0;
}

static int tentacle_read_state(omni_body_state_t *out_state, uint8_t dof_count)
{
    if (out_state == NULL || dof_count != 4U) {
        return -1;
    }
    if (g_sim.injected_read_rc != 0) {
        return g_sim.injected_read_rc;
    }
    memset(out_state, 0, sizeof(*out_state));
    for (uint8_t i = 0U; i < dof_count; ++i) {
        out_state->pos_vec[i] = g_sim.pos_vec[i];
    }
    out_state->bus_mv = 12000U;
    out_state->total_curr_ma = 380U;
    out_state->max_load_pm = g_sim.injected_load_pm;
    out_state->max_temp_dc = g_sim.injected_temp_dc;
    out_state->sensor_mask = 0x000FU;
    if (g_sim.injected_load_pm >= 450U) {
        out_state->event_flags |= (uint8_t)OMNI_EVENT_FLAG_CONTACT_DETECTED;
    }
    return 0;
}

static void tentacle_emergency_stop(void)
{
    /* 软卸力语义：等效于向 STS3215 广播 Torque Enable = 0。 */
    g_sim.torque_enabled = false;
    g_sim.estop_count += 1U;
}

omni_body_adapter_ops_t omni_tentacle_sim_ops(void)
{
    omni_body_adapter_ops_t ops = {
        .body_init = tentacle_init,
        .body_apply_cmd = tentacle_apply_cmd,
        .body_read_state = tentacle_read_state,
        .body_emergency_stop = tentacle_emergency_stop,
    };
    return ops;
}
