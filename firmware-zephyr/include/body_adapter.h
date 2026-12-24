/*
 * 4 函数 Body Adapter 安全铁笼接口（ADR-0004 决策点 5 / RFC-003 P1.2）。
 *
 * 设计约束：
 *   - 任意新接入物理本体（或 AI 辅助生成的 adapter 样板代码）仅允许实现以下 4 个窄回调；
 *   - 200ms 看门狗、版本握手门禁、物理上下限裁剪、单拍限速（slew-rate）与急停旁路均固化在
 *     人工审核的 body_safety_cage.c 中，adapter 无权绕过或自行操作状态机。
 */
#ifndef OMNI_BODY_ADAPTER_H_
#define OMNI_BODY_ADAPTER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "omni_proto.h"

#define OMNI_MAX_DOF 16U
#define OMNI_MAX_TACTILE_CH 8U

/* omni_body_state_t.sensor_mask 位定义（区分主执行器与可降级从传感器） */
#define OMNI_SENSOR_MASK_ACTUATORS_3DOF 0x0007U
#define OMNI_SENSOR_MASK_IMU_OK         (1U << 4)

typedef struct {
    uint8_t embodiment_id;
    uint8_t dof_count;
    uint8_t ctrl_space;
    uint8_t tactile_channels;
    int16_t cmd_min[OMNI_MAX_DOF];
    int16_t cmd_max[OMNI_MAX_DOF];
    int16_t max_delta_per_tick[OMNI_MAX_DOF];
    uint16_t max_load_pm;
    int16_t max_temp_dc;
    uint16_t min_bus_mv;         /* 0 表示不启用欠压否决；真机 12V 舵机默认 9500mV */
    uint16_t max_total_curr_ma;  /* 0 表示不启用过流否决；12V 5A 电源默认 4500mA */
} omni_body_manifest_t;

typedef struct {
    int16_t pos_vec[OMNI_MAX_DOF];
    uint16_t tactile_mv[OMNI_MAX_TACTILE_CH];
    int16_t imu_accel_mg[3];
    int16_t imu_gyro_mdps[3];
    uint16_t bus_mv;
    uint16_t total_curr_ma;
    uint16_t max_load_pm;
    int16_t max_temp_dc;
    uint16_t sensor_mask;
    uint8_t event_flags;
} omni_body_state_t;

/* 窄 4 函数本体适配契约（严禁在实现中动态分配、无限阻塞、建线程或写 Flash）
 *
 * body_read_state 错误语义约束：
 *   - 仅当主执行器总线失联/校验失败等无法保证安全闭环的致命故障时才返回非零值，
 *     铁笼将置位 OMNI_SAFETY_VETO_ESTOP_HW 并立即调用 body_emergency_stop() 软卸力；
 *   - 可选辅助传感器（如末端 IMU）短暂掉线时应清零 OMNI_SENSOR_MASK_IMU_OK 并返回 0，
 *     由上层感知/融合按优雅降级处理，严禁连坐导致执行器突然断力坠落。
 */
typedef struct {
    int (*body_init)(omni_body_manifest_t *out_manifest);
    int (*body_apply_cmd)(const int16_t safe_vec[], uint8_t dof_count);
    int (*body_read_state)(omni_body_state_t *out_state, uint8_t dof_count);
    void (*body_emergency_stop)(void);
} omni_body_adapter_ops_t;

typedef struct {
    omni_body_adapter_ops_t ops;
    omni_body_manifest_t manifest;
    bool initialized;
    bool has_last_cmd;
    int16_t last_safe_cmd[OMNI_MAX_DOF];
    uint16_t latched_veto_bits;
    uint32_t estop_invocations;
} omni_safety_cage_t;

/* 初始化铁笼并校验 adapter 声明的 BodyManifest 合法性；返回 0 成功，负值拒绝。 */
int omni_cage_init(omni_safety_cage_t *cage, const omni_body_adapter_ops_t *ops);

/*
 * 单拍安全执行入口（前置条件：由硬实时 100Hz 控制线程调用）：
 *   1. 读取本体状态 -> 校验看门狗/握手/DOF/过载/过温；
 *   2. 任一否决位锁存或非 ACTIVE 态均直接旁路调用 body_emergency_stop()；
 *   3. ACTIVE 态下用 int32_t 算术做上下限裁剪与单拍步长限速，再下发 safe_vec。
 */
uint16_t omni_cage_step(
    omni_safety_cage_t *cage,
    bool handshake_ok,
    bool watchdog_ok,
    uint8_t fsm_state,
    const int16_t raw_cmd_vec[OMNI_MAX_DOF],
    uint8_t cmd_dof_count,
    int16_t out_safe_vec[OMNI_MAX_DOF],
    omni_body_state_t *out_state);

/* 仅在显式 IDLE_LOCKED 人工/管理恢复流程中清除软件锁存的否决位。 */
void omni_cage_clear_latched_veto(omni_safety_cage_t *cage);

#endif /* OMNI_BODY_ADAPTER_H_ */
