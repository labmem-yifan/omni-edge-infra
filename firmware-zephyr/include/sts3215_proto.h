/*
 * 飞特 STS3215 / ST3215 串行总线舵机纯 C11 协议编解码器（零动态分配，宿主 GCC 与 Zephyr 通用）。
 *
 * 物理总线约束：TTL 半双工异步串口，1Mbps 8N1；多字节字段均采用小端序（LSB 在前）。
 * 帧格式：[0xFF, 0xFF, ID, Length, Instr/Err, Param_0..Param_{N-1}, Checksum]
 *   - Length   = N + 2（包含 Instr/Err、全部参数与 Checksum）
 *   - Checksum = (~sum(ID, Length, Instr/Err, Params...)) & 0xFF
 */
#ifndef OMNI_STS3215_PROTO_H_
#define OMNI_STS3215_PROTO_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STS3215_HEADER_BYTE 0xFFU
#define STS3215_BROADCAST_ID 0xFEU

/* 飞特 STS/SCS 指令字 */
#define STS3215_INSTR_PING 0x01U
#define STS3215_INSTR_READ 0x02U
#define STS3215_INSTR_WRITE 0x03U
#define STS3215_INSTR_SYNC_READ 0x82U
#define STS3215_INSTR_SYNC_WRITE 0x83U

/* 经官方内存表核验的 STS3215 寄存器地址 */
#define STS3215_REG_ID 5U
#define STS3215_REG_MODE 33U
#define STS3215_REG_TORQUE_ENABLE 40U
#define STS3215_REG_GOAL_POS 42U
#define STS3215_REG_GOAL_TIME 44U
#define STS3215_REG_GOAL_SPEED 46U
#define STS3215_REG_LOCK 55U
#define STS3215_REG_PRESENT_POS 56U
#define STS3215_REG_PRESENT_SPEED 58U
#define STS3215_REG_PRESENT_LOAD 60U
#define STS3215_REG_PRESENT_VOLT 62U
#define STS3215_REG_PRESENT_TEMP 63U
#define STS3215_REG_PRESENT_CURR 69U

/* 连续遥测块：56..70 共 15 字节（一次 READ 取回位置/速度/负载/电压/温度/电流） */
#define STS3215_TLM_START_ADDR STS3215_REG_PRESENT_POS
#define STS3215_TLM_LEN 15U

#define STS3215_POS_MAX_TICKS 4095U
#define STS3215_POS_CENTER_TICKS 2048U
#define STS3215_SYNC_WRITE_ENTRY_BYTES 6U

typedef struct {
    uint16_t pos_ticks;   /* 12-bit 绝对磁编码器位置 [0, 4095] */
    uint16_t load_pm;     /* 负载幅值千分比 [0, 1000] */
    uint8_t load_dir;     /* 负载方向 bit（0/1，对应寄存器 bit10） */
    uint16_t bus_mv;      /* 供电电压 (mV)，寄存器单位 0.1V */
    int16_t temp_dc;      /* 内部温度 (0.1 °C)，寄存器单位 1°C */
    uint16_t curr_ma;     /* 相电流估算 (mA)，寄存器单位约 6.5mA/step */
} sts3215_telemetry_t;

/* 对 [ID, Length, Instr/Err, Params...] 计算飞特反码校验和 */
uint8_t sts3215_checksum(const uint8_t *body, size_t len);

/* 编码接口：成功返回写入字节数 (>0)，参数非法或缓冲区不足返回负值 */
int sts3215_encode_ping(uint8_t id, uint8_t *buf, size_t cap);
int sts3215_encode_write_u8(uint8_t id, uint8_t reg, uint8_t val, uint8_t *buf, size_t cap);
int sts3215_encode_read(uint8_t id, uint8_t start_reg, uint8_t read_len, uint8_t *buf, size_t cap);
int sts3215_encode_sync_write_pos(
    const uint8_t ids[],
    const uint16_t pos[],
    const uint16_t speed[],
    uint8_t count,
    uint8_t *buf,
    size_t cap);
int sts3215_encode_sync_read(
    const uint8_t ids[],
    uint8_t count,
    uint8_t start_reg,
    uint8_t read_len,
    uint8_t *buf,
    size_t cap);

/*
 * 在字节流中跳过前导噪声或半双工回显，定位并校验一帧 expected_id 的状态包。
 * 成功返回 0，并填写 err、params、param_len 与已消费字节数 out_consumed；
 * 未找到有效帧返回负值（-1 参数非法，-2 未找到完整帧，-3 输出缓冲区过小）。
 */
int sts3215_parse_status_frame(
    const uint8_t *buf,
    size_t len,
    uint8_t expected_id,
    uint8_t *out_err,
    uint8_t *out_params,
    size_t max_params,
    size_t *out_param_len,
    size_t *out_consumed);

/* 解码寄存器 56..70 的 15 字节连续遥测载荷 */
int sts3215_decode_telemetry(const uint8_t params[STS3215_TLM_LEN], sts3215_telemetry_t *out);

#endif /* OMNI_STS3215_PROTO_H_ */
