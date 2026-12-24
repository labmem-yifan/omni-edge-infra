/*
 * Zephyr 板级硬件插件接口：仅负责为 body_adapter_sts3215 提供 USART 半双工与 BMI160 I2C IO。
 */
#ifndef OMNI_ZEPHYR_STS3215_BUS_H_
#define OMNI_ZEPHYR_STS3215_BUS_H_

#include "body_adapter_sts3215.h"

/* 初始化 DT_ALIAS(servo_uart) 与可选 DT_ALIAS(imu_i2c)，填充 bus_ops 虚表；返回 0 成功。 */
int omni_zephyr_sts3215_bus_init(sts3215_bus_ops_t *out_ops, void **out_ctx);

#endif /* OMNI_ZEPHYR_STS3215_BUS_H_ */
