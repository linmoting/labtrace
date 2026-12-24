/**
 * @file bsp_hc_sr04.h
 * @brief HC-SR04 测距：Trig 接 PB9，Echo 接 PB8（5 V 需分压）。
 */
#ifndef BSP_HC_SR04_H
#define BSP_HC_SR04_H

#include <stdint.h>

/** 初始化 Trig 脚并启动 DWT 微秒计时。 */
void HCSR04_Init(void);

/** 采 3 次取中值；至少一次有效返回 1，全失败返回 0。 */
uint8_t HCSR04_ReadMedianDistanceCm(uint32_t *distanceCm);

#endif /* BSP_HC_SR04_H */
