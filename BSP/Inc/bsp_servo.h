/**
 * @file bsp_servo.h
 * @brief SG90 舵机控制：PA0(TIM2_CH1) 输出 50 Hz PWM，计数 1 格 = 1 us。
 * @details 舵机 VCC 用独立 5V，GND 与 STM32 共地。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>

/** 从中位开始输出 PWM；成功返回 1。 */
uint8_t Servo_Init(void);

/** 开门指令；方向和端点需按机械安装校准。 */
void Servo_Open(void);

/** 关门指令；无到位反馈。 */
void Servo_Close(void);

#endif /* BSP_SERVO_H */
