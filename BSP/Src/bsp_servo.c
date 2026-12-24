/**
 * @file bsp_servo.c
 * @brief SG90 舵机控制：PA0(TIM2_CH1) 输出 50 Hz PWM。
 * @details TIM2 计数 1 格为 1 us，CCR1 即高电平脉宽（1000~2000 us）。
 *          上电先输出中位再启动 PWM；开/关端点脉宽为临时校准值。
 */
#include "bsp_servo.h"
#include "tim.h"

#define SERVO_MIN_PULSE_US 1000U
#define SERVO_MAX_PULSE_US 2000U
#define SERVO_CENTER_US    1500U

/* 临时校准端点；装好盒门后按实际方向和限位调整这两个值。 */
#define SERVO_CLOSE_PULSE_US 1000U
#define SERVO_OPEN_PULSE_US  2000U

/** 先写中位再启动 PWM；成功返回 1。 */
uint8_t Servo_Init(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, SERVO_CENTER_US);
    return (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK) ? 1U : 0U;
}

/** 输出脉宽并限幅 1000~2000 us。 */
static void Servo_SetPulseUs(uint16_t pulseUs)
{
    if (pulseUs < SERVO_MIN_PULSE_US)
    {
        pulseUs = SERVO_MIN_PULSE_US;
    }
    else if (pulseUs > SERVO_MAX_PULSE_US)
    {
        pulseUs = SERVO_MAX_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulseUs);
}

/** 开门（仅发指令，无到位反馈）。 */
void Servo_Open(void)
{
    Servo_SetPulseUs(SERVO_OPEN_PULSE_US);
}

/** 关门（仅发指令，无到位反馈）。 */
void Servo_Close(void)
{
    Servo_SetPulseUs(SERVO_CLOSE_PULSE_US);
}
