/**
 * @file bsp_KeyLedBuzzer.c
 * @brief LED、蜂鸣器报警提示：报警时点亮一次，约 200 ms 后由 HealthTask 熄灭。
 * @details PA8 驱动 LED、PA15 驱动有源蜂鸣器，高电平有效；不阻塞调用任务。
 */
#include "bsp_KeyLedBuzzer.h"
#include "main.h"

/* 点亮时长；HealthTask 每 200 ms 巡检，实际略长。 */
#define INDICATOR_ON_MS 200U

static volatile uint8_t indicatorActive;
static volatile uint32_t indicatorOffTick;

static void StatusLed_On(void)
{
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
}

static void StatusLed_Off(void)
{
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
}

static void Buzzer_On(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

static void Buzzer_Off(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

/** 上电初始化：输出全灭，状态复位。 */
void StatusIndicator_Init(void)
{
    StatusLed_Off();
    Buzzer_Off();
    indicatorActive = 0U;
    indicatorOffTick = 0U;
}

/** 触发一次报警：点亮 LED 和蜂鸣器，约 200 ms 后熄灭。 */
void StatusIndicator_Alarm(void)
{
    /* 先写熄灭时刻再置活动标志，避免 HealthTask 抢占时读到半更新状态。 */
    indicatorOffTick = HAL_GetTick() + INDICATOR_ON_MS;
    indicatorActive = 1U;
    StatusLed_On();
    Buzzer_On();
}

/** 到期熄灭，由 HealthTask 周期调用。 */
void StatusIndicator_Process(void)
{
    if (indicatorActive == 0U)
    {
        return;
    }

    if ((int32_t)(HAL_GetTick() - indicatorOffTick) >= 0)
    {
        StatusLed_Off();
        Buzzer_Off();
        indicatorActive = 0U;
    }
}
