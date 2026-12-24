/**
 * @file bsp_hc_sr04.c
 * @brief HC-SR04 测距：PB9 Trig 触发、PB8 Echo 计时。
 * @details DWT 测 Echo 高电平脉宽，距离(cm) = 脉宽(us) / 58；采样间隔用 vTaskDelay 让出 CPU。
 *          Echo 为 5 V，需分压后进 PB8；对外采 3 次取中值，需在任务上下文调用。
 */
#include "bsp_hc_sr04.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

/* STM32F103 的系统时钟由 CubeMX 配置为 72 MHz。 */
#define HCSR04_CPU_MHZ       72U
#define HCSR04_TIMEOUT_US    30000U
#define HCSR04_MIN_DISTANCE_CM 2U
#define HCSR04_MAX_DISTANCE_CM 400U
#define HCSR04_SAMPLE_COUNT   3U

/** DWT 忙等微秒延时，用于 10 us 触发脉冲。 */
static void HCSR04_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * HCSR04_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 两个 DWT 计数值之差换算为微秒（无符号相减可自然跨过 32 位回绕）。 */
static uint32_t HCSR04_ElapsedUs(uint32_t start, uint32_t end)
{
    return (end - start) / HCSR04_CPU_MHZ;
}

/** 初始化触发脚为低电平，并开启 DWT 周期计数器。 */
void HCSR04_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);
    HAL_Delay(100U);
}

/** 单次测距：发 10 us 触发脉冲，测 Echo 高电平宽度并换算距离；越界或超时返回 0。 */
static uint8_t HCSR04_ReadDistanceCm(uint32_t *distanceCm)
{
    uint32_t waitStart;
    uint32_t echoStart;
    uint32_t echoEnd;
    uint32_t timeoutCycles = HCSR04_TIMEOUT_US * HCSR04_CPU_MHZ;

    if (distanceCm == NULL)
    {
        return 0U;
    }

    /* 发 10 us 触发脉冲。 */
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);
    HCSR04_DelayUs(2U);
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_SET);
    HCSR04_DelayUs(10U);
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);

    /* 等 Echo 上升沿，超时返回 0。 */
    waitStart = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(HCSR04_ECHO_GPIO_Port, HCSR04_ECHO_Pin) == GPIO_PIN_RESET)
    {
        if ((DWT->CYCCNT - waitStart) > timeoutCycles)
        {
            return 0U;
        }
    }
    echoStart = DWT->CYCCNT;

    /* 等 Echo 下降沿。 */
    while (HAL_GPIO_ReadPin(HCSR04_ECHO_GPIO_Port, HCSR04_ECHO_Pin) == GPIO_PIN_SET)
    {
        if ((DWT->CYCCNT - echoStart) > timeoutCycles)
        {
            return 0U;
        }
    }
    echoEnd = DWT->CYCCNT;

    *distanceCm = HCSR04_ElapsedUs(echoStart, echoEnd) / 58U;

    /* 2~400 cm 之外丢弃。 */
    if ((*distanceCm < HCSR04_MIN_DISTANCE_CM) ||
        (*distanceCm > HCSR04_MAX_DISTANCE_CM))
    {
        return 0U;
    }

    return 1U;
}

/** 连续采 3 次有效距离并取中值，抑制单次回波跳变；全部失败返回 0。 */
uint8_t HCSR04_ReadMedianDistanceCm(uint32_t *distanceCm)
{
    uint32_t samples[HCSR04_SAMPLE_COUNT];
    uint32_t value;
    uint8_t count = 0U;
    uint8_t i;
    uint8_t j;

    if (distanceCm == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < HCSR04_SAMPLE_COUNT; ++i)
    {
        if (HCSR04_ReadDistanceCm(&value) != 0U)
        {
            samples[count++] = value;
        }

        /* 避免上一次回波影响下一次测量。 */
        vTaskDelay(pdMS_TO_TICKS(60U));
    }

    if (count == 0U)
    {
        return 0U;
    }

    for (i = 0U; i < count; ++i)
    {
        for (j = (uint8_t)(i + 1U); j < count; ++j)
        {
            if (samples[j] < samples[i])
            {
                value = samples[i];
                samples[i] = samples[j];
                samples[j] = value;
            }
        }
    }

    *distanceCm = samples[count / 2U];
    return 1U;
}
