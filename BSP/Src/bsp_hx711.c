/**
 * @file bsp_hx711.c
 * @brief HX711 称重驱动：PB0(DT)/PB1(SCK) 模拟时序读 24 位 ADC。
 * @details 24 个 SCK 读数据，第 25 个固定 A 通道、增益 128；SCK 空闲必须为低。
 *          对外只给稳定重量：采 9 次排序取中间 5 次平均，波动 >3 g 或越界返回 0。
 */
#include "bsp_hx711.h"
#include "main.h"

/* 空载去皮与 558.5 g 标定系数。 */
#define HX711_DEFAULT_TARE_RAW           445165L
#define HX711_DEFAULT_COUNTS_PER_GRAM    493.35f

#define HX711_CPU_MHZ          72U
#define HX711_READY_TIMEOUT_MS 150U
#define HX711_STABLE_SAMPLE_COUNT 9U
#define HX711_STABLE_FIRST_INDEX  2U
#define HX711_STABLE_LAST_INDEX   6U
#define HX711_MAX_STABLE_SPREAD_G 3.0f
#define HX711_MIN_VALID_WEIGHT_G -5.0f
#define HX711_MAX_VALID_WEIGHT_G  2000.0f

/** DWT 忙等微秒，保证 SCK 高电平远小于 60 us。 */
static void HX711_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * HX711_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 初始化 SCK 为低并开启 DWT 微秒计时。 */
void HX711_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
}

/** DT 为低表示转换完成。 */
static uint8_t HX711_IsReady(void)
{
    return (HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin) == GPIO_PIN_RESET)
         ? 1U : 0U;
}

/** 读一帧 24 位补码原始值；等待就绪超时返回 0。 */
static uint8_t HX711_ReadRaw(int32_t *rawValue)
{
    uint32_t raw = 0U;
    uint32_t start;
    uint32_t interruptState;
    uint8_t bit;

    if (rawValue == NULL)
    {
        return 0U;
    }

    /* 等 DT 拉低，超时返回 0。 */
    start = HAL_GetTick();
    while (HX711_IsReady() == 0U)
    {
        if ((HAL_GetTick() - start) >= HX711_READY_TIMEOUT_MS)
        {
            return 0U;
        }
    }

    /* 24 个脉冲读数据 + 第 25 个选 A 通道增益 128；关中断约 100 us，防 SCK 高电平超 60 us 掉电。 */
    interruptState = __get_PRIMASK();
    __disable_irq();
    for (bit = 0U; bit < 24U; ++bit)
    {
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
        HX711_DelayUs(2U);
        raw = (raw << 1U) | (uint32_t)HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin);
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
        HX711_DelayUs(2U);
    }

    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
    HX711_DelayUs(2U);
    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
    HX711_DelayUs(2U);
    if (interruptState == 0U)
    {
        __enable_irq();
    }

    /* 24 位补码符号扩展到 int32_t。 */
    if ((raw & 0x00800000UL) != 0U)
    {
        raw |= 0xFF000000UL;
    }
    *rawValue = (int32_t)raw;
    return 1U;
}

/** 单次称重：原始值去皮后除以标定系数换算为克。 */
static uint8_t HX711_ReadWeightGram(float *weightGram)
{
    int32_t rawValue;

    if ((weightGram == NULL) || (HX711_ReadRaw(&rawValue) == 0U))
    {
        return 0U;
    }

    *weightGram = (float)(HX711_DEFAULT_TARE_RAW - rawValue) / HX711_DEFAULT_COUNTS_PER_GRAM;
    return 1U;
}

/** 连续采样 9 次排序取中间 5 次平均；波动过大或越界返回 0。 */
uint8_t HX711_ReadStableWeightGram(float *weightGram)
{
    float samples[HX711_STABLE_SAMPLE_COUNT];
    float value;
    float sum = 0.0f;
    uint8_t i;
    uint8_t j;

    if (weightGram == NULL)
    {
        return 0U;
    }

    /* 采 9 次并排序，剔除偶发尖峰。 */
    for (i = 0U; i < HX711_STABLE_SAMPLE_COUNT; ++i)
    {
        if (HX711_ReadWeightGram(&samples[i]) == 0U)
        {
            return 0U;
        }
    }

    for (i = 0U; i < HX711_STABLE_SAMPLE_COUNT; ++i)
    {
        for (j = (uint8_t)(i + 1U); j < HX711_STABLE_SAMPLE_COUNT; ++j)
        {
            if (samples[j] < samples[i])
            {
                value = samples[i];
                samples[i] = samples[j];
                samples[j] = value;
            }
        }
    }

    /* 中间 5 个极差 >3 g 判为未稳定。 */
    if ((samples[HX711_STABLE_LAST_INDEX] - samples[HX711_STABLE_FIRST_INDEX]) > HX711_MAX_STABLE_SPREAD_G)
    {
        return 0U;
    }

    for (i = HX711_STABLE_FIRST_INDEX; i <= HX711_STABLE_LAST_INDEX; ++i)
    {
        sum += samples[i];
    }
    value = sum / (float)(HX711_STABLE_LAST_INDEX - HX711_STABLE_FIRST_INDEX + 1U);

    /* 0~2000 g 之外判为接线或供电异常。 */
    if ((value < HX711_MIN_VALID_WEIGHT_G) || (value > HX711_MAX_VALID_WEIGHT_G))
    {
        return 0U;
    }

    /* 负漂移夹到 0。 */
    *weightGram = (value < 0.0f) ? 0.0f : value;
    return 1U;
}
