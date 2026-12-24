/**
 * @file bsp_dht11.c
 * @brief DHT11 温湿度驱动：PA1 单总线、DWT 微秒计时。
 * @details 主机拉低 18 ms 启动 -> 释放总线 -> 等 80us 低/高/低应答 ->
 *          读 5 字节（每位高电平 >=50 us 为 1，高位在前）-> 校验和。
 *          开漏只能拉低或松手，高电平靠外部上拉；释放到读完约 4 ms 内关中断。
 */
#include "bsp_dht11.h"
#include "main.h"

/* 系统时钟 72 MHz，DWT 每计 1 个周期即 1/72 us。 */
#define DHT11_CPU_MHZ         72U
#define DHT11_EDGE_TIMEOUT_US 120U
#define DHT11_ONE_MIN_US       50U

/** DWT 忙等微秒（HAL_Delay 最小 1 ms）。 */
static void DHT11_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * DHT11_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 开漏输出：写 0 拉低，写 1 松手释放总线。 */
static void DHT11_SetOutput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = DHT11_DATA_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &gpio);
}

/** 浮空输入：主机只读，总线由 DHT11 或外部上拉驱动。 */
static void DHT11_SetInput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = DHT11_DATA_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &gpio);
}

/** 等 DATA 到指定电平，超时返回 0。 */
static uint8_t DHT11_WaitLevel(GPIO_PinState level, uint32_t timeoutUs)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t timeoutCycles = timeoutUs * DHT11_CPU_MHZ;

    while (HAL_GPIO_ReadPin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin) != level)
    {
        if ((DWT->CYCCNT - start) > timeoutCycles)
        {
            return 0U;
        }
    }
    return 1U;
}

/** 读 1 字节，高位在前，高电平 >=50 us 判 1。 */
static uint8_t DHT11_ReadByte(uint8_t *value)
{
    uint8_t bit;
    uint32_t highStart;
    uint32_t highTimeUs;

    *value = 0U;
    for (bit = 0U; bit < 8U; ++bit)
    {
        if (DHT11_WaitLevel(GPIO_PIN_SET, DHT11_EDGE_TIMEOUT_US) == 0U)
        {
            return 0U;
        }

        highStart = DWT->CYCCNT;
        if (DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) == 0U)
        {
            return 0U;
        }
        highTimeUs = (DWT->CYCCNT - highStart) / DHT11_CPU_MHZ;

        *value <<= 1U;
        if (highTimeUs >= DHT11_ONE_MIN_US)
        {
            *value |= 1U;
        }
    }
    return 1U;
}

/** 开 DWT 计时，DATA 置输入，等上电稳定 1 s。 */
void DHT11_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    DHT11_SetInput();
    HAL_Delay(1000U);
}

/** 读一组温湿度并校验；成功返回 1，失败返回 0。 */
uint8_t DHT11_Read(DHT11_Data_t *data)
{
    uint8_t raw[5];
    uint8_t index;
    uint8_t success = 0U;
    uint32_t primask;

    if (data == NULL)
    {
        return 0U;
    }

    /* 拉低 18 ms 以上启动，这里取 20 ms。 */
    DHT11_SetOutput();
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_RESET);
    HAL_Delay(20U);

    /* 释放到读完约 4 ms，关中断保护微秒时序。 */
    primask = __get_PRIMASK();
    __disable_irq();
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_SET);
    DHT11_DelayUs(30U);
    DHT11_SetInput();

    if ((DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) != 0U) &&
        (DHT11_WaitLevel(GPIO_PIN_SET, DHT11_EDGE_TIMEOUT_US) != 0U) &&
        (DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) != 0U))
    {
        success = 1U;
        for (index = 0U; index < 5U; ++index)
        {
            if (DHT11_ReadByte(&raw[index]) == 0U)
            {
                success = 0U;
                break;
            }
        }
    }

    if (primask == 0U)
    {
        __enable_irq();
    }
    DHT11_SetInput();

    if ((success == 0U) || ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4]))
    {
        return 0U;
    }

    data->humidityInteger = raw[0];
    data->humidityDecimal = raw[1];
    data->temperatureInteger = raw[2];
    data->temperatureDecimal = raw[3];
    return 1U;
}
