/**
 * @file bsp_esp8266.c
 * @brief ESP8266 AT 驱动：USART2 单字节中断接收、AT 收发与应答匹配。
 * @details 接收缓冲和 UART 回调都在本文件；业务层通过 bsp_esp8266.h 访问。
 */
#include "bsp_esp8266.h"

#include "app_common.h"
#include "cmsis_os2.h"
#include "main.h"
#include "usart.h"

#include <string.h>

#define ESP_RX_BUFFER_SIZE       1024U   /* 一条 +MQTTSUBRECV 约 243B，需容纳多条积压 */
#define ESP_AT_POLL_MS           10U
#define ESP_QUIET_TIME_MS        300U

static uint8_t espRxByte;
static uint8_t espRxBuffer[ESP_RX_BUFFER_SIZE];
static volatile uint16_t espRxLength;
/* 诊断计数：缓冲满被 ISR 丢掉的字节数、USART 溢出(ORE)次数。
 * 解析层收不到帧时用它们区分"STM32 这边丢了"还是"ESP 根本没发"。 */
static volatile uint32_t espRxDropBytes;
static volatile uint32_t espRxOverrunCount;
/* 诊断计数：USART2 累计收到的字节数（任何来源，含 AT 响应），判断"ESP 到底有没有吐字节" */
static volatile uint32_t espRxTotalBytes;

/** 等待 AT 应答时的心跳钩子：业务层 app_esp8266.c 重写为 Health_Beat()。 */
__WEAK void ESP_OnWaitTick(void)
{
}

/** 按字节长度查找文本首次出现的位置，兼容 0 字节；找不到返回 NULL。 */
const uint8_t *ESP_FindInBuffer(const uint8_t *buffer, uint16_t bufferLength, const char *text)
{
    uint16_t index;
    size_t textLength = strlen(text);

    if ((textLength == 0U) || (textLength > bufferLength))
    {
        return NULL;
    }

    for (index = 0U; index <= (uint16_t)(bufferLength - textLength); index++)
    {
        if (memcmp(&buffer[index], text, textLength) == 0)
        {
            return &buffer[index];
        }
    }

    return NULL;
}

/** 按字节长度判断文本是否出现，供只需存在性判断的调用点使用。 */
uint8_t ESP_BufferContains(const uint8_t *buffer, uint16_t bufferLength, const char *text)
{
    return (ESP_FindInBuffer(buffer, bufferLength, text) != NULL) ? 1U : 0U;
}

/** 停止 USART2 接收并冻结缓冲，补上字符串结束符供业务按字节解析。 */
void ESP_PauseReceive(void)
{
    HAL_UART_AbortReceive(&huart2);
    espRxBuffer[espRxLength] = '\0';
}

/** 返回当前已接收字节数；中断中递增，解析前应先暂停接收。 */
uint16_t ESP_GetRxLength(void)
{
    return espRxLength;
}

/** 返回接收缓冲首地址；暂停接收后缓冲已补 '\0'，可按 C 字符串解析。 */
const uint8_t *ESP_GetRxBuffer(void)
{
    return espRxBuffer;
}

/** 消费缓冲头部已处理的 count 字节：剩余数据前移，接收中断不暂停，
 *  处理期间到达的新字节继续追加到尾部，不丢数据。 */
void ESP_ConsumeRxBytes(uint16_t count)
{
    uint16_t remain;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (count >= espRxLength)
    {
        espRxLength = 0U;
    }
    else
    {
        remain = (uint16_t)(espRxLength - count);
        memmove(espRxBuffer, &espRxBuffer[count], remain);
        espRxLength = remain;
    }
    __set_PRIMASK(primask);
}

/** 清缓冲、重新开启单字节中断接收：发送命令和异步接收共用。 */
static uint8_t ESP_ResetAndStartReceive(void)
{
    HAL_UART_AbortReceive(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    espRxLength = 0U;
    memset(espRxBuffer, 0, sizeof(espRxBuffer));

    if (HAL_UART_Receive_IT(&huart2, &espRxByte, 1U) != HAL_OK)
    {
        return 0U;
    }
    return 1U;
}

/** 清缓冲并重新开启单字节中断接收，供异步接收（如 MQTT 推送）使用。 */
uint8_t ESP_StartAsyncReceive(void)
{
    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP TASK] ASYNC RECEIVE START FAILED\r\n");
        return 0U;
    }
    return 1U;
}

/** 发 AT 命令并等期望应答，静默 300 ms 视为结束；等待中每 10 ms 调 ESP_OnWaitTick()。 */
uint8_t ESP_SendCommand(const char *command,const char *expected,uint32_t timeoutMs)
{
    uint16_t lastLength = 0U;
    uint32_t elapsedTime = 0U;
    uint32_t quietTime = 0U;

    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP RX] INTERRUPT START FAILED\r\n");
        return 0U;
    }

    App_Print("[ESP TX] ");
    App_Print(command);
    if ((strlen(command) < 2U) ||
        (strcmp(command + strlen(command) - 2U, "\r\n") != 0))
    {
        App_Print("\r\n");
    }

    if (HAL_UART_Transmit(&huart2, (uint8_t *)command, strlen(command), 1000U) != HAL_OK)
    {
        HAL_UART_AbortReceive(&huart2);
        App_Print("[ESP TX] SEND FAILED\r\n");
        return 0U;
    }

    while (elapsedTime < timeoutMs)
    {
        osDelay(ESP_AT_POLL_MS);
        elapsedTime += ESP_AT_POLL_MS;
        /* AT 等待最长 20 s，期间通过钩子上报业务心跳 */
        ESP_OnWaitTick();

        if (espRxLength != lastLength)
        {
            lastLength = espRxLength;
            quietTime = 0U;
        }
        else if (espRxLength > 0U)
        {
            quietTime += ESP_AT_POLL_MS;
            if (quietTime >= ESP_QUIET_TIME_MS)
            {
                break;
            }
        }
    }

    ESP_PauseReceive();

    if (espRxLength == 0U)
    {
        App_Print("[ESP RX] NO RESPONSE\r\n");
        return 0U;
    }

    App_Print("[ESP RX] ");
    HAL_UART_Transmit(&huart1, espRxBuffer, espRxLength, 1000U);
    App_Print("\r\n");

    if ((expected != NULL) && (ESP_BufferContains(espRxBuffer, espRxLength, expected) == 0U))
    {
        App_Print("[ESP RX] EXPECTED TEXT NOT FOUND\r\n");
        return 0U;
    }

    return 1U;
}

/** 看到 expected 立即返回的 AT 发送：不等 300 ms 静默，用于 OTA 确认这类
 *  "发完马上要切回异步接收"的场合，缩短 AT 占用串口的时间。 */
uint8_t ESP_SendCommandQuick(const char *command, const char *expected, uint32_t timeoutMs)
{
    uint32_t elapsedTime = 0U;

    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP RX] INTERRUPT START FAILED\r\n");
        return 0U;
    }

    App_Print("[ESP TX] ");
    App_Print(command);
    if ((strlen(command) < 2U) ||
        (strcmp(command + strlen(command) - 2U, "\r\n") != 0))
    {
        App_Print("\r\n");
    }

    if (HAL_UART_Transmit(&huart2, (uint8_t *)command, strlen(command), 1000U) != HAL_OK)
    {
        HAL_UART_AbortReceive(&huart2);
        App_Print("[ESP TX] SEND FAILED\r\n");
        return 0U;
    }

    while (elapsedTime < timeoutMs)
    {
        osDelay(ESP_AT_POLL_MS);
        elapsedTime += ESP_AT_POLL_MS;
        ESP_OnWaitTick();

        if ((espRxLength > 0U) && (expected != NULL) &&
            (ESP_BufferContains(espRxBuffer, espRxLength, expected) != 0U))
        {
            break;
        }
    }

    ESP_PauseReceive();

    if (espRxLength == 0U)
    {
        App_Print("[ESP RX] NO RESPONSE\r\n");
        return 0U;
    }

    App_Print("[ESP RX] ");
    HAL_UART_Transmit(&huart1, espRxBuffer, espRxLength, 1000U);
    App_Print("\r\n");

    if ((expected != NULL) && (ESP_BufferContains(espRxBuffer, espRxLength, expected) == 0U))
    {
        App_Print("[ESP RX] EXPECTED TEXT NOT FOUND\r\n");
        return 0U;
    }

    return 1U;
}

/** 返回缓冲满被丢弃的字节数与 USART 溢出次数（诊断用）。 */
uint32_t ESP_GetDropCount(void)
{
    return espRxDropBytes;
}

uint32_t ESP_GetOverrunCount(void)
{
    return espRxOverrunCount;
}

/** 诊断：USART2 累计收到的字节数（中断里递增）。 */
uint32_t ESP_GetRxTotalBytes(void)
{
    return espRxTotalBytes;
}

/** 诊断：USART2 的 CR1/SR 与 HAL 接收状态，确认接收中断是否还开着。 */
uint16_t ESP_GetUsartCr1(void)
{
    return (uint16_t)USART2->CR1;
}

uint16_t ESP_GetUsartSr(void)
{
    return (uint16_t)USART2->SR;
}

uint8_t ESP_GetHalRxState(void)
{
    return (uint8_t)huart2.RxState;
}

/** 接收一个 USART2 字节并继续单字节中断接收。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        ++espRxTotalBytes;          /* 诊断：进过 USART2 的字节都算，不管后面是否被丢 */
        if (espRxLength < (ESP_RX_BUFFER_SIZE - 1U))
        {
            espRxBuffer[espRxLength++] = espRxByte;
        }
        else
        {
            ++espRxDropBytes;      /* 缓冲满：这一字节丢掉，计数便于定位 */
        }
        HAL_UART_Receive_IT(&huart2, &espRxByte, 1U);
    }
}

/** USART2 噪声或溢出错误后恢复接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        ++espRxOverrunCount;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        HAL_UART_Receive_IT(&huart2, &espRxByte, 1U);
    }
}
