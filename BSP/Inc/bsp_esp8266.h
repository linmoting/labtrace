/**
 * @file bsp_esp8266.h
 * @brief ESP8266 AT 驱动：USART2 收发、接收缓冲与应答匹配。
 * @details PA2(TX) 接 ESP8266_RXD，PA3(RX) 接 ESP8266_TXD；业务逻辑在 app_esp8266.c。
 */
#ifndef BSP_ESP8266_H
#define BSP_ESP8266_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 发 AT 命令并等期望应答；expected 为 NULL 接受任意非空应答；成功返回 1。 */
uint8_t ESP_SendCommand(const char *command, const char *expected, uint32_t timeoutMs);

/** 同 ESP_SendCommand，但一看到 expected 立刻返回（不等 300 ms 静默）。
 *  只给"发出后要马上切回异步接收"的场景用（OTA 进度确认），避免脚本收到确认后
 *  立刻发来的下一窗数据落进 AT 等待窗口被清掉。连接流程仍用 ESP_SendCommand。 */
uint8_t ESP_SendCommandQuick(const char *command, const char *expected, uint32_t timeoutMs);

/** 清空接收缓冲并重新开启 USART2 单字节中断接收。 */
uint8_t ESP_StartAsyncReceive(void);


/** 暂停接收并冻结缓冲；解析后调 ESP_StartAsyncReceive() 恢复。 */
void ESP_PauseReceive(void);

/** 读取当前接收字节数；中断中更新，解析前建议先调用 ESP_PauseReceive()。 */
uint16_t ESP_GetRxLength(void);

/** 读取接收缓冲首地址；暂停接收或发送结束时驱动保证以 '\0' 收尾。 */
const uint8_t *ESP_GetRxBuffer(void);

/** 消费缓冲头部已处理 count 字节，剩余前移；接收中断不停，不丢后续字节。 */
void ESP_ConsumeRxBytes(uint16_t count);

/** 诊断计数：接收缓冲满时 ISR 丢掉的字节数。 */
uint32_t ESP_GetDropCount(void);

/** 诊断计数：USART2 溢出/错误中断(ORE/FE/NE)次数。 */
uint32_t ESP_GetOverrunCount(void);

/** 诊断计数：USART2 累计收到的字节数（含 AT 响应，仅打印用）。 */
uint32_t ESP_GetRxTotalBytes(void);

/** 诊断：USART2 寄存器与 HAL 接收状态（确认接收中断仍开着）。 */
uint16_t ESP_GetUsartCr1(void);
uint16_t ESP_GetUsartSr(void);
uint8_t ESP_GetHalRxState(void);

/** 按长度查找文本首次位置，兼容 0 字节；找不到返回 NULL。 */
const uint8_t *ESP_FindInBuffer(const uint8_t *buffer, uint16_t bufferLength, const char *text);

/** 按长度判断文本是否出现（兼容 0 字节）。 */
uint8_t ESP_BufferContains(const uint8_t *buffer, uint16_t bufferLength, const char *text);

/** AT 等待期间每 10 ms 调用的钩子，默认空实现；业务层重写为 Health_Beat()。 */
void ESP_OnWaitTick(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ESP8266_H */
