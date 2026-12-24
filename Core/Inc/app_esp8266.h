/**
 * @file app_esp8266.h
 * @brief ESP8266 MQTT 业务：连接、发布、命令订阅（由 ESP8266Task 调用）。
 * @details USART2：PA2(TX)->ESP_RXD，PA3(RX)->ESP_TXD；调试日志走 USART1(PA9/PA10)。
 */
#ifndef APP_ESP8266_H
#define APP_ESP8266_H

#include <stdint.h>

/** 运行 ESP8266 任务：连接 MQTT、发布追溯记录并接收控制命令。 */
void AppTask_RunEsp8266(void *argument);

/** OTA 结束时在 status 主题发一条结果文本（"ota_done" / "ota_err_xxx"），
 *  仅在所有数据帧收完后调用（此时脚本已停发、串口空闲）。成功返回 1。 */
uint8_t ESP_OtaPublishResult(const char *text);

#endif /* APP_ESP8266_H */
