/**
 * @file app_common.h
 * @brief 公共工具：串口日志、网络校时与本地守时时间戳。
 */
#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stdint.h>

/** 串口日志输出（整串一次发出）。 */
void App_Print(const char *text);

/** CRC32（多项式 0xEDB88320）；APP 与 bootloader 共用同一份实现。 */
uint32_t App_Crc32(const uint8_t *data, uint32_t length);

/** 用 SNTP 时间重设本地基准；之后本地时间 = 基准 + tick 累加，断网不倒退。 */
void App_SetNetworkTime(uint16_t year,  uint8_t month,  uint8_t day,
                        uint8_t hour,   uint8_t minute, uint8_t second);

/** 查询是否已经成功做过 SNTP 校时：1=已校时，0=仍用固定基准。 */
uint8_t App_IsTimeSynced(void);

/** 取当前时间填 timestamp[20]，格式 "yyyy-MM-dd HH:mm:ss"。 */
void App_CopyFixedTime(char timestamp[20]);

#endif /* APP_COMMON_H */
