/**
 * @file bsp_KeyLedBuzzer.h
 * @brief LED、蜂鸣器报警提示：PA8 LED、PA15 蜂鸣器（高电平有效）。
 * @details 仅用于温湿度超标等报警：Alarm 点亮约 200 ms，Process 由 HealthTask 周期调用熄灭。
 *          本工程未使用按键，文件名中的 Key 为历史命名。
 */
#ifndef BSP_KEY_LED_BUZZER_H
#define BSP_KEY_LED_BUZZER_H

#include <stdint.h>

void StatusIndicator_Init(void);
void StatusIndicator_Alarm(void);
void StatusIndicator_Process(void);

#endif /* BSP_KEY_LED_BUZZER_H */
