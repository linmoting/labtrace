/**
 * @file bsp_hx711.h
 * @brief HX711 称重驱动：DT 接 PB0，SCK 接 PB1，3.3V 供电、共地。
 */
#ifndef BSP_HX711_H
#define BSP_HX711_H

#include <stdint.h>

/** SCK 置低并初始化微秒计时。 */
void HX711_Init(void);

/** 采 9 次取中间 5 次平均；稳定且在量程内返回 1，否则返回 0。 */
uint8_t HX711_ReadStableWeightGram(float *weightGram);

#endif /* BSP_HX711_H */
