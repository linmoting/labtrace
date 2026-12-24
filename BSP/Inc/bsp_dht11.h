/**
 * @file bsp_dht11.h
 * @brief DHT11 温湿度驱动：DATA 接 PA1，VCC 接 3.3V/5V，GND 共地。
 * @details 单总线协议；裸传感器需在 DATA 外加 4.7k~10k 上拉。
 */
#ifndef BSP_DHT11_H
#define BSP_DHT11_H

#include <stdint.h>

typedef struct
{
    uint8_t humidityInteger;
    uint8_t humidityDecimal;
    uint8_t temperatureInteger;
    uint8_t temperatureDecimal;
} DHT11_Data_t;

/** 初始化 DWT 计时和 DATA 引脚，等上电稳定。 */
void DHT11_Init(void);

/** 读一组温湿度并校验；成功返回 1，失败返回 0。 */
uint8_t DHT11_Read(DHT11_Data_t *data);

#endif /* BSP_DHT11_H */
