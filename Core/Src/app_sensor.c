/**
 * @file app_sensor.c
 * @brief 采集任务：收到 SensorReadySem 后采快照（重量/温湿度/测距），做超标告警并投递。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_KeyLedBuzzer.h"
#include "bsp_dht11.h"
#include "bsp_hc_sr04.h"
#include "bsp_hx711.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osSemaphoreId_t SensorReadySemHandle;
extern osMessageQueueId_t SensorDataQueueHandle;

/* 环境超标报警：GSP 常温库 10~30°C / 35%~75%RH，判据用 ×10 定点数，超限调 StatusIndicator_Alarm()。 */
static void App_CheckEnvironmentAlarm(int16_t temperature10, int16_t humidity10)
{
    if ((temperature10 < ENV_TEMP_LOW_10) || (temperature10 > ENV_TEMP_HIGH_10) ||
        (humidity10 < ENV_HUMI_LOW_10) || (humidity10 > ENV_HUMI_HIGH_10))
    {
        char message[160];
        int32_t temp10 = (int32_t)temperature10;
        int32_t humi10 = (int32_t)humidity10;
        (void)snprintf(message, sizeof(message),
            "[ALARM] Temp/RH out of range temperature=%ld.%ldC humidity=%ld.%ld%% (normal 10~30C/35~75%%RH)\r\n",
            (long)(temp10 / 10L), (long)(temp10 % 10L),
            (long)(humi10 / 10L), (long)(humi10 % 10L));
        App_Print(message);
        StatusIndicator_Alarm();
    }
}

void AppTask_RunSensor(void *argument)
{
    SensorData_t data;
    DHT11_Data_t dht;
    uint32_t distance;
    (void)argument;
    float weight;
    uint8_t attempt;
    HCSR04_Init();
    HX711_Init();
    DHT11_Init();
    App_Print("[SYS] Sensor task init OK\r\n");

    for (;;)
    {
        /* 等待 TraceTask 的就绪信号，500 ms 切片以便期间上报心跳 */
        Health_Beat();
        while (osSemaphoreAcquire(SensorReadySemHandle, 500U) != osOK)
        {
            Health_Beat();
        }
        memset(&data, 0, sizeof(data));
        App_CopyFixedTime(data.timestamp);

        /* 等机械振动衰减后再判断重量是否稳定 */
        osDelay(SCALE_SETTLE_TIME_MS);
        for (attempt = 0U; attempt < WEIGHT_READ_RETRY_COUNT; ++attempt)
        {
            /* 单次稳定称重最坏要 1.3 s，循环内补心跳，避免被判失联 */
            Health_Beat();
            if (HX711_ReadStableWeightGram(&weight) != 0U)
            {
                break;
            }
            App_Print("[FLOW] HX711 weight abnormal, keep off the scale, re-measuring\r\n");
            osDelay(200U);
        }
        if (attempt >= WEIGHT_READ_RETRY_COUNT)
        {
            App_Print("[FLOW] HX711 failed 3 times, sampling cancelled\r\n");
            continue;
        }
        data.weight = weight;
        App_Print("[FLOW] HX711 stable weight OK\r\n");

        /* DHT11 读真实值；读失败时用固定兜底值，避免流程卡死 */
        if (DHT11_Read(&dht) == 0U)
        {
            App_Print("[FLOW] DHT11 read FAIL, using fallback temp/RH\r\n");
            data.temperature = DHT11_FALLBACK_TEMPERATURE_10;
            data.humidity = DHT11_FALLBACK_HUMIDITY_10;
        }
        else
        {
            data.temperature = (int16_t)(dht.temperatureInteger * 10 + dht.temperatureDecimal);
            data.humidity = (int16_t)(dht.humidityInteger * 10 + dht.humidityDecimal);
            App_Print("[FLOW] DHT11 temp/RH read OK\r\n");
        }

        /* 环境超标时报警 */
        App_CheckEnvironmentAlarm(data.temperature, data.humidity);

#if (HCSR04_TEST_BYPASS != 0)
        /* 临时旁路：无超声波硬件，固定按 10cm 判为瓶子在位，保证快照能入队 */
        (void)distance;
        data.distanceCm = 10U;
        data.bottlePresent = 1U;
#else
        if (HCSR04_ReadMedianDistanceCm(&distance) == 0U)
        {
            App_Print("[FLOW] Distance check FAIL\r\n");
            continue;
        }
        data.distanceCm = (uint16_t)distance;
        data.bottlePresent = (distance <= BOTTLE_DETECT_DISTANCE_CM) ? 1U : 0U;
#endif
        /* 快照交给 TraceTask */
        if (osMessageQueuePut(SensorDataQueueHandle, &data, 0U, 0U) == osOK)
            App_Print("[FLOW] Sensor data enqueued OK\r\n");
    }
}

