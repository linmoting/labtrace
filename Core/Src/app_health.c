/**
 * @file app_health.c
 * @brief 健康监测任务：心跳巡检、3 s 失联判定、IWDG 喂狗、栈高水位打印。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_KeyLedBuzzer.h"
#include "iwdg.h"
#include <stdio.h>
#include <string.h>

/* RTOS 对象（定义在 freertos.c） */
extern osThreadId_t ESP8266TaskHandle;
extern osThreadId_t SensorTaskHandle;
extern osThreadId_t RfidTaskHandle;
extern osThreadId_t TraceTaskHandle;
extern osThreadId_t StorageTaskHandle;
extern osThreadId_t HealthTaskHandle;

/* 心跳表：静态存句柄变量地址，无需初始化函数 */
typedef struct
{
    osThreadId_t *handle;
    uint32_t lastTick;
    uint8_t alive;                /* 上次巡检结论：1=正常，0=失联 */
} TaskHeartbeat_t;

static TaskHeartbeat_t healthTable[] =
{
    { &ESP8266TaskHandle, 0U, 1U },
    { &SensorTaskHandle,  0U, 1U },
    { &RfidTaskHandle,    0U, 1U },
    { &TraceTaskHandle,   0U, 1U },
    { &StorageTaskHandle, 0U, 1U }
};

#define HEALTH_ROW_COUNT (sizeof(healthTable) / sizeof(healthTable[0]))

void Health_Beat(void)
{
    osThreadId_t self = osThreadGetId();
    uint32_t index;

    for (index = 0U; index < HEALTH_ROW_COUNT; ++index)
    {
        if (*healthTable[index].handle == self)
        {
            healthTable[index].lastTick = osKernelGetTickCount();
            return;
        }
    }
}

/* 打印全部 6 个任务的栈高水位：返回"历史剩余最小值"，单位 word，乘 4 得字节。 */
static void App_PrintStackWatermarks(void)
{
    static const char * const names[6] =
    {
        "ESP8266Task", "SensorTask", "RfidTask",
        "TraceTask", "StorageTask", "HealthTask"
    };
    osThreadId_t * const handles[6] =
    {
        &ESP8266TaskHandle, &SensorTaskHandle, &RfidTaskHandle,
        &TraceTaskHandle, &StorageTaskHandle, &HealthTaskHandle
    };
    uint32_t index;
    char line[96];

    App_Print("[HWM] stack high-water mark (min free, bytes):\r\n");
    for (index = 0U; index < 6U; ++index)
    {
        uint32_t remainWords = 0U;
        if (*handles[index] != NULL)
        {
            remainWords = uxTaskGetStackHighWaterMark(*handles[index]);
        }
        (void)snprintf(line, sizeof(line), "[HWM] %-13s %5lu B free\r\n",
                       names[index], (unsigned long)(remainWords * 4U));
        App_Print(line);
    }
}

void AppTask_RunHealth(void *argument)
{
    uint32_t checkElapsedMs = 0U;
    uint32_t hwmElapsedMs = 0U;
    uint32_t index;
    char message[96];

    (void)argument;
    StatusIndicator_Init();
    App_Print("\r\n[SYS] Traceability terminal START\r\n");
    for (;;)
    {
        StatusIndicator_Process();
        osDelay(20U);
        checkElapsedMs += 20U;
        hwmElapsedMs += 20U;

        /* 每 5 s 打印栈高水位 */
        if (hwmElapsedMs >= 5000U)
        {
            hwmElapsedMs = 0U;
            App_PrintStackWatermarks();
        }

        /* 任一任务心跳超时就停止喂狗，IWDG 约 4 s 复位 */
        if (checkElapsedMs >= HEALTH_CHECK_PERIOD_MS)
        {
            uint32_t now = osKernelGetTickCount();
            uint8_t allAlive = 1U;

            checkElapsedMs = 0U;
            for (index = 0U; index < HEALTH_ROW_COUNT; ++index)
            {
                TaskHeartbeat_t *row = &healthTable[index];
                osThreadId_t handle = *row->handle;
                uint32_t ageMs;

                if (handle == NULL) continue;   /* 任务没创建成功，不参与判定 */
                ageMs = now - row->lastTick;

                if (ageMs > HEALTH_TIMEOUT_MS)
                {
                    allAlive = 0U;
                    if (row->alive != 0U)
                    {
                        row->alive = 0U;
                        (void)snprintf(message, sizeof(message),
                                       "[Health] %s heartbeat LOST %lums, stop feeding watchdog\r\n",
                                       osThreadGetName(handle), (unsigned long)ageMs);
                        App_Print(message);
                    }
                }
                else if (row->alive == 0U)
                {
                    row->alive = 1U;
                    (void)snprintf(message, sizeof(message), "[Health] %s heartbeat recovered\r\n",
                                   osThreadGetName(handle));
                    App_Print(message);
                }
            }
            if (allAlive != 0U) HAL_IWDG_Refresh(&hiwdg);
        }
    }
}

