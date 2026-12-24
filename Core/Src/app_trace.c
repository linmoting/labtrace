/**
 * @file app_trace.c
 * @brief 追溯状态机任务：消费卡事件/传感器数据/命令，驱动八态领用归还流程，
 *        生成记录投递 StorageQueue，并操作舵机。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_servo.h"
#include "bsp_hc_sr04.h"
#include "bsp_rc522.h"
#include "bsp_dht11.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMessageQueueId_t RfidEventQueueHandle;
extern osMessageQueueId_t SensorDataQueueHandle;
extern osMessageQueueId_t StorageQueueHandle;
extern osMessageQueueId_t DeviceCommandQueueHandle;
extern osSemaphoreId_t SensorReadySemHandle;

static void App_PrintRecord(const StorageRecord_t *record)
{
    char message[240];
    int32_t temperature10 = record->sensorData.temperature;   /* 已是 ×10 定点数 */
    int32_t humidity10 = record->sensorData.humidity;         /* 已是 ×10 定点数 */
    int32_t weightBefore10 = (int32_t)(record->weightBefore * 10.0f);
    int32_t weightAfter10 = (int32_t)(record->weightAfter * 10.0f);
    int32_t weightDelta10 = (int32_t)(record->weightDelta * 10.0f);

    (void)snprintf(message, sizeof(message),
                   "[REC] operator=%s reagent=%s time=%s "
                   "before=%ld.%ldg after=%ld.%ldg used=%ld.%ldg "
                   "temperature=%ld.%ldC humidity=%ld.%ld%% distance=%ucm\r\n",
                   record->operatorId, record->reagentId, record->sensorData.timestamp,
                   (long)(weightBefore10 / 10L),
                   (long)(weightBefore10 >= 0 ? weightBefore10 % 10L : -(weightBefore10 % 10L)),
                   (long)(weightAfter10 / 10L),
                   (long)(weightAfter10 >= 0 ? weightAfter10 % 10L : -(weightAfter10 % 10L)),
                   (long)(weightDelta10 / 10L),
                   (long)(weightDelta10 >= 0 ? weightDelta10 % 10L : -(weightDelta10 % 10L)),
                   (long)(temperature10 / 10L), (long)(temperature10 % 10L),
                   (long)(humidity10 / 10L), (long)(humidity10 % 10L),
                   record->sensorData.distanceCm);
    App_Print(message);
}

static void App_PrintWeight(const char *label, float weight)
{
    char message[96];
    int32_t weight10 = (int32_t)(weight * 10.0f);

    (void)snprintf(message, sizeof(message),
                   "[FLOW] %s: %ld.%ldg\r\n", label,
                   (long)(weight10 / 10L),
                   (long)(weight10 >= 0 ? weight10 % 10L : -(weight10 % 10L)));
    App_Print(message);
}

/* 等待原语：等卡/等位置/等称重；每次只推进一步，主循环仍会喂心跳、收命令。 */

/* 等卡：读到期望类型返回 1；100 ms 超时或类型不符返回 0。 */
static uint8_t Trace_WaitCard(uint8_t cardType, RfidEvent_t *out)
{
    if ((osMessageQueueGet(RfidEventQueueHandle, out, NULL, 100U) == osOK) &&
        (out->cardType == cardType))
        return 1U;
    return 0U;
}

/* 等位置：按 wantPresent 判在位/取走，连续确认 BOTTLE_CONFIRM_COUNT 次返回 1。 */
static uint8_t Trace_CheckBottle(uint8_t wantPresent, uint8_t *detectedCount)
{
#if (HCSR04_TEST_BYPASS != 0)
    /* 临时旁路：无超声波硬件，按“命中”计数直接放行，便于联调刷卡与称重 */
    (void)wantPresent;
    ++(*detectedCount);
    osDelay(100U);
    return (*detectedCount >= BOTTLE_CONFIRM_COUNT) ? 1U : 0U;
#else
    uint32_t distance = 0U;
    uint8_t hit;

    if (wantPresent != 0U)
        hit = (HCSR04_ReadMedianDistanceCm(&distance) != 0U) && (distance <= BOTTLE_DETECT_DISTANCE_CM);
    else
        hit = (HCSR04_ReadMedianDistanceCm(&distance) == 0U) || (distance > BOTTLE_DETECT_DISTANCE_CM);

    if (hit != 0U)
        ++(*detectedCount);
    else
        *detectedCount = 0U;

    osDelay(100U);
    return (*detectedCount >= BOTTLE_CONFIRM_COUNT) ? 1U : 0U;
#endif
}

/* 等称重：500 ms 分片等 SensorDataQueue 并喂心跳；超时 SENSOR_RESULT_TIMEOUT_MS 返回 0。 */
static uint8_t Trace_WaitWeight(SensorData_t *sensor)
{
    uint32_t waitedMs = 0U;

    for (;;)
    {
        if (osMessageQueueGet(SensorDataQueueHandle, sensor, NULL, 500U) == osOK)
            return 1U;
        Health_Beat();
        waitedMs += 500U;
        if (waitedMs >= SENSOR_RESULT_TIMEOUT_MS)
            return 0U;
    }
}

void AppTask_RunTrace(void *argument)
{
    typedef enum
    {
        TRACE_WAIT_OPERATOR = 0,
        TRACE_WAIT_BOTTLE_BEFORE,
        TRACE_WAIT_REAGENT_BEFORE,
        TRACE_WAIT_SENSOR_BEFORE,
        TRACE_WAIT_BOTTLE_REMOVED,
        TRACE_WAIT_BOTTLE_RETURNED,
        TRACE_WAIT_REAGENT_AFTER,
        TRACE_WAIT_SENSOR_AFTER
    } TraceState_t;
    TraceState_t state = TRACE_WAIT_OPERATOR;
    RfidEvent_t event;
    SensorData_t sensor;
    StorageRecord_t record;
    char operatorId[16] = {0};
    char reagentId[16] = {0};
    float weightBefore = 0.0f;
    uint8_t detectedCount = 0U;
    DeviceCommand_t command;
    (void)argument;
    if (Servo_Init() == 0U) { Servo_Close(); App_Print("[SYS] Servo init FAIL\r\n"); }
    App_Print("[FLOW] Waiting for operator card\r\n");

    for (;;)
    {
        Health_Beat();
        /* 执行 MQTT 开关门命令，舵机只在本任务操作 */
        if (osMessageQueueGet(DeviceCommandQueueHandle, &command, NULL, 0U) == osOK)
        {
            switch (command)
            {
                case DEVICE_COMMAND_OPEN_DOOR:
                    Servo_Open();
                    App_Print("[CTRL] MQTT remote OPEN executed\r\n");
                    break;

                case DEVICE_COMMAND_CLOSE_DOOR:
                    Servo_Close();
                    App_Print("[CTRL] MQTT remote CLOSE executed\r\n");
                    break;

                default:
                    break;
            }
        }

        switch (state)
        {
            case TRACE_WAIT_OPERATOR:
                if (Trace_WaitCard((uint8_t)RC522_CARD_OPERATOR, &event) != 0U)
                {
                    strcpy(operatorId, event.cardId);
                    Servo_Open();
                    App_Print("[FLOW] Operator matched, servo OPEN OK\r\n");
                    App_Print("[FLOW] Place reagent bottle on the scale\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_BEFORE;
                }
                break;

            case TRACE_WAIT_BOTTLE_BEFORE:
                if (Trace_CheckBottle(1U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle detected, swipe reagent bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_BEFORE;
                }
                break;

            case TRACE_WAIT_REAGENT_BEFORE:
                if (Trace_WaitCard((uint8_t)RC522_CARD_REAGENT, &event) != 0U)
                {
                    strcpy(reagentId, event.cardId);
                    App_Print("[FLOW] Reagent bottle verified, start pre-use weighing\r\n");
                    (void)osSemaphoreRelease(SensorReadySemHandle);
                    state = TRACE_WAIT_SENSOR_BEFORE;
                }
                break;

            case TRACE_WAIT_SENSOR_BEFORE:
                if (Trace_WaitWeight(&sensor) == 0U)
                {
                    App_Print("[FLOW] Pre-use weighing timeout, re-swipe bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_BEFORE;
                }
                else if (sensor.bottlePresent == 0U)
                {
                    App_Print("[FLOW] Pre-use check: no bottle detected, replace it\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_BEFORE;
                }
                else
                {
                    weightBefore = sensor.weight;
                    App_PrintWeight("weight before", weightBefore);
                    App_Print("[FLOW] Pre-use weight recorded, remove and use the bottle\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_REMOVED;
                }
                break;

            case TRACE_WAIT_BOTTLE_REMOVED:
                /* Read failure/no echo or distance over threshold means bottle removed */
                if (Trace_CheckBottle(0U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle removal detected, return it to the scale after use\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_RETURNED;
                }
                break;

            case TRACE_WAIT_BOTTLE_RETURNED:
                if (Trace_CheckBottle(1U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle return detected, swipe the same bottle card again\r\n");
                    state = TRACE_WAIT_REAGENT_AFTER;
                }
                break;

            case TRACE_WAIT_REAGENT_AFTER:
                if (Trace_WaitCard((uint8_t)RC522_CARD_REAGENT, &event) != 0U)
                {
                    if (strcmp(event.cardId, reagentId) != 0)
                    {
                        App_Print("[FLOW] Bottle card mismatch, return the original bottle and re-swipe\r\n");
                    }
                    else
                    {
                        App_Print("[FLOW] Bottle recheck OK, start post-use weighing\r\n");
                        (void)osSemaphoreRelease(SensorReadySemHandle);
                        state = TRACE_WAIT_SENSOR_AFTER;
                    }
                }
                break;

            case TRACE_WAIT_SENSOR_AFTER:
                if (Trace_WaitWeight(&sensor) == 0U)
                {
                    App_Print("[FLOW] Post-use weighing timeout, re-swipe bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_AFTER;
                }
                else if (sensor.bottlePresent == 0U)
                {
                    App_Print("[FLOW] Post-use check: no bottle detected, replace it\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_RETURNED;
                }
                else
                {
                    memset(&record, 0, sizeof(record));
                    record.sensorData = sensor;
                    record.weightBefore = weightBefore;
                    record.weightAfter = sensor.weight;
                    record.weightDelta = record.weightBefore - record.weightAfter;
                    if ((record.weightDelta > -WEIGHT_CHANGE_DEADBAND_G) &&
                        (record.weightDelta < WEIGHT_CHANGE_DEADBAND_G))
                        record.weightDelta = 0.0f;
                    App_PrintWeight("weight after", record.weightAfter);
                    App_PrintWeight("weight used", record.weightDelta);
                    strcpy(record.operatorId, operatorId);
                    strcpy(record.reagentId, reagentId);
                    App_PrintRecord(&record);

                    /* 只投递记录，不等待 Flash 擦写 */
                    if (osMessageQueuePut(StorageQueueHandle, &record, 0U, 0U) == osOK)
                    {
                        App_Print("[FLOW] Record submitted to storage, waiting for Flash write\r\n");
                    }
                    else
                    {
                        App_Print("[FLOW] W25Q64 storage queue full, record not submitted\r\n");
                    }

                    Servo_Close();
                    App_Print("[FLOW] Servo CLOSE OK, use cycle complete\r\n");
                    App_Print("[FLOW] Waiting for next operator card\r\n");
                    state = TRACE_WAIT_OPERATOR;
                }
                break;

            default:
                state = TRACE_WAIT_OPERATOR;
                break;
        }
    }
}

