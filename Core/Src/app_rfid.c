/**
 * @file app_rfid.c
 * @brief RFID 读卡任务：周期轮询 RC522，产生刷卡事件投递 RfidEventQueue。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_rc522.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMutexId_t SpiMutexHandle;
extern osMessageQueueId_t RfidEventQueueHandle;

/* 同卡冷却：防止接触抖动反复上报 */
#define RFID_SAME_CARD_COOLDOWN_MS 1000U

static void App_FormatUid(char *text, size_t textSize, const uint8_t uid[4])
{
    (void)snprintf(text, textSize, "%02X%02X%02X%02X", uid[0], uid[1], uid[2], uid[3]);
}

void AppTask_RunRfid(void *argument)
{
    (void)argument;

    uint8_t uid[4], lastUid[4] = {0U};
    uint8_t hasLastUid = 0U;
    uint32_t lastReportTick = 0U;
    uint32_t nowTick;
    RfidEvent_t event;
    RC522_CardType_t cardType;
    RC522_Status_t status;
    uint8_t version = 0U;
    char message[96];

    /* 初始化 RC522 期间独占 SPI 总线 */
    (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
    status = (RC522_Init() != 0U) ? RC522_STATUS_OK : RC522_STATUS_ERROR;
    if (status != RC522_STATUS_OK)
    {
        version = RC522_ReadVersion();
    }
    (void)osMutexRelease(SpiMutexHandle);
    if (status == RC522_STATUS_OK)
    {
        App_Print("[SYS] RC522 init OK\r\n");
    }
    else
    {
        (void)snprintf(message, sizeof(message),
                       "[SYS] RC522 init FAIL, version=0x%02X\r\n", version);
        App_Print(message);
    }

    for (;;)
    {
        Health_Beat();
        if (osMutexAcquire(SpiMutexHandle, 100U) == osOK)
        {
            status = RC522_ReadCard(uid, &cardType);
            (void)osMutexRelease(SpiMutexHandle);
        }
        else status = RC522_STATUS_ERROR;
        if (status == RC522_STATUS_NO_CARD) hasLastUid = 0U;
        else if ((status == RC522_STATUS_OK) && ((hasLastUid == 0U) || (memcmp(uid, lastUid, 4U) != 0)))
        {
            nowTick = osKernelGetTickCount();
            /* 冷却期内同 UID 忽略 */
            if ((memcmp(uid, lastUid, 4U) == 0) && ((nowTick - lastReportTick) < RFID_SAME_CARD_COOLDOWN_MS))
            {
                osDelay(100U);
                continue;
            }
            memcpy(lastUid, uid, 4U);
            hasLastUid = 1U;
            lastReportTick = nowTick;
            memset(&event, 0, sizeof(event));
            App_FormatUid(event.cardId, sizeof(event.cardId), uid);
            event.cardType = (uint8_t)cardType;
            /* 只投递事件，业务状态由 TraceTask 处理 */
            if (osMessageQueuePut(RfidEventQueueHandle, &event, 0U, 0U) == osOK)
            {
                const char *typeText = (cardType == RC522_CARD_OPERATOR) ? "Operator card recognized" :
                                       (cardType == RC522_CARD_REAGENT) ? "Reagent bottle card recognized" :
                                       "Unregistered card ignored";
                (void)snprintf(message, sizeof(message), "[FLOW] %s, UID=%s\r\n", typeText, event.cardId);
                App_Print(message);
            }
        }
        osDelay(100U);
    }
}

