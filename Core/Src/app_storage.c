/**
 * @file app_storage.c
 * @brief 存储任务：W25Q64 落盘、回读校验、断网补发。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "app_common.h"
#include "cmsis_os2.h"
#include "bsp_w25qxx.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMutexId_t SpiMutexHandle;
extern osMessageQueueId_t MqttPublishQueueHandle;
extern osMessageQueueId_t StorageCommandQueueHandle;
extern osMessageQueueId_t StorageQueueHandle;

static uint32_t nextWriteSlot = STORAGE_LOG_SLOT_COUNT;
static uint32_t nextRecordSequence = 1U;
static uint8_t storageHasPending;
static uint8_t pendingQueued[STORAGE_LOG_SLOT_COUNT];

static uint8_t StorageCache_ReadSlot(uint32_t slot, uint8_t *marker,
                                     StorageRecord_t *record)
{
    uint8_t header[10];
    uint32_t address = STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE;
    uint32_t magic;
    uint16_t length;
    uint32_t sequence;
    uint32_t expectedCrc;
    uint32_t actualCrc;
    uint8_t crcData[4U + sizeof(StorageRecord_t)];

    if (W25QXX_Read(address, marker, 1U) == 0U) return 0U;
    if (*marker == 0xFFU) return 1U;
    if ((*marker != SLOT_PENDING) && (*marker != SLOT_SENT)) return 0U;
    if (W25QXX_Read(address + SLOT_MAGIC_OFFSET, header, sizeof(header)) == 0U) return 0U;
    memcpy(&magic, &header[0], sizeof(magic));
    memcpy(&length, &header[4], sizeof(length));
    memcpy(&sequence, &header[6], sizeof(sequence));
    if ((magic != SLOT_MAGIC) || (length != sizeof(StorageRecord_t))) return 0U;
    if (W25QXX_Read(address + SLOT_RECORD_OFFSET, (uint8_t *)record, length) == 0U) return 0U;
    memcpy(&crcData[0], &sequence, sizeof(sequence));
    memcpy(&crcData[4], record, sizeof(StorageRecord_t));
    if (W25QXX_Read(address + SLOT_CRC_OFFSET, (uint8_t *)&expectedCrc,
                    sizeof(expectedCrc)) == 0U) return 0U;
    actualCrc = App_Crc32(crcData, sizeof(crcData));
    return (actualCrc == expectedCrc && record->sequence == sequence) ? 1U : 0U;
}

static void StorageCache_QueueUnqueuedPending(void)
{
    uint32_t slot;
    uint8_t marker;
    StorageRecord_t record;

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
    {
        if (pendingQueued[slot] != 0U) continue;
        if ((StorageCache_ReadSlot(slot, &marker, &record) != 0U) &&
            (marker == SLOT_PENDING) &&
            (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 0U) == osOK))
            pendingQueued[slot] = 1U;
    }
}

/* 启动扫描恢复 pending 队列与下一个空槽 */
static void StorageCache_ScanOnBoot(void)
{
    uint32_t slot;
    uint8_t marker;
    uint8_t slotData[STORAGE_LOG_SLOT_SIZE];
    StorageRecord_t record;
    nextWriteSlot = STORAGE_LOG_SLOT_COUNT;
    nextRecordSequence = 1U;
    storageHasPending = 0U;
    memset(pendingQueued, 0, sizeof(pendingQueued));

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
    {
        if (W25QXX_Read(STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE,
                        slotData, sizeof(slotData)) == 0U) continue;
        marker = slotData[SLOT_MARKER_OFFSET];
        if (marker == 0xFFU)
        {
            uint16_t i;
            uint8_t blank = 1U;
            for (i = 0U; i < sizeof(slotData); ++i)
            {
                if (slotData[i] != 0xFFU) { blank = 0U; break; }
            }
            if ((blank != 0U) && (nextWriteSlot == STORAGE_LOG_SLOT_COUNT))
                nextWriteSlot = slot;
            continue;
        }
        if (StorageCache_ReadSlot(slot, &marker, &record) == 0U)
        {
            App_Print("[STORAGE] Invalid slot detected, skip\r\n");
            continue;
        }
        if (marker == SLOT_PENDING)
        {
            storageHasPending = 1U;
            if (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 0U) == osOK)
                pendingQueued[slot] = 1U;
        }
        if (record.sequence >= nextRecordSequence)
            nextRecordSequence = record.sequence + 1U;
    }
}

/* 写入并回读校验通过后才交给 MQTT */
static uint8_t StorageCache_WritePending(const StorageRecord_t *record)
{
    uint8_t buffer[STORAGE_LOG_SLOT_SIZE];
    uint32_t magic = SLOT_MAGIC;
    uint16_t length = sizeof(StorageRecord_t);
    uint32_t crc;
    uint32_t address;
    uint32_t slot;
    StorageRecord_t verifyRecord;
    uint8_t marker;

    if (nextWriteSlot >= STORAGE_LOG_SLOT_COUNT)
    {
        uint8_t hasLivePending = 0U;
        for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
        {
            if ((StorageCache_ReadSlot(slot, &marker, &verifyRecord) != 0U) &&
                (marker == SLOT_PENDING))
            {
                hasLivePending = 1U;
                break;
            }
        }
        if (hasLivePending != 0U)
        {
            App_Print("[STORAGE] Cache full with pending records, overwrite rejected\r\n");
            return 0U;
        }
        if (W25QXX_EraseSector(STORAGE_LOG_BASE_ADDRESS) == 0U) return 0U;
        nextWriteSlot = 0U;
        memset(pendingQueued, 0, sizeof(pendingQueued));
    }

    memset(buffer, 0xFF, sizeof(buffer));
    memcpy(&buffer[SLOT_MAGIC_OFFSET], &magic, sizeof(magic));
    memcpy(&buffer[SLOT_LENGTH_OFFSET], &length, sizeof(length));
    memcpy(&buffer[SLOT_SEQUENCE_OFFSET], &record->sequence, sizeof(record->sequence));
    memcpy(&buffer[SLOT_RECORD_OFFSET], record, sizeof(*record));
    {
        uint8_t crcData[4U + sizeof(StorageRecord_t)];
        memcpy(&crcData[0], &record->sequence, sizeof(record->sequence));
        memcpy(&crcData[4], record, sizeof(*record));
        crc = App_Crc32(crcData, sizeof(crcData));
    }
    memcpy(&buffer[SLOT_CRC_OFFSET], &crc, sizeof(crc));
    address = STORAGE_LOG_BASE_ADDRESS + nextWriteSlot * STORAGE_LOG_SLOT_SIZE;
    if (W25QXX_PageProgram(address + SLOT_MAGIC_OFFSET, &buffer[SLOT_MAGIC_OFFSET],
                           (uint16_t)(SLOT_CRC_OFFSET + sizeof(crc) - SLOT_MAGIC_OFFSET)) == 0U)
    {
        App_Print("[STORAGE] Slot body write FAIL\r\n");
        return 0U;
    }
    marker = SLOT_PENDING;
    if (W25QXX_PageProgram(address, &marker, 1U) == 0U)
    {
        App_Print("[STORAGE] Marker program FAIL\r\n");
        return 0U;
    }
    if (StorageCache_ReadSlot(nextWriteSlot, &marker, &verifyRecord) == 0U)
    {
        App_Print("[STORAGE] Readback invalid (magic/crc)\r\n");
        return 0U;
    }
    if ((marker != SLOT_PENDING) || (verifyRecord.sequence != record->sequence))
    {
        App_Print("[STORAGE] Readback mismatch\r\n");
        return 0U;
    }
    ++nextWriteSlot;
    storageHasPending = 1U;
    return 1U;
}

static void StorageCache_MarkSent(uint32_t sequence)
{
    uint32_t slot;
    StorageRecord_t rec;
    uint8_t marker;
    uint8_t matched = 0U;
    uint8_t markFailed = 0U;

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; slot++)
    {
        if (StorageCache_ReadSlot(slot, &marker, &rec) == 0U) continue;
        if ((marker == SLOT_PENDING) && (rec.sequence == sequence))
        {
            uint8_t sent = SLOT_SENT;
            matched = 1U;
            if (W25QXX_PageProgram(STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE,
                                   &sent, 1U) == 0U)
            {
                App_Print("[STORAGE] sent flag update FAIL, will resend after reboot\r\n");
                markFailed = 1U;
            }
        }
    }
    if ((matched != 0U) && (markFailed == 0U))
    {
        storageHasPending = 0U;
        for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
        {
            if ((StorageCache_ReadSlot(slot, &marker, &rec) != 0U) &&
                (marker == SLOT_PENDING))
            {
                storageHasPending = 1U;
            }
        }
        if (storageHasPending == 0U) memset(pendingQueued, 0, sizeof(pendingQueued));
        else StorageCache_QueueUnqueuedPending();
    }
}

void AppTask_RunStorage(void *argument)
{
    StorageRecord_t record;
    StorageCommand_t command;
    uint8_t jedecMfr;
    uint8_t jedecType;
    uint8_t jedecCap;
    char diag[64];

    (void)argument;
    (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
    W25QXX_Init();
    if (W25QXX_ReadJedecId(&jedecMfr, &jedecType, &jedecCap) != 0U)
    {
        (void)snprintf(diag, sizeof(diag), "[SYS] W25Q64 JEDEC ID: %02X %02X %02X\r\n",
                       (unsigned int)jedecMfr, (unsigned int)jedecType, (unsigned int)jedecCap);
    }
    else
    {
        (void)strcpy(diag, "[SYS] W25Q64 JEDEC ID read FAIL\r\n");
    }
    App_Print(diag);
    StorageCache_ScanOnBoot();
    (void)osMutexRelease(SpiMutexHandle);
    App_Print("[SYS] W25Q64 storage task init OK\r\n");
    for (;;)
    {
        Health_Beat();
        if (osMessageQueueGet(StorageCommandQueueHandle, &command, NULL, 0U) == osOK)
        {
            (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
            if (command.type == STORAGE_COMMAND_MARK_SENT)
                StorageCache_MarkSent(command.sequence);
            (void)osMutexRelease(SpiMutexHandle);
        }
        else if (osMessageQueueGet(StorageQueueHandle, &record, NULL, 20U) == osOK)
        {
            uint8_t stored;
            record.sequence = nextRecordSequence++;
            (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
            stored = StorageCache_WritePending(&record);
            if (stored != 0U)
            {
                pendingQueued[nextWriteSlot - 1U] = 0U;
            }
            (void)osMutexRelease(SpiMutexHandle);
            if (stored != 0U)
            {
                if (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 1000U) == osOK)
                {
                    pendingQueued[nextWriteSlot - 1U] = 1U;
                    App_Print("[STORAGE] Flash verify OK, record queued to MQTT\r\n");
                }
                else
                    App_Print("[STORAGE] Record saved, MQTT queue full, resend after reboot\r\n");
            }
            else
            {
                --nextRecordSequence;   /* 写失败，回收本次序号，避免空洞 */
                App_Print("[STORAGE] Record NOT saved, publish not allowed\r\n");
            }
        }
    }
}

void StorageTask_HandleCommand(const StorageCommand_t *command)
{
    if ((command != NULL) && (StorageCommandQueueHandle != NULL))
        (void)osMessageQueuePut(StorageCommandQueueHandle, command, 0U, 0U);
}

