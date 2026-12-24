/**
 * @file app_types.h
 * @brief 任务间共享的数据类型：刷卡事件、传感器快照、离线记录、控制命令。
 */
#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdint.h>

typedef enum
{
    DEVICE_COMMAND_NONE = 0U,
    DEVICE_COMMAND_OPEN_DOOR,
    DEVICE_COMMAND_CLOSE_DOOR
} DeviceCommand_t;

typedef enum
{
    STORAGE_COMMAND_MARK_SENT = 1U
} StorageCommandType_t;

/* OTA 状态与标志页布局见 ota_common.h（APP 与 bootloader 共用） */

typedef struct
{
    StorageCommandType_t type;
    uint32_t sequence;
} StorageCommand_t;

/* 一次 RFID 刷卡事件 */
typedef struct
{
    char cardId[16];       /* 卡号字符串 */
    uint8_t cardType;      /* 1=操作员卡，2=试剂卡 */
} RfidEvent_t;

/* 一次传感器采集结果 */
typedef struct
{
    int16_t temperature;   /* DHT11 温度，×10 定点数：256 表示 25.6°C */
    int16_t humidity;      /* DHT11 湿度，×10 定点数：568 表示 56.8% */
    float weight;          /* HX711 本次采样重量，由业务状态决定是领用前或领用后 */
    uint16_t distanceCm;   /* HC-SR04 距离 */
    uint8_t bottlePresent; /* 超声波判断是否放入试剂瓶 */
    char timestamp[20];    /* YYYY-MM-DD HH:MM:SS；SNTP 校时 + tick 守时生成 */
} SensorData_t;

/* 需要写入 W25QXX 的离线记录 */
typedef struct
{
    SensorData_t sensorData;
    uint32_t sequence;     /* 数据序号 */
    char operatorId[16];   /* 操作员卡 UID */
    char reagentId[16];    /* 试剂瓶卡 UID */
    float weightBefore;    /* 领用前的试剂瓶重量，单位 g */
    float weightAfter;     /* 领用后放回时的试剂瓶重量，单位 g */
    float weightDelta;     /* 取用量：领用前重量 - 领用后重量，单位 g */
} StorageRecord_t;

#endif /* APP_TYPES_H */

