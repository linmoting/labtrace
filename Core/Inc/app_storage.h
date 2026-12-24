/**
 * @file app_storage.h
 * @brief 存储任务对外接口：Flash 落盘与 MQTT 命令处理。
 */
#ifndef APP_STORAGE_H
#define APP_STORAGE_H

#include "app_types.h"

/* 存储任务入口：由 FreeRTOS 创建后常驻运行 */
void AppTask_RunStorage(void *argument);

/** MQTT 发布成功后通知存储任务更新 Flash 槽位状态。 */
void StorageTask_HandleCommand(const StorageCommand_t *command);

#endif /* APP_STORAGE_H */
