/**
 * @file app_tasks.h
 * @brief 应用层任务聚合头：包含全部子模块头文件。
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "app_types.h"
#include "app_config.h"
#include "app_common.h"
#include "app_storage.h"

#include <stdint.h>

/* 六个任务入口 */
void AppTask_RunSensor(void *argument);
void AppTask_RunRfid(void *argument);
void AppTask_RunTrace(void *argument);
void AppTask_RunHealth(void *argument);
/* AppTask_RunStorage 由 app_storage.h 提供 */

/** 心跳上报：任务里调一次，内部按 osThreadGetId() 找到自己那一行。 */
void Health_Beat(void);

#endif /* APP_TASKS_H */
