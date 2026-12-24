/**
 * @file app_config.h
 * @brief 应用全局配置：设备 ID、Broker 地址、主题、缓存容量与超时值。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "app_types.h"

/* 时间与时间戳 */
#define APP_FIXED_TIMESTAMP "2026-09-15 12:00:00"   /* SNTP 未同步前的初始时间基准 */

/* DHT11 读失败时的兜底温湿度（×10 定点数） */
#define DHT11_FALLBACK_TEMPERATURE_10  256   /* 25.6°C */
#define DHT11_FALLBACK_HUMIDITY_10     568   /* 56.8% */

/* ESP8266 WiFi 与 MQTT 客户端：来自 labtrace 实测验证的配置 */
#define ESP_WIFI_SSID       "YOUR_WIFI_SSID"
#define ESP_WIFI_PASSWORD   "YOUR_WIFI_PASSWORD"
#define ESP_MQTT_CLIENT_ID  "esp_stm32_001"

/* 环境阈值：药品常温库 GSP 规范 10~30°C、相对湿度 35%~75%
 * 单位与 DHT11 数据一致，为 ×10 定点数（300 表示 30.0°C / 75.0%） */
#define ENV_TEMP_LOW_10     100   /* 10.0°C 下限 */
#define ENV_TEMP_HIGH_10    300   /* 30.0°C 上限 */
#define ENV_HUMI_LOW_10     350   /* 35.0%RH 下限 */
#define ENV_HUMI_HIGH_10    750   /* 75.0%RH 上限 */

/* 采集与判定阈值 */
#define BOTTLE_DETECT_DISTANCE_CM 15U
#define BOTTLE_CONFIRM_COUNT      3U
#define WEIGHT_CHANGE_DEADBAND_G  1.0f
#define SCALE_SETTLE_TIME_MS      800U
#define WEIGHT_READ_RETRY_COUNT   3U
#define SENSOR_RESULT_TIMEOUT_MS  7000U

/* 临时硬件旁路：未接 HC-SR04 时置 1，跳过测距并按“在位/取走”自动通过；
 * 接上超声波后改回 0（仅用于单模块联调，勿带入正式版）。 */
#define HCSR04_TEST_BYPASS        1

/* 健康监测：超时值必须小于 IWDG 溢出（约 4s）才有复位窗口 */
#define HEALTH_TIMEOUT_MS      3000U
#define HEALTH_CHECK_PERIOD_MS 200U    /* 心跳巡检周期，远小于 3s 失联门限 */

/* Flash 存储布局：32 槽 × 128B = 4KB（W25Q64 一个扇区） */
#define STORAGE_LOG_BASE_ADDRESS 0x00010000UL
#define STORAGE_LOG_SLOT_SIZE    128U
#define STORAGE_LOG_SLOT_COUNT   32U

/* 槽位内字段偏移与标记 */
#define SLOT_MARKER_OFFSET   0U
#define SLOT_MAGIC_OFFSET    1U
#define SLOT_LENGTH_OFFSET   5U
#define SLOT_SEQUENCE_OFFSET 7U
#define SLOT_RECORD_OFFSET   11U
#define SLOT_CRC_OFFSET      (SLOT_RECORD_OFFSET + sizeof(StorageRecord_t))
#define SLOT_MAGIC           0x31525453UL
#define SLOT_PENDING         0xA5U
#define SLOT_SENT            0x00U

#endif /* APP_CONFIG_H */
