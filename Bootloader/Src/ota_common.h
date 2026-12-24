/**
 * @file ota_common.h
 * @brief OTA 公共协议：标志页布局、状态编码、固件分区地址。
 * @details APP 工程与 bootloader 工程各放一份内容相同的本文件。
 *          标志页一律用固定字节偏移读写，不依赖结构体对齐，避免两工程编译选项差异导致错位。
 */
#ifndef OTA_COMMON_H
#define OTA_COMMON_H

#include <stdint.h>

/* ---------- 片内 Flash 标志页：0x0800FC00，1 KB ---------- */
#define OTA_FLAG_ADDR        0x0800FC00UL
#define OTA_FLAG_MAGIC       0x4F54415AUL   /* "OTA Z" */

/* 标志页固定偏移（字节），bootloader 与 APP 必须一致 */
#define OTA_OFF_MAGIC        0U
#define OTA_OFF_STATE        4U
#define OTA_OFF_VERSION      6U
#define OTA_OFF_IMAGESIZE    8U
#define OTA_OFF_IMAGECRC     12U
#define OTA_OFF_BOOTCOUNT    16U

/* ---------- 状态编码 ---------- */
#define OTA_STATE_IDLE       0xFFU   /* 擦除态，无升级 */
#define OTA_STATE_READY      0xA5U   /* 新固件已写入 W25Q64 且 CRC 通过，待搬移 */
#define OTA_STATE_TESTING    0x5AU   /* 已搬到片内，试运行中，等 APP 确认 */
#define OTA_STATE_CONFIRMED  0xC3U   /* APP 确认成功 */
#define OTA_STATE_ROLLBACK   0x3CU   /* 试运行失败，待回滚 */

/* ---------- 片内 APP 分区 ---------- */
#define OTA_APP_ADDR         0x08002800UL
#define OTA_APP_SIZE         0x0000D400UL   /* 53 KB */

/* ---------- W25Q64 分区（字节地址） ---------- */
#define OTA_NEW_FW_ADDR      0x00020000UL   /* 新固件区起点，56 KB / 14 扇区 */
#define OTA_BAK_FW_ADDR      0x0002E000UL   /* 备份区起点，56 KB / 14 扇区 */
#define OTA_FW_MAX_SIZE      0x0000E000UL   /* 56 KB 上限 */
#define OTA_SECTOR_SIZE      0x00001000UL   /* 4 KB */

/* ---------- 试运行参数 ---------- */
#define OTA_TEST_BOOT_COUNT  3U             /* 允许试运行次数，递减到 0 回滚 */

#endif /* OTA_COMMON_H */
