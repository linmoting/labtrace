/**
 * @file boot_ota.h
 * @brief bootloader 侧 OTA：读标志、校验、备份、搬移、回滚。
 */
#ifndef BOOT_OTA_H
#define BOOT_OTA_H

#include <stdint.h>

/** 打印调试钩子：由 boot_main.c 实现（串口输出） */
extern void Boot_Print(const char *text);

/** 喂狗钩子：由 boot_main.c 实现（寄存器喂 IWDG） */
extern void Boot_FeedDog(void);

/**
 * 处理 OTA 搬移流程。
 * 返回值：1 = 可以跳 APP（片内已经是有效固件），0 = 无法跳转（halt）。
 */
uint8_t BootOta_Process(void);

#endif /* BOOT_OTA_H */
