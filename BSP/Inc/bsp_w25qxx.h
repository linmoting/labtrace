/**
 * @file bsp_w25qxx.h
 * @brief W25QXX 外部 Flash 驱动：SPI2（PB13 SCK / PB14 MISO / PB15 MOSI / PB12 CS）。
 * @details 仅 3.3V 供电；离线缓存与分区逻辑在 app_storage.c。
 */
#ifndef BSP_W25QXX_H
#define BSP_W25QXX_H

#include <stdint.h>

/** 释放片选并等待芯片稳定。 */
void W25QXX_Init(void);

/** 读取 JEDEC ID，例如 W25Q64 通常返回 EF 40 17。 */
uint8_t W25QXX_ReadJedecId(uint8_t *manufacturer,
                           uint8_t *memoryType,
                           uint8_t *capacity);

/** 读取任意长度的数据。 */
uint8_t W25QXX_Read(uint32_t address, uint8_t *data, uint16_t length);

/** 写入一页内的数据，不能超过 256 字节或跨越页边界。 */
uint8_t W25QXX_PageProgram(uint32_t address,
                           const uint8_t *data,
                           uint16_t length);

/** 擦除 address 所在的 4 KB 扇区。 */
uint8_t W25QXX_EraseSector(uint32_t address);

#endif /* BSP_W25QXX_H */
