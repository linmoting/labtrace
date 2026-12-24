/**
 * @file boot_spi.h
 * @brief bootloader 寄存器版 SPI2 + W25Q64 驱动（不链接 HAL）。
 * @details PB12=CS, PB13=SCK, PB14=MISO, PB15=MOSI；模式0，PCLK/64。
 *          读用于搬移固件，写用于备份旧固件（回滚所需）。
 */
#ifndef BOOT_SPI_H
#define BOOT_SPI_H

#include <stdint.h>

/** 初始化 SPI2 与 GPIO（72MHz 下 PCLK1=36MHz，/64 ≈ 562kHz） */
void BootSpi_Init(void);

/** 读取 JEDEC ID：成功返回 1，id[0..2] 为厂商/类型/容量 */
uint8_t BootSpi_ReadJedecId(uint8_t *id);

/** 从 W25Q64 读取 length 字节到 data，address 为 24 位字节地址 */
uint8_t BootSpi_Read(uint32_t address, uint8_t *data, uint16_t length);

/** 扇区擦除（4KB），address 必须 4KB 对齐。成功返回 1 */
uint8_t BootSpi_EraseSector(uint32_t address);

/** 页编程（≤256B），address 必须 256B 对齐，数据不得跨页。成功返回 1 */
uint8_t BootSpi_PageProgram(uint32_t address, const uint8_t *data, uint16_t length);

#endif /* BOOT_SPI_H */
