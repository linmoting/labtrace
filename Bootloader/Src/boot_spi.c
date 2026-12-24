/**
 * @file boot_spi.c
 * @brief bootloader 寄存器版 SPI2 + W25Q64 驱动（读 + 扇区擦除 + 页编程）。
 * @details 直接操作寄存器，不依赖 HAL。通信参数与 APP 的 MX_SPI2_Init 一致：
 *          模式0(CPOL=0,CPHA=0)、PCLK1/64、MSB first、8位。
 */
#include "boot_spi.h"
#include "stm32f1xx.h"

#define W25Q_CMD_READ_JEDEC  0x9FU
#define W25Q_CMD_READ_DATA   0x03U
#define W25Q_CMD_WRITE_EN    0x06U   /* 写使能：每次擦/写前必须发 */
#define W25Q_CMD_SECTOR_ERASE 0x20U  /* 扇区擦除 4KB */
#define W25Q_CMD_PAGE_PROG   0x02U   /* 页编程 ≤256B */
#define W25Q_CMD_READ_SR     0x05U   /* 读状态寄存器，bit0=WIP 忙标志 */
#define W25Q_CMD_ENABLE_RESET 0x66U
#define W25Q_CMD_RESET_DEVICE 0x99U
#define W25Q_CMD_RELEASE_PD  0xABU

/* 片选：PB12 低有效 */
#define CS_LOW()   (GPIOB->BRR  = (1UL << 12U))
#define CS_HIGH()  (GPIOB->BSRR = (1UL << 12U))

static uint8_t Spi_TransferByte(uint8_t tx);

/** 粗略毫秒延时：bootloader 不链接 HAL，用空循环代替（只用于复位/退出掉电的等待）。 */
static void BootSpi_DelayMs(uint32_t ms)
{
    volatile uint32_t i;
    while (ms-- > 0U)
    {
        for (i = 0U; i < 18000U; ++i) { }
    }
}

/** 发送单字节命令（不读返回），用于复位类命令。 */
static void BootSpi_SendCommand(uint8_t cmd)
{
    CS_LOW();
    (void)Spi_TransferByte(cmd);
    CS_HIGH();
}

/** 软件复位：把芯片从任意异常状态拉回默认 SPI 模式。
 *  与 APP 侧同理：MCU 复位瞬间 CS/SCK 悬空可能把 W25Q64 带进掉电/连续读态，
 *  之后命令全不响应；必须先 0x66+0x99 复位，再 0xAB 退出掉电。 */
static void BootSpi_SoftReset(void)
{
    BootSpi_SendCommand(W25Q_CMD_ENABLE_RESET);
    BootSpi_SendCommand(W25Q_CMD_RESET_DEVICE);
    BootSpi_DelayMs(5U);
    BootSpi_SendCommand(W25Q_CMD_RELEASE_PD);
    BootSpi_DelayMs(5U);
}

/** 交换一字节：写 DR 触发时钟，等 RXNE 后读回。 */
static uint8_t Spi_TransferByte(uint8_t tx)
{
    uint32_t timeout = 0xFFFFFUL;
    while ((SPI2->SR & SPI_SR_TXE) == 0U) { if (--timeout == 0U) return 0U; }
    SPI2->DR = tx;
    timeout = 0xFFFFFUL;
    while ((SPI2->SR & SPI_SR_RXNE) == 0U) { if (--timeout == 0U) return 0U; }
    return (uint8_t)SPI2->DR;
}

void BootSpi_Init(void)
{
    /* 开时钟：AFIO + GPIOB + SPI2（APB1） */
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;

    /* PB12 推挽输出(CS)，PB13 SCK 复用推挽，PB14 上拉输入，PB15 MOSI 复用推挽 */
    GPIOB->CRH &= ~((0xFUL << 16U) | (0xFUL << 20U) | (0xFUL << 24U) | (0xFUL << 28U));
    GPIOB->CRH |=  (0x3UL << 16U) |                 /* PB12 CNF=00 MODE=11 推挽50MHz */
                   (0xBUL << 20U) |                 /* PB13 CNF=10 MODE=11 复用推挽 */
                   (0x8UL << 24U) |                 /* PB14 CNF=10 MODE=00 上拉/下拉输入 */
                   (0xBUL << 28U);                  /* PB15 CNF=10 MODE=11 复用推挽 */
    GPIOB->BSRR = (1UL << 14U);                     /* PB14 ODR=1 -> 上拉，空闲不吸噪声 */
    CS_HIGH();

    /* SPI2: 模式0，/64，8位，MSB first，软件片选，主机 */
    SPI2->CR1 = (0x5UL << 3U) |        /* BR=101 -> PCLK/64 */
                SPI_CR1_MSTR |         /* 主机 */
                SPI_CR1_SSM |          /* 软件从属管理 */
                SPI_CR1_SSI;           /* 内部片选高 */
    SPI2->CR1 |= SPI_CR1_SPE;          /* 使能 SPI */

    /* bootloader 每次进 OTA 都先软复位 W25Q64，避免芯片仍处于上次的异常态 */
    BootSpi_SoftReset();
}

uint8_t BootSpi_ReadJedecId(uint8_t *id)
{
    CS_LOW();
    (void)Spi_TransferByte(W25Q_CMD_READ_JEDEC);
    id[0] = Spi_TransferByte(0xFFU);
    id[1] = Spi_TransferByte(0xFFU);
    id[2] = Spi_TransferByte(0xFFU);
    CS_HIGH();
    /* W25Q64 厂商 EF，类型 40，容量 17 */
    return (id[0] == 0xEFU) ? 1U : 0U;
}

uint8_t BootSpi_Read(uint32_t address, uint8_t *data, uint16_t length)
{
    uint16_t i;

    CS_LOW();
    (void)Spi_TransferByte(W25Q_CMD_READ_DATA);
    (void)Spi_TransferByte((uint8_t)(address >> 16U));
    (void)Spi_TransferByte((uint8_t)(address >> 8U));
    (void)Spi_TransferByte((uint8_t)address);
    for (i = 0U; i < length; ++i)
    {
        data[i] = Spi_TransferByte(0xFFU);
    }
    CS_HIGH();
    return 1U;
}

/** 写使能：拉低 CS 发 0x06，擦/写前必须调用 */
static void Spi_WriteEnable(void)
{
    CS_LOW();
    (void)Spi_TransferByte(W25Q_CMD_WRITE_EN);
    CS_HIGH();
}

/** 等 W25Q64 内部擦写完成：读状态寄存器 bit0(WIP)，为 0 表示空闲 */
static uint8_t Spi_WaitReady(void)
{
    uint32_t timeout = 0xFFFFFUL;
    uint8_t sr;
    do
    {
        CS_LOW();
        (void)Spi_TransferByte(W25Q_CMD_READ_SR);
        sr = Spi_TransferByte(0xFFU);
        CS_HIGH();
        if (--timeout == 0U) return 0U;
    } while ((sr & 0x01U) != 0U);   /* WIP=1 仍在忙 */
    return 1U;
}

uint8_t BootSpi_EraseSector(uint32_t address)
{
    if (Spi_WaitReady() == 0U) return 0U;   /* 等上次操作完成 */
    Spi_WriteEnable();
    CS_LOW();
    (void)Spi_TransferByte(W25Q_CMD_SECTOR_ERASE);
    (void)Spi_TransferByte((uint8_t)(address >> 16U));
    (void)Spi_TransferByte((uint8_t)(address >> 8U));
    (void)Spi_TransferByte((uint8_t)address);
    CS_HIGH();
    return Spi_WaitReady();                 /* 擦除较慢，等到完成再返回 */
}

uint8_t BootSpi_PageProgram(uint32_t address, const uint8_t *data, uint16_t length)
{
    uint16_t i;

    if ((length == 0U) || (length > 256U)) return 0U;
    if (Spi_WaitReady() == 0U) return 0U;
    Spi_WriteEnable();
    CS_LOW();
    (void)Spi_TransferByte(W25Q_CMD_PAGE_PROG);
    (void)Spi_TransferByte((uint8_t)(address >> 16U));
    (void)Spi_TransferByte((uint8_t)(address >> 8U));
    (void)Spi_TransferByte((uint8_t)address);
    for (i = 0U; i < length; ++i)
    {
        (void)Spi_TransferByte(data[i]);
    }
    CS_HIGH();
    return Spi_WaitReady();
}
