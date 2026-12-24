/**
 * @file bsp_w25qxx.c
 * @brief W25QXX 外部 Flash 驱动：SPI2 寄存器级命令封装。
 * @details 写/擦前先等忙并发写使能 0x06；页写不跨 256 B，擦除按 4 KB 扇区对齐；
 *          每步带超时。不含分区与掉电恢复（在 app_storage.c）。
 */
#include "bsp_w25qxx.h"
#include "main.h"
#include "spi.h"
#include "app_tasks.h"

#define W25QXX_CMD_WRITE_ENABLE  0x06U
#define W25QXX_CMD_READ_STATUS_1 0x05U
#define W25QXX_CMD_PAGE_PROGRAM  0x02U
#define W25QXX_CMD_SECTOR_ERASE  0x20U
#define W25QXX_CMD_READ_DATA     0x03U
#define W25QXX_CMD_JEDEC_ID      0x9FU
#define W25QXX_CMD_ENABLE_RESET  0x66U
#define W25QXX_CMD_RESET_DEVICE  0x99U
#define W25QXX_CMD_RELEASE_PD    0xABU
#define W25QXX_STATUS_BUSY       0x01U
#define W25QXX_DUMMY_BYTE        0xFFU
#define W25QXX_PAGE_SIZE         256U
#define W25QXX_SPI_TIMEOUT_MS    100U

/** 片选拉低（低有效）。 */
static void W25QXX_Select(void)
{
    HAL_GPIO_WritePin(W25Q_CS_GPIO_Port, W25Q_CS_Pin, GPIO_PIN_RESET);
}

/** 片选拉高结束一帧，并触发芯片内部编程/擦除时序。 */
static void W25QXX_Deselect(void)
{
    HAL_GPIO_WritePin(W25Q_CS_GPIO_Port, W25Q_CS_Pin, GPIO_PIN_SET);
}

/** 交换 1 字节，超时返回 0。 */
static uint8_t W25QXX_Transfer(uint8_t transmit, uint8_t *receive)
{
    return (HAL_SPI_TransmitReceive(&hspi2, &transmit, receive, 1U,
                                    W25QXX_SPI_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
}

/** 发送 24 位地址（高字节在前）。 */
static uint8_t W25QXX_SendAddress(uint32_t address)
{
    uint8_t command[3];

    command[0] = (uint8_t)(address >> 16U);
    command[1] = (uint8_t)(address >> 8U);
    command[2] = (uint8_t)address;
    return (HAL_SPI_Transmit(&hspi2, command, sizeof(command),W25QXX_SPI_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
}

/** 写使能 0x06，写/擦前必须先发。 */
static uint8_t W25QXX_WriteEnable(void)
{
    uint8_t command = W25QXX_CMD_WRITE_ENABLE;

    W25QXX_Select();
    if (HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK)
    {
        W25QXX_Deselect();
        return 0U;
    }
    W25QXX_Deselect();
    return 1U;
}

/** 轮询 BUSY 直到空闲或超时。 */
static uint8_t W25QXX_WaitWhileBusy(uint32_t timeoutMs)
{
    uint8_t command = W25QXX_CMD_READ_STATUS_1;
    uint8_t status;
    uint32_t start = HAL_GetTick();

    W25QXX_Select();
    if (HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK)
    {
        W25QXX_Deselect();
        return 0U;
    }

    do
    {
        if (W25QXX_Transfer(W25QXX_DUMMY_BYTE, &status) == 0U)
        {
            W25QXX_Deselect();
            return 0U;
        }
        if ((status & W25QXX_STATUS_BUSY) == 0U)
        {
            W25QXX_Deselect();
            return 1U;
        }
    } while ((HAL_GetTick() - start) < timeoutMs);

    W25QXX_Deselect();
    return 0U;
}

/** 发送单字节命令（不读返回），用于复位类命令。 */
static void W25QXX_SendCommand(uint8_t command)
{
    W25QXX_Select();
    (void)HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS);
    W25QXX_Deselect();
}

/** 软件复位：把芯片从任意异常状态拉回默认 SPI 模式。
 *  MCU 复位瞬间 CS/SCK 悬空时，芯片可能被带进掉电/连续读等非默认状态，
 *  之后所有命令都不响应，必须靠 0x66+0x99 复位 + 0xAB 退出掉电。 */
static void W25QXX_SoftReset(void)
{
    W25QXX_SendCommand(W25QXX_CMD_ENABLE_RESET);
    W25QXX_SendCommand(W25QXX_CMD_RESET_DEVICE);
    HAL_Delay(5U);
    W25QXX_SendCommand(W25QXX_CMD_RELEASE_PD);
    HAL_Delay(5U);
}

/** 片选释放为高并留出芯片上电/稳定时间，然后软复位到默认状态。 */
void W25QXX_Init(void)
{
    W25QXX_Deselect();
    HAL_Delay(10U);
    W25QXX_SoftReset();
}

/** 读 3 字节 JEDEC ID（厂商/类型/容量），W25Q64 为 EF 40 17。 */
uint8_t W25QXX_ReadJedecId(uint8_t *manufacturer,
                           uint8_t *memoryType,
                           uint8_t *capacity)
{
    uint8_t command = W25QXX_CMD_JEDEC_ID;
    uint8_t values[3];
    uint8_t attempt;

    if ((manufacturer == NULL) || (memoryType == NULL) || (capacity == NULL))
    {
        return 0U;
    }

    for (attempt = 0U; attempt < 3U; ++attempt)
    {
        W25QXX_Select();
        if ((HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK) ||
            (HAL_SPI_Receive(&hspi2, values, sizeof(values), W25QXX_SPI_TIMEOUT_MS) != HAL_OK))
        {
            W25QXX_Deselect();
            return 0U;
        }
        W25QXX_Deselect();

        if ((values[0] == 0xEFU) && (values[1] == 0x40U))
        {
            break;                       /* 合法 W25Q64 ID，结束重试 */
        }
        W25QXX_SoftReset();              /* 芯片可能仍在异常态，复位后再试 */
    }

    *manufacturer = values[0];
    *memoryType = values[1];
    *capacity = values[2];
    return 1U;
}

/** 从任意地址连续读数据，可跨页、可跨扇区。 */
uint8_t W25QXX_Read(uint32_t address, uint8_t *data, uint16_t length)
{
    uint8_t command = W25QXX_CMD_READ_DATA;

    if ((data == NULL) || (length == 0U))
    {
        return 0U;
    }

    W25QXX_Select();
    if ((HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK) ||
        (W25QXX_SendAddress(address) == 0U) ||
        (HAL_SPI_Receive(&hspi2, data, length, W25QXX_SPI_TIMEOUT_MS) != HAL_OK))
    {
        W25QXX_Deselect();
        return 0U;
    }
    W25QXX_Deselect();
    return 1U;
}

/** 页写：不跨 256 B 页边界，写后等编程完成。 */
uint8_t W25QXX_PageProgram(uint32_t address,const uint8_t *data,uint16_t length)
{
    uint8_t command = W25QXX_CMD_PAGE_PROGRAM;

    if ((data == NULL) || (length == 0U) || (length > W25QXX_PAGE_SIZE) ||
        (((address & (W25QXX_PAGE_SIZE - 1U)) + length) > W25QXX_PAGE_SIZE))
    {
        return 0U;
    }
    if ((W25QXX_WaitWhileBusy(1000U) == 0U) ||
        (W25QXX_WriteEnable() == 0U))
    {
        return 0U;
    }

    W25QXX_Select();
    if ((HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK) ||
        (W25QXX_SendAddress(address) == 0U) ||
        (HAL_SPI_Transmit(&hspi2, (uint8_t *)data, length,
                          W25QXX_SPI_TIMEOUT_MS) != HAL_OK))
    {
        W25QXX_Deselect();
        return 0U;
    }
    W25QXX_Deselect();
    return W25QXX_WaitWhileBusy(1000U);
}

/** 擦除 4 KB 扇区，擦后全 0xFF。 */
uint8_t W25QXX_EraseSector(uint32_t address)
{
    uint8_t command = W25QXX_CMD_SECTOR_ERASE;

    if ((W25QXX_WaitWhileBusy(1000U) == 0U) ||(W25QXX_WriteEnable() == 0U))
    {
        return 0U;
    }

    W25QXX_Select();
    if ((HAL_SPI_Transmit(&hspi2, &command, 1U, W25QXX_SPI_TIMEOUT_MS) != HAL_OK) ||
        (W25QXX_SendAddress(address & 0xFFF000UL) == 0U))
    {
        W25QXX_Deselect();
        return 0U;
    }
    W25QXX_Deselect();
    return W25QXX_WaitWhileBusy(3000U);
}

