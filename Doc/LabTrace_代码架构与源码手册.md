# LabTrace · 代码架构与源码手册

生成时间：2026-12-24 10:48  ·  STM32F103 + ESP8266(ESP-AT) + W25Q64 + FreeRTOS + MQTT OTA


## 一、系统架构与文件放置

### 1.1 分层架构
```
[PC Python ota_send.py]
        | MQTT (command / status, QoS1)
        v
[ESP8266 ESP-AT] <--USART2(AT 串口)--> [STM32F103 APP @0x08002800]
                                             |  SPI2
                                             v
                                        [W25Q64 新固件区/备份区]
                                             ^
                                             |  SPI2(寄存器驱动)
[Bootloader @0x08000000] <--复位--> 片内 Flash 标志页 @0x0800FC00
```

### 1.2 存储分区
| 区域 | 地址 | 大小 | 说明 |
|---|---|---|---|
| Bootloader | 0x08000000 | 10 KB (0x2800) | 寄存器版，不链 HAL/RTOS |
| APP | 0x08002800 | 53 KB (0xD400) | FreeRTOS 应用 |
| 标志页 | 0x0800FC00 | 1 KB | magic/state/size/crc/bootCount |
| W25Q64 新固件 | 0x00020000 | 56 KB / 14 扇区 | APP 写、Bootloader 读 |
| W25Q64 备份 | 0x0002E000 | 56 KB / 14 扇区 | 旧固件备份，供回滚 |

### 1.3 状态机
IDLE(0xFF) -> READY(0xA5) -> TESTING(0x5A, bootCount=3) -> CONFIRMED(0xC3)
TESTING 次数耗尽 -> 从备份区回滚旧固件 -> IDLE

### 1.4 目录层级（本手册按此顺序展开）
```
labtrace/
├── Bootloader/Src/        # 寄存器版 bootloader（boot_main / boot_ota / boot_spi / ota_common）
├── MDK-ARM_Bootloader/    # bootloader Keil 工程 + bootloader.sct
├── Core/Src/              # APP 源码（main / freertos / app_* / 外设初始化）
├── Core/Inc/              # APP 头文件 + ota_common.h + 配置头
├── BSP/Src/, BSP/Inc/     # 板级驱动（esp8266 / w25qxx / 各类传感器）
├── tools/ota_send.py      # PC 端 MQTT 下发脚本
├── Doc/                   # 分析文档与本手册
├── Drivers/               # ST HAL + CMSIS 官方库（第三方，未内嵌源码）
├── Middlewares/           # FreeRTOS 官方源码（第三方，未内嵌源码）
└── OTA_备份_*/            # 每步改动的备份 + 分析.md（见第三节）
```

## 二、源码目录


### 01 · Bootloader 工程 · 校验/备份/搬移/回滚/跳转


#### Bootloader/Src/boot_main.c  (121 行)

> Bootloader 入口：72MHz 时钟、USART1 打印、调用 BootOta_Process、校验栈顶后跳转 APP

```c
/**
 * @brief 最小 bootloader（阶段 1/2 骨架）：串口打印一条启动日志后跳转到 APP。
 *        寄存器实现，只依赖 CMSIS 设备头，不链接 HAL / FreeRTOS。
 *        本阶段只验证"跳得过去、APP 跑得起来"，不做固件搬移 / CRC / 回滚。
 */
#include "stm32f1xx.h"
#include "boot_spi.h"
#include "boot_ota.h"

/* APP 起始：bootloader 占前 10 KB（0x2800），APP 从 0x08002800 开始 */
#define APP_ADDR            0x08002800UL
#define APP_STACK_LIMIT     0x20005000UL   /* SRAM 20 KB 顶端，栈顶合法性上界 */

typedef void (*pFunction)(void);

/* ---------- 系统时钟配到 72 MHz（HSE 8 MHz × PLL9），与 APP 一致 ---------- */
static void Boot_Clock72MHz(void)
{
    uint32_t timeout;

    RCC->CR |= RCC_CR_HSEON;                       /* 开外部高速晶振 */
    timeout = 0xFFFFFUL;
    while (((RCC->CR & RCC_CR_HSERDY) == 0UL) && (timeout != 0UL)) { timeout--; }

    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;  /* 72 MHz 需 2 等待周期 */

    /* PLL = HSE × 9；AHB 不分频，APB1 二分频，APB2 不分频 */
    RCC->CFGR = RCC_CFGR_PLLMULL9 | RCC_CFGR_PPRE1_DIV2 |
                RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_HPRE_DIV1;
    RCC->CFGR |= RCC_CFGR_PLLSRC;                  /* F1 的 PLLSRC 是 CFGR bit16 */
    RCC->CR |= RCC_CR_PLLON;
    timeout = 0xFFFFFUL;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0UL) && (timeout != 0UL)) { timeout--; }

    RCC->CFGR &= ~(uint32_t)RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;                  /* SYSCLK 切到 PLL */
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }

    SystemCoreClock = 72000000UL;
}

/* ---------- USART1 轮询发送：PA9=TX / PA10=RX，115200 8N1 ---------- */
static void Boot_UartInit(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9 复用推挽 50 MHz（CNF=10,MODE=11 -> 0xB）；PA10 浮空输入（CNF=01,MODE=00 -> 0x4） */
    GPIOA->CRH &= ~((0xFUL << 4) | (0xFUL << 8));
    GPIOA->CRH |=  (0xBUL << 4) | (0x4UL << 8);

    USART1->BRR = 0x271UL;                         /* 72000000 /(16*115200) = 39.0625 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;     /* 使能 USART + 发送，不开中断 */
}

void Boot_Print(const char *text)
{
    while (*text != '\0')
    {
        while ((USART1->SR & USART_SR_TXE) == 0UL) { }   /* 等发送寄存器空 */
        USART1->DR = (uint16_t)(*text++);
    }
    while ((USART1->SR & USART_SR_TC) == 0UL) { }       /* 等最后一字节发完 */
}

/** 喂 IWDG：APP 启动过看门狗，复位后仍在跑，搬移期间必须持续喂。 */
void Boot_FeedDog(void)
{
    IWDG->KR = 0xAAAAUL;   /* IWDG 重载密钥 0xAAAA（0xAAA 是错的，喂狗无效） */
}

/* ---------- 跳转 APP：校验栈顶 -> 复原外设 -> 重定位向量表 -> 换栈 -> 跳复位向量 ---------- */
static void Boot_JumpToApp(void)
{
    uint32_t msp  = *(volatile uint32_t *)(APP_ADDR);       /* APP 头第 1 个 word：栈顶 */
    uint32_t vec  = *(volatile uint32_t *)(APP_ADDR + 4UL); /* 第 2 个 word：复位向量 */
    pFunction appReset;

    /* 栈顶必须落在 SRAM（0x20000000~0x20005000），否则 APP 区是空的/坏的，不跳 */
    if ((msp < 0x20000000UL) || (msp > APP_STACK_LIMIT))
    {
        Boot_Print("[BOOT] invalid APP stack, halt\r\n");
        for (;;) { }
    }

    __disable_irq();
    /* 不碰 SPI2 / GPIOB：no-pending 路径下 bootloader 从未初始化它们，
     * 跳转前若去复位 SPI2 反而会留下脏状态，导致 APP 的 HAL 读 W25Q64 出错。 */

    SysTick->CTRL = 0UL;                            /* 关 SysTick，跳过去后 APP 自己重配 */
    SysTick->VAL  = 0UL;
    NVIC->ICER[0] = 0xFFFFFFFFUL;                   /* 清掉 bootloader 期间可能使能的外设中断 */
    NVIC->ICER[1] = 0xFFFFFFFFUL;
    NVIC->ICPR[0] = 0xFFFFFFFFUL;
    NVIC->ICPR[1] = 0xFFFFFFFFUL;
    __enable_irq();                                 /* 交给 APP 时中断必须是开的 */

    SCB->VTOR = APP_ADDR;                           /* 向量表重定位（APP 自己也会设一次，双保险） */

    __set_MSP(msp);
    appReset = (pFunction)(vec | 1UL);              /* Cortex-M3 Thumb 位，最低位必须为 1 */
    appReset();                                     /* 跳过去，再也不返回 */
}

int main(void)
{
    /* SystemInit() 已由启动文件在 main 前调用（寄存器版 VECT=0，向量表在 0x08000000） */
    Boot_Clock72MHz();
    Boot_UartInit();
    Boot_Print("\r\n[BOOT] bootloader start, jump to APP @0x08002800\r\n");

    /* OTA：读片内标志页，无待升级任务直接跳 APP；有则校验/搬移/回滚 */
    if (BootOta_Process() == 0U)
    {
        Boot_Print("[BOOT] OTA process failed, halt\r\n");
        for (;;) { Boot_FeedDog(); }
    }

    Boot_JumpToApp();

    for (;;) { }                                    /* 正常不会到这里 */
}
```


#### Bootloader/Src/boot_ota.c  (355 行)

> OTA 状态机：标志页读写、CRC32 校验、旧固件备份、W25Q64→片内搬移、试运行与回滚

```c
/**
 * @file boot_ota.c
 * @brief bootloader OTA：读标志→校验→备份→擦片内→搬移→试运行管理→回滚。
 * @details 全部寄存器实现，不链接 HAL。片内 Flash 按页(1KB)擦、按字(32bit)写。
 *          搬移/备份每写一页喂一次狗，避免超过 IWDG 溢出窗口。
 */
#include "boot_ota.h"
#include "boot_spi.h"
#include "ota_common.h"
#include "stm32f1xx.h"

/* FLASH_KEY1/FLASH_KEY2 已在 stm32f103xb.h 定义，直接复用，不重复定义 */
#define IWDG_FEED           0xAAAAUL

/* ---------- 片内 Flash 底层（寄存器） ---------- */
static void Flash_Unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U)
    {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
}

static void Flash_Lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static uint8_t Flash_WaitBusy(void)
{
    uint32_t timeout = 0xFFFFFUL;
    while ((FLASH->SR & FLASH_SR_BSY) != 0U)
    {
        if (--timeout == 0U) return 0U;
    }
    return 1U;
}

/** 擦除一页（1KB），pageAddr 必须页对齐 */
static uint8_t Flash_ErasePage(uint32_t pageAddr)
{
    if (Flash_WaitBusy() == 0U) return 0U;
    Flash_Unlock();
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = pageAddr;
    FLASH->CR |= FLASH_CR_STRT;
    if (Flash_WaitBusy() == 0U) { FLASH->CR &= ~FLASH_CR_PER; Flash_Lock(); return 0U; }
    FLASH->CR &= ~FLASH_CR_PER;
    /* 校验该页确实被擦成全 0xFF */
    {
        uint32_t *p = (uint32_t *)pageAddr;
        uint32_t i;
        for (i = 0U; i < (1024U / 4U); ++i)
        {
            if (p[i] != 0xFFFFFFFFUL) { Flash_Lock(); return 0U; }
        }
    }
    Flash_Lock();
    return 1U;
}

/** STM32F1 的片内 Flash 只支持按半字(16bit)编程：整字写会触发总线错误。
 *  这里按 RM0008 的规定拆成两次半字写（与 HAL_FLASH_Program(WORD) 内部做法一致）。 */
static uint8_t Flash_ProgramHalfWord(uint32_t addr, uint16_t data)
{
    if (Flash_WaitBusy() == 0U) return 0U;
    Flash_Unlock();
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint16_t *)addr = data;
    if (Flash_WaitBusy() == 0U) { FLASH->CR &= ~FLASH_CR_PG; Flash_Lock(); return 0U; }
    FLASH->CR &= ~FLASH_CR_PG;
    Flash_Lock();
    return (*(volatile uint16_t *)addr == data) ? 1U : 0U;
}

/** 写一个字到片内 Flash（低半字在 addr，高半字在 addr+2） */
static uint8_t Flash_ProgramWord(uint32_t addr, uint32_t data)
{
    if (Flash_ProgramHalfWord(addr, (uint16_t)(data & 0xFFFFUL)) == 0U) return 0U;
    if (Flash_ProgramHalfWord(addr + 2UL, (uint16_t)(data >> 16U)) == 0U) return 0U;
    return 1U;
}

/* ---------- 标志页读写（固定偏移，跨工程一致） ---------- */
static uint8_t Flag_ReadState(void)
{
    return *(volatile uint8_t *)(OTA_FLAG_ADDR + OTA_OFF_STATE);
}

static uint32_t Flag_ReadWord(uint32_t offset)
{
    return *(volatile uint32_t *)(OTA_FLAG_ADDR + offset);
}

/** 改标志页的 state：先整页擦，再按偏移写回 magic/state/size/crc/count。 */
static uint8_t Flag_WriteState(uint8_t state, uint32_t bootCount)
{
    uint32_t magic = Flag_ReadWord(OTA_OFF_MAGIC);
    uint32_t size  = Flag_ReadWord(OTA_OFF_IMAGESIZE);
    uint32_t crc   = Flag_ReadWord(OTA_OFF_IMAGECRC);

    if (Flash_ErasePage(OTA_FLAG_ADDR) == 0U) return 0U;
    if (Flash_ProgramWord(OTA_FLAG_ADDR + OTA_OFF_MAGIC, magic) == 0U) return 0U;
    /* state 在偏移4，低字节；version 偏移6 保持 0 */
    if (Flash_ProgramWord(OTA_FLAG_ADDR + OTA_OFF_STATE, (uint32_t)state) == 0U) return 0U;
    if (Flash_ProgramWord(OTA_FLAG_ADDR + OTA_OFF_IMAGESIZE, size) == 0U) return 0U;
    if (Flash_ProgramWord(OTA_FLAG_ADDR + OTA_OFF_IMAGECRC, crc) == 0U) return 0U;
    if (Flash_ProgramWord(OTA_FLAG_ADDR + OTA_OFF_BOOTCOUNT, bootCount) == 0U) return 0U;
    return 1U;
}

/* ---------- 流式 CRC32（与 App_Crc32 同多项式） ---------- */
static uint32_t Fw_Crc32(uint32_t srcAddr, uint32_t length, uint8_t fromW25q)
{
    uint8_t buf[128];
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t offset = 0U;

    while (offset < length)
    {
        uint32_t chunk = (length - offset) > sizeof(buf) ? sizeof(buf) : (length - offset);
        uint32_t i;
        if (fromW25q != 0U)
        {
            if (BootSpi_Read(srcAddr + offset, buf, (uint16_t)chunk) == 0U) return 0U;
        }
        else
        {
            const uint8_t *p = (const uint8_t *)(srcAddr + offset);
            for (i = 0U; i < chunk; ++i) buf[i] = p[i];
        }
        for (i = 0U; i < chunk; ++i)
        {
            uint8_t bit;
            crc ^= buf[i];
            for (bit = 0U; bit < 8U; ++bit)
            {
                crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
            }
        }
        offset += chunk;
        Boot_FeedDog();
    }
    return ~crc;
}

/* ---------- W25Q64 → 片内 Flash 搬移 ---------- */
static uint8_t Fw_CopyW25QToChip(uint32_t srcAddr, uint32_t dstAddr, uint32_t length)
{
    uint8_t buf[128];
    uint32_t offset = 0U;
    uint32_t pageAddr;

    /* 先按 1KB 擦除片内目标区（53KB，向上取整） */
    Boot_Print("[OTA] erase APP area\r\n");
    for (pageAddr = dstAddr; pageAddr < (dstAddr + OTA_APP_SIZE); pageAddr += 1024U)
    {
        if (Flash_ErasePage(pageAddr) == 0U) { Boot_Print("\r\n[OTA] erase APP page FAIL\r\n"); return 0U; }
        Boot_Print(".");                    /* 诊断：每擦完一页的点，卡住时数点定位 */
        Boot_FeedDog();
    }
    Boot_Print("\r\n[OTA] APP erased\r\n");

    /* 按字写入：从 W25Q64 读 128 字节到缓冲，再逐 4 字节写片内 */
    while (offset < length)
    {
        uint32_t chunk = (length - offset) > sizeof(buf) ? sizeof(buf) : (length - offset);
        uint32_t i;
        if (BootSpi_Read(srcAddr + offset, buf, (uint16_t)chunk) == 0U)
        { Boot_Print("[OTA] read W25Q FAIL\r\n"); return 0U; }
        if (offset == 0U) Boot_Print("[OTA] first chunk read ok\r\n");   /* 诊断：W25Q 读通 */
        /* 补齐到 4 的倍数（尾部不足按 0xFF） */
        for (i = chunk; i < ((chunk + 3U) & ~3U); ++i) buf[i] = 0xFFU;
        for (i = 0U; i < chunk; i += 4U)
        {
            uint32_t word = ((uint32_t)buf[i]) |
                            ((uint32_t)buf[i + 1U] << 8U) |
                            ((uint32_t)buf[i + 2U] << 16U) |
                            ((uint32_t)buf[i + 3U] << 24U);
            if (Flash_ProgramWord(dstAddr + offset + i, word) == 0U)
            { Boot_Print("[OTA] program FAIL\r\n"); return 0U; }
        }
        offset += chunk;
        if ((offset % 4096U) == 0U) Boot_Print(".");   /* 诊断：每写 4KB 一个点 */
        Boot_FeedDog();
    }
    Boot_Print("\r\n[OTA] copy loop done\r\n");
    return 1U;
}

/* ---------- 片内 Flash → W25Q64 备份（旧固件整区搬移，供回滚用） ---------- */
/** 备份整个片内 APP 区到备份区。length 未用：旧固件大小未知，整区备份最稳妥。 */
static uint8_t Fw_BackupChipToW25Q(uint32_t length)
{
    uint8_t buf[256];
    uint32_t offset = 0U;
    uint32_t sectorAddr;

    (void)length;

    /* 先擦备份区 14 个扇区（56KB） */
    for (sectorAddr = OTA_BAK_FW_ADDR;
         sectorAddr < (OTA_BAK_FW_ADDR + OTA_FW_MAX_SIZE);
         sectorAddr += OTA_SECTOR_SIZE)
    {
        if (BootSpi_EraseSector(sectorAddr) == 0U)
        { Boot_Print("[OTA] backup erase FAIL\r\n"); return 0U; }
        Boot_FeedDog();
    }

    /* 片内 APP 区按 256B 读出 → 页编程写入备份区 */
    while (offset < OTA_APP_SIZE)
    {
        uint32_t i;
        const uint8_t *p = (const uint8_t *)(OTA_APP_ADDR + offset);
        for (i = 0U; i < 256U; ++i) buf[i] = p[i];
        if (BootSpi_PageProgram(OTA_BAK_FW_ADDR + offset, buf, 256U) == 0U)
        { Boot_Print("[OTA] backup program FAIL\r\n"); return 0U; }
        offset += 256U;
        Boot_FeedDog();
    }
    return 1U;
}

/** 检查备份区是否是有效固件：读头的 MSP，落在 SRAM 范围才算有效。 */
static uint8_t Fw_BackupIsValid(void)
{
    uint8_t head[8];
    uint32_t msp;

    if (BootSpi_Read(OTA_BAK_FW_ADDR, head, 8U) == 0U) return 0U;
    msp = (uint32_t)head[0] | ((uint32_t)head[1] << 8U) |
          ((uint32_t)head[2] << 16U) | ((uint32_t)head[3] << 24U);
    return ((msp >= 0x20000000UL) && (msp <= 0x20005000UL)) ? 1U : 0U;
}

/** 回滚：校验备份区有效 → 整区搬回片内 → 校验栈顶。成功返回 1。 */
static uint8_t Fw_RollbackFromBackup(void)
{
    uint32_t msp;

    if (Fw_BackupIsValid() == 0U)
    { Boot_Print("[OTA] backup invalid, can't rollback\r\n"); return 0U; }

    Boot_Print("[OTA] rollback: copy backup to chip...\r\n");
    if (Fw_CopyW25QToChip(OTA_BAK_FW_ADDR, OTA_APP_ADDR, OTA_APP_SIZE) == 0U)
    { Boot_Print("[OTA] rollback copy FAIL\r\n"); return 0U; }

    msp = *(volatile uint32_t *)(OTA_APP_ADDR);
    if ((msp < 0x20000000UL) || (msp > 0x20005000UL))
    { Boot_Print("[OTA] rollback stack invalid\r\n"); return 0U; }
    return 1U;
}

/* ---------- 主流程 ---------- */
uint8_t BootOta_Process(void)
{
    uint8_t state = Flag_ReadState();
    uint32_t magic = Flag_ReadWord(OTA_OFF_MAGIC);

    /* 无有效标志：直接跳 APP。此路径只读片内 Flash，不碰 SPI2，
     * 让 GPIOB/SPI2 保持复位态，APP 的 HAL 能从干净状态接手（JEDEC ID 才能读到 EF 40 17）。 */
    if ((magic != OTA_FLAG_MAGIC) || (state == OTA_STATE_IDLE))
    {
        Boot_Print("[OTA] no pending, jump APP\r\n");
        return 1U;
    }

    /* 走到这里才确实需要读 W25Q64（TESTING 回滚 / READY 搬移），此刻才初始化 SPI2 */
    BootSpi_Init();

    /* 试运行态：递减 bootCount，减到 0 则回滚 */
    if (state == OTA_STATE_TESTING)
    {
        uint32_t count = Flag_ReadWord(OTA_OFF_BOOTCOUNT);
        if (count > 1U)
        {
            (void)Flag_WriteState(OTA_STATE_TESTING, count - 1U);
            Boot_Print("[OTA] testing, retry left\r\n");
            return 1U;
        }
        /* 次数耗尽：从备份区搬回旧固件，成功后清标志正常启动 */
        Boot_Print("[OTA] rollback needed, restoring...\r\n");
        if (Fw_RollbackFromBackup() == 0U)
        {
            Boot_Print("[OTA] rollback FAIL, halt\r\n");
            return 0U;
        }
        /* 回滚成功：清标志为 IDLE，避免下次再回滚 */
        (void)Flag_WriteState(OTA_STATE_IDLE, 0U);
        Boot_Print("[OTA] rollback done, jump old APP\r\n");
        return 1U;
    }

    /* READY 态：校验 W25Q64 新固件 → 搬移到片内 → 置试运行 → 跳转 */
    if (state == OTA_STATE_READY)
    {
        uint32_t size  = Flag_ReadWord(OTA_OFF_IMAGESIZE);
        uint32_t crc   = Flag_ReadWord(OTA_OFF_IMAGECRC);
        uint32_t actual;

        if ((size == 0U) || (size > OTA_FW_MAX_SIZE))
        {
            Boot_Print("[OTA] bad size, jump APP\r\n");
            return 1U;
        }
        Boot_Print("[OTA] verify new firmware...\r\n");
        actual = Fw_Crc32(OTA_NEW_FW_ADDR, size, 1U);
        if (actual != crc)
        {
            Boot_Print("[OTA] CRC mismatch, abort\r\n");
            return 0U;
        }
        Boot_Print("[OTA] CRC ok, backup old...\r\n");
        /* 备份必须成功才擦 APP 区：否则旧固件丢失、回滚无据可依。
         * 但若片内 APP 区已是空白（上次搬移擦完就中断），备份区里那份才是唯一的旧固件，
         * 此时跳过备份，避免用全 0xFF 把备份冲掉。 */
        {
            uint32_t chipMsp = *(volatile uint32_t *)OTA_APP_ADDR;
            if ((chipMsp >= 0x20000000UL) && (chipMsp <= 0x20005000UL))
            {
                if (Fw_BackupChipToW25Q(size) == 0U)
                {
                    Boot_Print("[OTA] backup FAIL, abort\r\n");
                    return 0U;
                }
            }
            else
            {
                Boot_Print("[OTA] chip APP blank, keep existing backup\r\n");
            }
        }
        Boot_Print("[OTA] copy to chip...\r\n");
        if (Fw_CopyW25QToChip(OTA_NEW_FW_ADDR, OTA_APP_ADDR, size) == 0U)
        {
            Boot_Print("[OTA] copy FAIL\r\n");
            return 0U;
        }
        /* 搬移后再校验片内一致性 */
        actual = Fw_Crc32(OTA_APP_ADDR, size, 0U);
        if (actual != crc)
        {
            Boot_Print("[OTA] chip CRC mismatch\r\n");
            return 0U;
        }
        (void)Flag_WriteState(OTA_STATE_TESTING, OTA_TEST_BOOT_COUNT);
        Boot_Print("[OTA] flashed, testing boot\r\n");
        return 1U;
    }

    /* CONFIRMED / 其它：直接跳 */
    Boot_Print("[OTA] confirmed/other, jump APP\r\n");
    return 1U;
}
```


#### Bootloader/Src/boot_ota.h  (22 行)

> BootOta_Process 接口声明

```c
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
```


#### Bootloader/Src/boot_spi.c  (178 行)

> 寄存器版 SPI2 + W25Q64 驱动（读 / 扇区擦 / 页编程），不依赖 HAL

```c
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
```


#### Bootloader/Src/boot_spi.h  (27 行)

> BootSpi_* 接口声明

```c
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
```


#### Bootloader/Src/ota_common.h  (44 行)

> OTA 公共协议：分区地址、标志页偏移、状态编码（与 Core/Inc 下同名文件一致）

```c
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
```


#### Bootloader/Src/system_stm32f1xx.c  (406 行)

> Bootloader 启动时钟与 SystemInit（寄存器版，VECT=0）

```c
/**
  ******************************************************************************
  * @file    system_stm32f1xx.c
  * @author  MCD Application Team
  * @brief   CMSIS Cortex-M3 Device Peripheral Access Layer System Source File.
  * 
  * 1.  This file provides two functions and one global variable to be called from 
  *     user application:
  *      - SystemInit(): Setups the system clock (System clock source, PLL Multiplier
  *                      factors, AHB/APBx prescalers and Flash settings). 
  *                      This function is called at startup just after reset and 
  *                      before branch to main program. This call is made inside
  *                      the "startup_stm32f1xx_xx.s" file.
  *
  *      - SystemCoreClock variable: Contains the core clock (HCLK), it can be used
  *                                  by the user application to setup the SysTick 
  *                                  timer or configure other parameters.
  *                                     
  *      - SystemCoreClockUpdate(): Updates the variable SystemCoreClock and must
  *                                 be called whenever the core clock is changed
  *                                 during program execution.
  *
  * 2. After each device reset the HSI (8 MHz) is used as system clock source.
  *    Then SystemInit() function is called, in "startup_stm32f1xx_xx.s" file, to
  *    configure the system clock before to branch to main program.
  *
  * 4. The default value of HSE crystal is set to 8 MHz (or 25 MHz, depending on
  *    the product used), refer to "HSE_VALUE". 
  *    When HSE is used as system clock source, directly or through PLL, and you
  *    are using different crystal you have to adapt the HSE value to your own
  *    configuration.
  *        
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2017-2021 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/** @addtogroup CMSIS
  * @{
  */

/** @addtogroup stm32f1xx_system
  * @{
  */  
  
/** @addtogroup STM32F1xx_System_Private_Includes
  * @{
  */

#include "stm32f1xx.h"

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_TypesDefinitions
  * @{
  */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Defines
  * @{
  */

#if !defined  (HSE_VALUE) 
  #define HSE_VALUE               8000000U /*!< Default value of the External oscillator in Hz.
                                                This value can be provided and adapted by the user application. */
#endif /* HSE_VALUE */

#if !defined  (HSI_VALUE)
  #define HSI_VALUE               8000000U /*!< Default value of the Internal oscillator in Hz.
                                                This value can be provided and adapted by the user application. */
#endif /* HSI_VALUE */

/*!< Uncomment the following line if you need to use external SRAM  */ 
#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
/* #define DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/* Note: Following vector table addresses must be defined in line with linker
         configuration. */
/*!< Uncomment the following line if you need to relocate the vector table
     anywhere in Flash or Sram, else the vector table is kept at the automatic
     remap of boot address selected */
/* #define USER_VECT_TAB_ADDRESS */

#if defined(USER_VECT_TAB_ADDRESS)
/*!< Uncomment the following line if you need to relocate your vector Table
     in Sram else user remap will be done in Flash. */
/* #define VECT_TAB_SRAM */
#if defined(VECT_TAB_SRAM)
#define VECT_TAB_BASE_ADDRESS   SRAM_BASE       /*!< Vector Table base address field.
                                                     This value must be a multiple of 0x200. */
#define VECT_TAB_OFFSET         0x00000000U     /*!< Vector Table base offset field.
                                                     This value must be a multiple of 0x200. */
#else
#define VECT_TAB_BASE_ADDRESS   FLASH_BASE      /*!< Vector Table base address field.
                                                     This value must be a multiple of 0x200. */
#define VECT_TAB_OFFSET         0x00000000U     /*!< Vector Table base offset field.
                                                     This value must be a multiple of 0x200. */
#endif /* VECT_TAB_SRAM */
#endif /* USER_VECT_TAB_ADDRESS */

/******************************************************************************/

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Macros
  * @{
  */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Variables
  * @{
  */

  /* This variable is updated in three ways:
      1) by calling CMSIS function SystemCoreClockUpdate()
      2) by calling HAL API function HAL_RCC_GetHCLKFreq()
      3) each time HAL_RCC_ClockConfig() is called to configure the system clock frequency 
         Note: If you use this function to configure the system clock; then there
               is no need to call the 2 first functions listed above, since SystemCoreClock
               variable is updated automatically.
  */
uint32_t SystemCoreClock = 8000000;
const uint8_t AHBPrescTable[16U] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8U] =  {0, 0, 0, 0, 1, 2, 3, 4};

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_FunctionPrototypes
  * @{
  */

#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
#ifdef DATA_IN_ExtSRAM
  static void SystemInit_ExtMemCtl(void); 
#endif /* DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Functions
  * @{
  */

/**
  * @brief  Setup the microcontroller system
  *         Initialize the Embedded Flash Interface, the PLL and update the 
  *         SystemCoreClock variable.
  * @note   This function should be used only after reset.
  * @param  None
  * @retval None
  */
void SystemInit (void)
{
#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
  #ifdef DATA_IN_ExtSRAM
    SystemInit_ExtMemCtl(); 
  #endif /* DATA_IN_ExtSRAM */
#endif 

  /* Configure the Vector Table location -------------------------------------*/
#if defined(USER_VECT_TAB_ADDRESS)
  SCB->VTOR = VECT_TAB_BASE_ADDRESS | VECT_TAB_OFFSET; /* Vector Table Relocation in Internal SRAM. */
#endif /* USER_VECT_TAB_ADDRESS */
}

/**
  * @brief  Update SystemCoreClock variable according to Clock Register Values.
  *         The SystemCoreClock variable contains the core clock (HCLK), it can
  *         be used by the user application to setup the SysTick timer or configure
  *         other parameters.
  *           
  * @note   Each time the core clock (HCLK) changes, this function must be called
  *         to update SystemCoreClock variable value. Otherwise, any configuration
  *         based on this variable will be incorrect.         
  *     
  * @note   - The system frequency computed by this function is not the real 
  *           frequency in the chip. It is calculated based on the predefined 
  *           constant and the selected clock source:
  *             
  *           - If SYSCLK source is HSI, SystemCoreClock will contain the HSI_VALUE(*)
  *                                              
  *           - If SYSCLK source is HSE, SystemCoreClock will contain the HSE_VALUE(**)
  *                          
  *           - If SYSCLK source is PLL, SystemCoreClock will contain the HSE_VALUE(**) 
  *             or HSI_VALUE(*) multiplied by the PLL factors.
  *         
  *         (*) HSI_VALUE is a constant defined in stm32f1xx.h file (default value
  *             8 MHz) but the real value may vary depending on the variations
  *             in voltage and temperature.   
  *    
  *         (**) HSE_VALUE is a constant defined in stm32f1xx.h file (default value
  *              8 MHz or 25 MHz, depending on the product used), user has to ensure
  *              that HSE_VALUE is same as the real frequency of the crystal used.
  *              Otherwise, this function may have wrong result.
  *                
  *         - The result of this function could be not correct when using fractional
  *           value for HSE crystal.
  * @param  None
  * @retval None
  */
void SystemCoreClockUpdate (void)
{
  uint32_t tmp = 0U, pllmull = 0U, pllsource = 0U;

#if defined(STM32F105xC) || defined(STM32F107xC)
  uint32_t prediv1source = 0U, prediv1factor = 0U, prediv2factor = 0U, pll2mull = 0U;
#endif /* STM32F105xC */

#if defined(STM32F100xB) || defined(STM32F100xE)
  uint32_t prediv1factor = 0U;
#endif /* STM32F100xB or STM32F100xE */
    
  /* Get SYSCLK source -------------------------------------------------------*/
  tmp = RCC->CFGR & RCC_CFGR_SWS;
  
  switch (tmp)
  {
    case 0x00U:  /* HSI used as system clock */
      SystemCoreClock = HSI_VALUE;
      break;
    case 0x04U:  /* HSE used as system clock */
      SystemCoreClock = HSE_VALUE;
      break;
    case 0x08U:  /* PLL used as system clock */

      /* Get PLL clock source and multiplication factor ----------------------*/
      pllmull = RCC->CFGR & RCC_CFGR_PLLMULL;
      pllsource = RCC->CFGR & RCC_CFGR_PLLSRC;
      
#if !defined(STM32F105xC) && !defined(STM32F107xC)      
      pllmull = ( pllmull >> 18U) + 2U;
      
      if (pllsource == 0x00U)
      {
        /* HSI oscillator clock divided by 2 selected as PLL clock entry */
        SystemCoreClock = (HSI_VALUE >> 1U) * pllmull;
      }
      else
      {
 #if defined(STM32F100xB) || defined(STM32F100xE)
       prediv1factor = (RCC->CFGR2 & RCC_CFGR2_PREDIV1) + 1U;
       /* HSE oscillator clock selected as PREDIV1 clock entry */
       SystemCoreClock = (HSE_VALUE / prediv1factor) * pllmull; 
 #else
        /* HSE selected as PLL clock entry */
        if ((RCC->CFGR & RCC_CFGR_PLLXTPRE) != (uint32_t)RESET)
        {/* HSE oscillator clock divided by 2 */
          SystemCoreClock = (HSE_VALUE >> 1U) * pllmull;
        }
        else
        {
          SystemCoreClock = HSE_VALUE * pllmull;
        }
 #endif
      }
#else
      pllmull = pllmull >> 18U;
      
      if (pllmull != 0x0DU)
      {
         pllmull += 2U;
      }
      else
      { /* PLL multiplication factor = PLL input clock * 6.5 */
        pllmull = 13U / 2U; 
      }
            
      if (pllsource == 0x00U)
      {
        /* HSI oscillator clock divided by 2 selected as PLL clock entry */
        SystemCoreClock = (HSI_VALUE >> 1U) * pllmull;
      }
      else
      {/* PREDIV1 selected as PLL clock entry */
        
        /* Get PREDIV1 clock source and division factor */
        prediv1source = RCC->CFGR2 & RCC_CFGR2_PREDIV1SRC;
        prediv1factor = (RCC->CFGR2 & RCC_CFGR2_PREDIV1) + 1U;
        
        if (prediv1source == 0U)
        { 
          /* HSE oscillator clock selected as PREDIV1 clock entry */
          SystemCoreClock = (HSE_VALUE / prediv1factor) * pllmull;          
        }
        else
        {/* PLL2 clock selected as PREDIV1 clock entry */
          
          /* Get PREDIV2 division factor and PLL2 multiplication factor */
          prediv2factor = ((RCC->CFGR2 & RCC_CFGR2_PREDIV2) >> 4U) + 1U;
          pll2mull = ((RCC->CFGR2 & RCC_CFGR2_PLL2MUL) >> 8U) + 2U; 
          SystemCoreClock = (((HSE_VALUE / prediv2factor) * pll2mull) / prediv1factor) * pllmull;                         
        }
      }
#endif /* STM32F105xC */ 
      break;

    default:
      SystemCoreClock = HSI_VALUE;
      break;
  }
  
  /* Compute HCLK clock frequency ----------------*/
  /* Get HCLK prescaler */
  tmp = AHBPrescTable[((RCC->CFGR & RCC_CFGR_HPRE) >> 4U)];
  /* HCLK clock frequency */
  SystemCoreClock >>= tmp;  
}

#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
/**
  * @brief  Setup the external memory controller. Called in startup_stm32f1xx.s 
  *          before jump to __main
  * @param  None
  * @retval None
  */ 
#ifdef DATA_IN_ExtSRAM
/**
  * @brief  Setup the external memory controller. 
  *         Called in startup_stm32f1xx_xx.s/.c before jump to main.
  *         This function configures the external SRAM mounted on STM3210E-EVAL
  *         board (STM32 High density devices). This SRAM will be used as program
  *         data memory (including heap and stack).
  * @param  None
  * @retval None
  */ 
void SystemInit_ExtMemCtl(void) 
{
  __IO uint32_t tmpreg;
  /*!< FSMC Bank1 NOR/SRAM3 is used for the STM3210E-EVAL, if another Bank is 
    required, then adjust the Register Addresses */

  /* Enable FSMC clock */
  RCC->AHBENR = 0x00000114U;

  /* Delay after an RCC peripheral clock enabling */
  tmpreg = READ_BIT(RCC->AHBENR, RCC_AHBENR_FSMCEN);
  
  /* Enable GPIOD, GPIOE, GPIOF and GPIOG clocks */
  RCC->APB2ENR = 0x000001E0U;
  
  /* Delay after an RCC peripheral clock enabling */
  tmpreg = READ_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPDEN);

  (void)(tmpreg);
  
/* ---------------  SRAM Data lines, NOE and NWE configuration ---------------*/
/*----------------  SRAM Address lines configuration -------------------------*/
/*----------------  NOE and NWE configuration --------------------------------*/  
/*----------------  NE3 configuration ----------------------------------------*/
/*----------------  NBL0, NBL1 configuration ---------------------------------*/
  
  GPIOD->CRL = 0x44BB44BBU;  
  GPIOD->CRH = 0xBBBBBBBBU;

  GPIOE->CRL = 0xB44444BBU;  
  GPIOE->CRH = 0xBBBBBBBBU;

  GPIOF->CRL = 0x44BBBBBBU;  
  GPIOF->CRH = 0xBBBB4444U;

  GPIOG->CRL = 0x44BBBBBBU;  
  GPIOG->CRH = 0x444B4B44U;
   
/*----------------  FSMC Configuration ---------------------------------------*/  
/*----------------  Enable FSMC Bank1_SRAM Bank ------------------------------*/
  
  FSMC_Bank1->BTCR[4U] = 0x00001091U;
  FSMC_Bank1->BTCR[5U] = 0x00110212U;
}
#endif /* DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/**
  * @}
  */

/**
  * @}
  */
  
/**
  * @}
  */
```


#### MDK-ARM_Bootloader/stm32_001/bootloader.sct  (15 行)

> Bootloader 分散加载：0x08000000 / 64KB

```text
; *************************************************************
; *** Scatter-Loading Description File generated by uVision ***
; *************************************************************

LR_IROM1 0x08000000 0x00010000  {    ; load region size_region
  ER_IROM1 0x08000000 0x00010000  {  ; load address = execution address
   *.o (RESET, +First)
   *(InRoot$$Sections)
   .ANY (+RO)
  }
  RW_IRAM1 0x20000000 0x00005000  {  ; RW data
   .ANY (+RW +ZI)
  }
}
```


### 02 · APP 入口 · 时钟/外设初始化/任务调度/中断


#### Core/Src/main.c  (223 行)

> APP 入口：外设初始化、App_Ota_ConfirmBoot、启动 FreeRTOS 调度器

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "app_ota.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  App_Ota_ConfirmBoot();   /* 试运行确认：标志为 TESTING 时改为 CONFIRMED */
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM3 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM3)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
```


#### Core/Src/freertos.c  (384 行)

> FreeRTOS 任务与队列/互斥锁创建（含 SpiMutexHandle）

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : FreeRTOS object creation and task entry dispatch.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_types.h"
#include "app_tasks.h"
#include "app_esp8266.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for ESP8266Task */
osThreadId_t ESP8266TaskHandle;
const osThreadAttr_t ESP8266Task_attributes = {
  .name = "ESP8266Task",
  .stack_size = 448 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RfidTask */
osThreadId_t RfidTaskHandle;
const osThreadAttr_t RfidTask_attributes = {
  .name = "RfidTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for TraceTask */
osThreadId_t TraceTaskHandle;
const osThreadAttr_t TraceTask_attributes = {
  .name = "TraceTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for StorageTask */
osThreadId_t StorageTaskHandle;
const osThreadAttr_t StorageTask_attributes = {
  .name = "StorageTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for HealthTask */
osThreadId_t HealthTaskHandle;
const osThreadAttr_t HealthTask_attributes = {
  .name = "HealthTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) 40,   /* osPriorityHigh，高于其余任务 */
};
/* Definitions for RfidEventQueue */
osMessageQueueId_t RfidEventQueueHandle;
const osMessageQueueAttr_t RfidEventQueue_attributes = {
  .name = "RfidEventQueue"
};
/* Definitions for SensorDataQueue */
osMessageQueueId_t SensorDataQueueHandle;
const osMessageQueueAttr_t SensorDataQueue_attributes = {
  .name = "SensorDataQueue"
};
/* Definitions for StorageQueue */
osMessageQueueId_t StorageQueueHandle;
const osMessageQueueAttr_t StorageQueue_attributes = {
  .name = "StorageQueue"
};
/* Definitions for MqttPublishQueue */
osMessageQueueId_t MqttPublishQueueHandle;
const osMessageQueueAttr_t MqttPublishQueue_attributes = {
  .name = "MqttPublishQueue"
};
/* Definitions for DeviceCommandQueue */
osMessageQueueId_t DeviceCommandQueueHandle;
const osMessageQueueAttr_t DeviceCommandQueue_attributes = {
  .name = "DeviceCommandQueue"
};
/* Definitions for StorageCommandQueue */
osMessageQueueId_t StorageCommandQueueHandle;
const osMessageQueueAttr_t StorageCommandQueue_attributes = {
  .name = "StorageCommandQueue"
};
/* Definitions for SpiMutex */
osMutexId_t SpiMutexHandle;
const osMutexAttr_t SpiMutex_attributes = {
  .name = "SpiMutex"
};
/* Definitions for SensorReadySem */
osSemaphoreId_t SensorReadySemHandle;
const osSemaphoreAttr_t SensorReadySem_attributes = {
  .name = "SensorReadySem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void App_BootPrint(const char *text);
static void App_ReportThreadCreation(void);
/* USER CODE END FunctionPrototypes */

void StartESP8266Task(void *argument);
void StartSensorTask(void *argument);
void StartRfidTask(void *argument);
void StartTraceTask(void *argument);
void StartStorageTask(void *argument);
void StartHealthTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of SpiMutex */
  SpiMutexHandle = osMutexNew(&SpiMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of SensorReadySem */
  SensorReadySemHandle = osSemaphoreNew(1, 0, &SensorReadySem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of RfidEventQueue */
  RfidEventQueueHandle = osMessageQueueNew (4, sizeof(RfidEvent_t), &RfidEventQueue_attributes);

  /* creation of SensorDataQueue */
  SensorDataQueueHandle = osMessageQueueNew (2, sizeof(SensorData_t), &SensorDataQueue_attributes);

  /* creation of StorageQueue */
  StorageQueueHandle = osMessageQueueNew (8, sizeof(StorageRecord_t), &StorageQueue_attributes);

  /* creation of MqttPublishQueue */
  MqttPublishQueueHandle = osMessageQueueNew (4, sizeof(StorageRecord_t), &MqttPublishQueue_attributes);

  /* creation of DeviceCommandQueue */
  DeviceCommandQueueHandle = osMessageQueueNew (4, sizeof(DeviceCommand_t), &DeviceCommandQueue_attributes);
  /* creation of StorageCommandQueue */
  StorageCommandQueueHandle = osMessageQueueNew (8, sizeof(StorageCommand_t), &StorageCommandQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ESP8266Task */
  ESP8266TaskHandle = osThreadNew(StartESP8266Task, NULL, &ESP8266Task_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of RfidTask */
  RfidTaskHandle = osThreadNew(StartRfidTask, NULL, &RfidTask_attributes);

  /* creation of TraceTask */
  TraceTaskHandle = osThreadNew(StartTraceTask, NULL, &TraceTask_attributes);

  /* creation of StorageTask */
  StorageTaskHandle = osThreadNew(StartStorageTask, NULL, &StorageTask_attributes);

  /* creation of HealthTask */
  HealthTaskHandle = osThreadNew(StartHealthTask, NULL, &HealthTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 堆不足时 osThreadNew 返回 NULL，创建结果必须检查 */
  App_ReportThreadCreation();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartESP8266Task */
/**
* @brief Function implementing the ESP8266Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartESP8266Task */
void StartESP8266Task(void *argument)
{
  /* USER CODE BEGIN StartESP8266Task */
  AppTask_RunEsp8266(argument);
  /* USER CODE END StartESP8266Task */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  AppTask_RunSensor(argument);
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartRfidTask */
/**
* @brief Function implementing the RfidTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRfidTask */
void StartRfidTask(void *argument)
{
  /* USER CODE BEGIN StartRfidTask */
  AppTask_RunRfid(argument);
  /* USER CODE END StartRfidTask */
}

/* USER CODE BEGIN Header_StartTraceTask */
/**
* @brief Function implementing the TraceTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTraceTask */
void StartTraceTask(void *argument)
{
  /* USER CODE BEGIN StartTraceTask */
  AppTask_RunTrace(argument);
  /* USER CODE END StartTraceTask */
}

/* USER CODE BEGIN Header_StartStorageTask */
/**
* @brief Function implementing the StorageTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartStorageTask */
void StartStorageTask(void *argument)
{
  /* USER CODE BEGIN StartStorageTask */
  AppTask_RunStorage(argument);
  /* USER CODE END StartStorageTask */
}

/* USER CODE BEGIN Header_StartHealthTask */
/**
* @brief Function implementing the HealthTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHealthTask */
void StartHealthTask(void *argument)
{
  /* USER CODE BEGIN StartHealthTask */
  AppTask_RunHealth(argument);
  /* USER CODE END StartHealthTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void App_BootPrint(const char *text)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 1000U);
}

/* 检查 6 个任务句柄是否创建成功，并打印剩余堆 */
static void App_ReportThreadCreation(void)
{
  const osThreadId_t handles[] =
  {
    ESP8266TaskHandle, SensorTaskHandle, RfidTaskHandle,
    TraceTaskHandle, StorageTaskHandle, HealthTaskHandle
  };
  const char *names[] =
  {
    "ESP8266Task", "SensorTask", "RfidTask", "TraceTask", "StorageTask", "HealthTask"
  };
  uint32_t index;
  uint32_t failed = 0U;
  char line[96];

  for (index = 0U; index < (sizeof(handles) / sizeof(handles[0])); ++index)
  {
    if (handles[index] == NULL)
    {
      ++failed;
      (void)snprintf(line, sizeof(line), "[SYS] Task create FAIL: %s\r\n", names[index]);
      App_BootPrint(line);
    }
  }

  (void)snprintf(line, sizeof(line),
                 "[SYS] FreeRTOS free heap: %lu B, tasks failed: %lu\r\n",
                 (unsigned long)xPortGetFreeHeapSize(), (unsigned long)failed);
  App_BootPrint(line);
}

/* 堆分配失败：打印后等待看门狗复位 */
void vApplicationMallocFailedHook(void)
{
  App_BootPrint("[FATAL] FreeRTOS malloc failed, increase configTOTAL_HEAP_SIZE\r\n");
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

/* 栈溢出：打印任务名后等待看门狗复位 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  App_BootPrint("[FATAL] Task stack overflow: ");
  App_BootPrint((pcTaskName != NULL) ? pcTaskName : "unknown");
  App_BootPrint("\r\n");
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

/* 内核断言：打印出错的文件与行号后停在原地 */
void vAssertCalled(const char *pcFile, unsigned long ulLine)
{
  char line[110];

  (void)snprintf(line, sizeof(line), "[ASSERT] %s:%lu\r\n",
                 (pcFile != NULL) ? pcFile : "?", ulLine);
  App_BootPrint(line);
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
/* USER CODE END Application */
```


#### Core/Src/stm32f1xx_it.c  (208 行)

> 中断服务程序入口

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f1xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim3;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M3 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Prefetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32F1xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f1xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles TIM3 global interrupt.
  */
void TIM3_IRQHandler(void)
{
  /* USER CODE BEGIN TIM3_IRQn 0 */

  /* USER CODE END TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */

  /* USER CODE END USART2_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Src/stm32f1xx_hal_msp.c  (88 行)

> HAL MSP 底层外设初始化回调

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         stm32f1xx_hal_msp.c
  * @brief        This file provides code for the MSP Initialization
  *               and de-Initialization codes.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN Define */

/* USER CODE END Define */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN Macro */

/* USER CODE END Macro */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External functions --------------------------------------------------------*/
/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */
/**
  * Initializes the Global MSP.
  */
void HAL_MspInit(void)
{

  /* USER CODE BEGIN MspInit 0 */

  /* USER CODE END MspInit 0 */

  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

  /* System interrupt init*/
  /* PendSV_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(PendSV_IRQn, 15, 0);

  /** NOJTAG: JTAG-DP Disabled and SW-DP Enabled
  */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  /* USER CODE BEGIN MspInit 1 */

  /* USER CODE END MspInit 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Src/stm32f1xx_hal_timebase_tim.c  (138 行)

> HAL 时基 TIM 配置

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_hal_timebase_tim.c
  * @brief   HAL time base based on the hardware TIM.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef        htim3;
/* Private function prototypes -----------------------------------------------*/
void TIM3_IRQHandler(void);
/* Private functions ---------------------------------------------------------*/

/**
  * @brief  This function configures the TIM3 as a time base source.
  *         The time source is configured  to have 1ms time base with a dedicated
  *         Tick interrupt priority.
  * @note   This function is called  automatically at the beginning of program after
  *         reset by HAL_Init() or at any time when clock is configured, by HAL_RCC_ClockConfig().
  * @param  TickPriority: Tick interrupt priority.
  * @retval HAL status
  */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  RCC_ClkInitTypeDef    clkconfig;
  uint32_t              uwTimclock, uwAPB1Prescaler = 0U;

  uint32_t              uwPrescalerValue = 0U;
  uint32_t              pFLatency;

  HAL_StatusTypeDef     status = HAL_OK;

  /* Enable TIM3 clock */
  __HAL_RCC_TIM3_CLK_ENABLE();

  /* Get clock configuration */
  HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);

  /* Get APB1 prescaler */
  uwAPB1Prescaler = clkconfig.APB1CLKDivider;
  /* Compute TIM3 clock */
  if (uwAPB1Prescaler == RCC_HCLK_DIV1)
  {
    uwTimclock = HAL_RCC_GetPCLK1Freq();
  }
  else
  {
    uwTimclock = 2UL * HAL_RCC_GetPCLK1Freq();
  }

  /* Compute the prescaler value to have TIM3 counter clock equal to 1MHz */
  uwPrescalerValue = (uint32_t) ((uwTimclock / 1000000U) - 1U);

  /* Initialize TIM3 */
  htim3.Instance = TIM3;

  /* Initialize TIMx peripheral as follow:
   * Period = [(TIM3CLK/1000) - 1]. to have a (1/1000) s time base.
   * Prescaler = (uwTimclock/1000000 - 1) to have a 1MHz counter clock.
   * ClockDivision = 0
   * Counter direction = Up
   */
  htim3.Init.Period = (1000000U / 1000U) - 1U;
  htim3.Init.Prescaler = uwPrescalerValue;
  htim3.Init.ClockDivision = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  status = HAL_TIM_Base_Init(&htim3);
  if (status == HAL_OK)
  {
    /* Start the TIM time Base generation in interrupt mode */
    status = HAL_TIM_Base_Start_IT(&htim3);
    if (status == HAL_OK)
    {
    /* Enable the TIM3 global Interrupt */
        HAL_NVIC_EnableIRQ(TIM3_IRQn);
      /* Configure the SysTick IRQ priority */
      if (TickPriority < (1UL << __NVIC_PRIO_BITS))
      {
        /* Configure the TIM IRQ priority */
        HAL_NVIC_SetPriority(TIM3_IRQn, TickPriority, 0U);
        uwTickPrio = TickPriority;
      }
      else
      {
        status = HAL_ERROR;
      }
    }
  }

 /* Return function status */
  return status;
}

/**
  * @brief  Suspend Tick increment.
  * @note   Disable the tick increment by disabling TIM3 update interrupt.
  * @param  None
  * @retval None
  */
void HAL_SuspendTick(void)
{
  /* Disable TIM3 update Interrupt */
  __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_UPDATE);
}

/**
  * @brief  Resume Tick increment.
  * @note   Enable the tick increment by Enabling TIM3 update interrupt.
  * @param  None
  * @retval None
  */
void HAL_ResumeTick(void)
{
  /* Enable TIM3 Update interrupt */
  __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
}
```


#### Core/Src/system_stm32f1xx.c  (405 行)

> APP 的 SystemInit（VTOR=0x08002800）

```c
/**
  ******************************************************************************
  * @file    system_stm32f1xx.c
  * @author  MCD Application Team
  * @brief   CMSIS Cortex-M3 Device Peripheral Access Layer System Source File.
  * 
  * 1.  This file provides two functions and one global variable to be called from 
  *     user application:
  *      - SystemInit(): Setups the system clock (System clock source, PLL Multiplier
  *                      factors, AHB/APBx prescalers and Flash settings). 
  *                      This function is called at startup just after reset and 
  *                      before branch to main program. This call is made inside
  *                      the "startup_stm32f1xx_xx.s" file.
  *
  *      - SystemCoreClock variable: Contains the core clock (HCLK), it can be used
  *                                  by the user application to setup the SysTick 
  *                                  timer or configure other parameters.
  *                                     
  *      - SystemCoreClockUpdate(): Updates the variable SystemCoreClock and must
  *                                 be called whenever the core clock is changed
  *                                 during program execution.
  *
  * 2. After each device reset the HSI (8 MHz) is used as system clock source.
  *    Then SystemInit() function is called, in "startup_stm32f1xx_xx.s" file, to
  *    configure the system clock before to branch to main program.
  *
  * 4. The default value of HSE crystal is set to 8 MHz (or 25 MHz, depending on
  *    the product used), refer to "HSE_VALUE". 
  *    When HSE is used as system clock source, directly or through PLL, and you
  *    are using different crystal you have to adapt the HSE value to your own
  *    configuration.
  *        
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2017-2021 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/** @addtogroup CMSIS
  * @{
  */

/** @addtogroup stm32f1xx_system
  * @{
  */  
  
/** @addtogroup STM32F1xx_System_Private_Includes
  * @{
  */

#include "stm32f1xx.h"

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_TypesDefinitions
  * @{
  */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Defines
  * @{
  */

#if !defined  (HSE_VALUE) 
  #define HSE_VALUE               8000000U /*!< Default value of the External oscillator in Hz.
                                                This value can be provided and adapted by the user application. */
#endif /* HSE_VALUE */

#if !defined  (HSI_VALUE)
  #define HSI_VALUE               8000000U /*!< Default value of the Internal oscillator in Hz.
                                                This value can be provided and adapted by the user application. */
#endif /* HSI_VALUE */

/*!< Uncomment the following line if you need to use external SRAM  */ 
#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
/* #define DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/* Note: Following vector table addresses must be defined in line with linker
         configuration. */
/*!< Uncomment the following line if you need to relocate the vector table
     anywhere in Flash or Sram, else the vector table is kept at the automatic
     remap of boot address selected */
#define USER_VECT_TAB_ADDRESS

#if defined(USER_VECT_TAB_ADDRESS)
/*!< Uncomment the following line if you need to relocate your vector Table
     in Sram else user remap will be done in Flash. */
/* #define VECT_TAB_SRAM */
#if defined(VECT_TAB_SRAM)
#define VECT_TAB_BASE_ADDRESS   SRAM_BASE       /*!< Vector Table base address field.
                                                     This value must be a multiple of 0x200. */
#define VECT_TAB_OFFSET         0x00000000U     /*!< Vector Table base offset field.
                                                     This value must be a multiple of 0x200. */
#else
#define VECT_TAB_BASE_ADDRESS   FLASH_BASE      /*!< Vector Table base address field.
                                                     This value must be a multiple of 0x200. */
#define VECT_TAB_OFFSET         0x00002800U     /*!< APP 后移到 0x08002800；OTA bootloader 占前 10 KB。 */
#endif /* VECT_TAB_SRAM */
#endif /* USER_VECT_TAB_ADDRESS */

/******************************************************************************/

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Macros
  * @{
  */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Variables
  * @{
  */

  /* This variable is updated in three ways:
      1) by calling CMSIS function SystemCoreClockUpdate()
      2) by calling HAL API function HAL_RCC_GetHCLKFreq()
      3) each time HAL_RCC_ClockConfig() is called to configure the system clock frequency 
         Note: If you use this function to configure the system clock; then there
               is no need to call the 2 first functions listed above, since SystemCoreClock
               variable is updated automatically.
  */
uint32_t SystemCoreClock = 8000000;
const uint8_t AHBPrescTable[16U] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8U] =  {0, 0, 0, 0, 1, 2, 3, 4};

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_FunctionPrototypes
  * @{
  */

#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
#ifdef DATA_IN_ExtSRAM
  static void SystemInit_ExtMemCtl(void); 
#endif /* DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/**
  * @}
  */

/** @addtogroup STM32F1xx_System_Private_Functions
  * @{
  */

/**
  * @brief  Setup the microcontroller system
  *         Initialize the Embedded Flash Interface, the PLL and update the 
  *         SystemCoreClock variable.
  * @note   This function should be used only after reset.
  * @param  None
  * @retval None
  */
void SystemInit (void)
{
#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
  #ifdef DATA_IN_ExtSRAM
    SystemInit_ExtMemCtl(); 
  #endif /* DATA_IN_ExtSRAM */
#endif 

  /* Configure the Vector Table location -------------------------------------*/
#if defined(USER_VECT_TAB_ADDRESS)
  SCB->VTOR = VECT_TAB_BASE_ADDRESS | VECT_TAB_OFFSET; /* Vector Table Relocation in Internal SRAM. */
#endif /* USER_VECT_TAB_ADDRESS */
}

/**
  * @brief  Update SystemCoreClock variable according to Clock Register Values.
  *         The SystemCoreClock variable contains the core clock (HCLK), it can
  *         be used by the user application to setup the SysTick timer or configure
  *         other parameters.
  *           
  * @note   Each time the core clock (HCLK) changes, this function must be called
  *         to update SystemCoreClock variable value. Otherwise, any configuration
  *         based on this variable will be incorrect.         
  *     
  * @note   - The system frequency computed by this function is not the real 
  *           frequency in the chip. It is calculated based on the predefined 
  *           constant and the selected clock source:
  *             
  *           - If SYSCLK source is HSI, SystemCoreClock will contain the HSI_VALUE(*)
  *                                              
  *           - If SYSCLK source is HSE, SystemCoreClock will contain the HSE_VALUE(**)
  *                          
  *           - If SYSCLK source is PLL, SystemCoreClock will contain the HSE_VALUE(**) 
  *             or HSI_VALUE(*) multiplied by the PLL factors.
  *         
  *         (*) HSI_VALUE is a constant defined in stm32f1xx.h file (default value
  *             8 MHz) but the real value may vary depending on the variations
  *             in voltage and temperature.   
  *    
  *         (**) HSE_VALUE is a constant defined in stm32f1xx.h file (default value
  *              8 MHz or 25 MHz, depending on the product used), user has to ensure
  *              that HSE_VALUE is same as the real frequency of the crystal used.
  *              Otherwise, this function may have wrong result.
  *                
  *         - The result of this function could be not correct when using fractional
  *           value for HSE crystal.
  * @param  None
  * @retval None
  */
void SystemCoreClockUpdate (void)
{
  uint32_t tmp = 0U, pllmull = 0U, pllsource = 0U;

#if defined(STM32F105xC) || defined(STM32F107xC)
  uint32_t prediv1source = 0U, prediv1factor = 0U, prediv2factor = 0U, pll2mull = 0U;
#endif /* STM32F105xC */

#if defined(STM32F100xB) || defined(STM32F100xE)
  uint32_t prediv1factor = 0U;
#endif /* STM32F100xB or STM32F100xE */
    
  /* Get SYSCLK source -------------------------------------------------------*/
  tmp = RCC->CFGR & RCC_CFGR_SWS;
  
  switch (tmp)
  {
    case 0x00U:  /* HSI used as system clock */
      SystemCoreClock = HSI_VALUE;
      break;
    case 0x04U:  /* HSE used as system clock */
      SystemCoreClock = HSE_VALUE;
      break;
    case 0x08U:  /* PLL used as system clock */

      /* Get PLL clock source and multiplication factor ----------------------*/
      pllmull = RCC->CFGR & RCC_CFGR_PLLMULL;
      pllsource = RCC->CFGR & RCC_CFGR_PLLSRC;
      
#if !defined(STM32F105xC) && !defined(STM32F107xC)      
      pllmull = ( pllmull >> 18U) + 2U;
      
      if (pllsource == 0x00U)
      {
        /* HSI oscillator clock divided by 2 selected as PLL clock entry */
        SystemCoreClock = (HSI_VALUE >> 1U) * pllmull;
      }
      else
      {
 #if defined(STM32F100xB) || defined(STM32F100xE)
       prediv1factor = (RCC->CFGR2 & RCC_CFGR2_PREDIV1) + 1U;
       /* HSE oscillator clock selected as PREDIV1 clock entry */
       SystemCoreClock = (HSE_VALUE / prediv1factor) * pllmull; 
 #else
        /* HSE selected as PLL clock entry */
        if ((RCC->CFGR & RCC_CFGR_PLLXTPRE) != (uint32_t)RESET)
        {/* HSE oscillator clock divided by 2 */
          SystemCoreClock = (HSE_VALUE >> 1U) * pllmull;
        }
        else
        {
          SystemCoreClock = HSE_VALUE * pllmull;
        }
 #endif
      }
#else
      pllmull = pllmull >> 18U;
      
      if (pllmull != 0x0DU)
      {
         pllmull += 2U;
      }
      else
      { /* PLL multiplication factor = PLL input clock * 6.5 */
        pllmull = 13U / 2U; 
      }
            
      if (pllsource == 0x00U)
      {
        /* HSI oscillator clock divided by 2 selected as PLL clock entry */
        SystemCoreClock = (HSI_VALUE >> 1U) * pllmull;
      }
      else
      {/* PREDIV1 selected as PLL clock entry */
        
        /* Get PREDIV1 clock source and division factor */
        prediv1source = RCC->CFGR2 & RCC_CFGR2_PREDIV1SRC;
        prediv1factor = (RCC->CFGR2 & RCC_CFGR2_PREDIV1) + 1U;
        
        if (prediv1source == 0U)
        { 
          /* HSE oscillator clock selected as PREDIV1 clock entry */
          SystemCoreClock = (HSE_VALUE / prediv1factor) * pllmull;          
        }
        else
        {/* PLL2 clock selected as PREDIV1 clock entry */
          
          /* Get PREDIV2 division factor and PLL2 multiplication factor */
          prediv2factor = ((RCC->CFGR2 & RCC_CFGR2_PREDIV2) >> 4U) + 1U;
          pll2mull = ((RCC->CFGR2 & RCC_CFGR2_PLL2MUL) >> 8U) + 2U; 
          SystemCoreClock = (((HSE_VALUE / prediv2factor) * pll2mull) / prediv1factor) * pllmull;                         
        }
      }
#endif /* STM32F105xC */ 
      break;

    default:
      SystemCoreClock = HSI_VALUE;
      break;
  }
  
  /* Compute HCLK clock frequency ----------------*/
  /* Get HCLK prescaler */
  tmp = AHBPrescTable[((RCC->CFGR & RCC_CFGR_HPRE) >> 4U)];
  /* HCLK clock frequency */
  SystemCoreClock >>= tmp;  
}

#if defined(STM32F100xE) || defined(STM32F101xE) || defined(STM32F101xG) || defined(STM32F103xE) || defined(STM32F103xG)
/**
  * @brief  Setup the external memory controller. Called in startup_stm32f1xx.s 
  *          before jump to __main
  * @param  None
  * @retval None
  */ 
#ifdef DATA_IN_ExtSRAM
/**
  * @brief  Setup the external memory controller. 
  *         Called in startup_stm32f1xx_xx.s/.c before jump to main.
  *         This function configures the external SRAM mounted on STM3210E-EVAL
  *         board (STM32 High density devices). This SRAM will be used as program
  *         data memory (including heap and stack).
  * @param  None
  * @retval None
  */ 
void SystemInit_ExtMemCtl(void) 
{
  __IO uint32_t tmpreg;
  /*!< FSMC Bank1 NOR/SRAM3 is used for the STM3210E-EVAL, if another Bank is 
    required, then adjust the Register Addresses */

  /* Enable FSMC clock */
  RCC->AHBENR = 0x00000114U;

  /* Delay after an RCC peripheral clock enabling */
  tmpreg = READ_BIT(RCC->AHBENR, RCC_AHBENR_FSMCEN);
  
  /* Enable GPIOD, GPIOE, GPIOF and GPIOG clocks */
  RCC->APB2ENR = 0x000001E0U;
  
  /* Delay after an RCC peripheral clock enabling */
  tmpreg = READ_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPDEN);

  (void)(tmpreg);
  
/* ---------------  SRAM Data lines, NOE and NWE configuration ---------------*/
/*----------------  SRAM Address lines configuration -------------------------*/
/*----------------  NOE and NWE configuration --------------------------------*/  
/*----------------  NE3 configuration ----------------------------------------*/
/*----------------  NBL0, NBL1 configuration ---------------------------------*/
  
  GPIOD->CRL = 0x44BB44BBU;  
  GPIOD->CRH = 0xBBBBBBBBU;

  GPIOE->CRL = 0xB44444BBU;  
  GPIOE->CRH = 0xBBBBBBBBU;

  GPIOF->CRL = 0x44BBBBBBU;  
  GPIOF->CRH = 0xBBBB4444U;

  GPIOG->CRL = 0x44BBBBBBU;  
  GPIOG->CRH = 0x444B4B44U;
   
/*----------------  FSMC Configuration ---------------------------------------*/  
/*----------------  Enable FSMC Bank1_SRAM Bank ------------------------------*/
  
  FSMC_Bank1->BTCR[4U] = 0x00001091U;
  FSMC_Bank1->BTCR[5U] = 0x00110212U;
}
#endif /* DATA_IN_ExtSRAM */
#endif /* STM32F100xE || STM32F101xE || STM32F101xG || STM32F103xE || STM32F103xG */

/**
  * @}
  */

/**
  * @}
  */
  
/**
  * @}
  */
```


#### Core/Src/gpio.c  (108 行)

> GPIO 初始化

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, RC522_CS_Pin|RC522_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, HX711_SCK_Pin|HCSR04_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, W25Q_CS_Pin|ESP8266_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED_STATUS_Pin|BUZZER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : DHT11_DATA_Pin */
  GPIO_InitStruct.Pin = DHT11_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RC522_CS_Pin */
  GPIO_InitStruct.Pin = RC522_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(RC522_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : HX711_DT_Pin HCSR04_ECHO_Pin */
  GPIO_InitStruct.Pin = HX711_DT_Pin|HCSR04_ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : HX711_SCK_Pin ESP8266_RST_Pin HCSR04_TRIG_Pin */
  GPIO_InitStruct.Pin = HX711_SCK_Pin|ESP8266_RST_Pin|HCSR04_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : W25Q_CS_Pin */
  GPIO_InitStruct.Pin = W25Q_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(W25Q_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_STATUS_Pin RC522_RST_Pin BUZZER_Pin */
  GPIO_InitStruct.Pin = LED_STATUS_Pin|RC522_RST_Pin|BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
```


#### Core/Src/spi.c  (202 行)

> SPI1 / SPI2 初始化（SPI2 挂 W25Q64）

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.c
  * @brief   This file provides code for the configuration
  *          of the SPI instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "spi.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

/* SPI1 init function */
void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}
/* SPI2 init function */
void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

void HAL_SPI_MspInit(SPI_HandleTypeDef* spiHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspInit 0 */

  /* USER CODE END SPI1_MspInit 0 */
    /* SPI1 clock enable */
    __HAL_RCC_SPI1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**SPI1 GPIO Configuration
    PA5     ------> SPI1_SCK
    PA6     ------> SPI1_MISO
    PA7     ------> SPI1_MOSI
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN SPI1_MspInit 1 */

  /* USER CODE END SPI1_MspInit 1 */
  }
  else if(spiHandle->Instance==SPI2)
  {
  /* USER CODE BEGIN SPI2_MspInit 0 */

  /* USER CODE END SPI2_MspInit 0 */
    /* SPI2 clock enable */
    __HAL_RCC_SPI2_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**SPI2 GPIO Configuration
    PB13     ------> SPI2_SCK
    PB14     ------> SPI2_MISO
    PB15     ------> SPI2_MOSI
    */
    GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_14;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;   /* MISO 空闲时给确定电平，避免浮空噪声 */
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN SPI2_MspInit 1 */

  /* USER CODE END SPI2_MspInit 1 */
  }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef* spiHandle)
{

  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspDeInit 0 */

  /* USER CODE END SPI1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SPI1_CLK_DISABLE();

    /**SPI1 GPIO Configuration
    PA5     ------> SPI1_SCK
    PA6     ------> SPI1_MISO
    PA7     ------> SPI1_MOSI
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7);

  /* USER CODE BEGIN SPI1_MspDeInit 1 */

  /* USER CODE END SPI1_MspDeInit 1 */
  }
  else if(spiHandle->Instance==SPI2)
  {
  /* USER CODE BEGIN SPI2_MspDeInit 0 */

  /* USER CODE END SPI2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SPI2_CLK_DISABLE();

    /**SPI2 GPIO Configuration
    PB13     ------> SPI2_SCK
    PB14     ------> SPI2_MISO
    PB15     ------> SPI2_MOSI
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15);

  /* USER CODE BEGIN SPI2_MspDeInit 1 */

  /* USER CODE END SPI2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Src/tim.c  (143 行)

> 定时器初始化

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "tim.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim2;

/* TIM2 init function */
void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspInit 0 */

  /* USER CODE END TIM2_MspInit 0 */
    /* TIM2 clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE();
  /* USER CODE BEGIN TIM2_MspInit 1 */

  /* USER CODE END TIM2_MspInit 1 */
  }
}
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(timHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspPostInit 0 */

  /* USER CODE END TIM2_MspPostInit 0 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA0-WKUP     ------> TIM2_CH1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN TIM2_MspPostInit 1 */

  /* USER CODE END TIM2_MspPostInit 1 */
  }

}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspDeInit 0 */

  /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();
  /* USER CODE BEGIN TIM2_MspDeInit 1 */

  /* USER CODE END TIM2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Src/usart.c  (202 行)

> USART1（调试打印）/ USART2（ESP8266 AT 串口）初始化

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}
/* USART2 init function */

void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Src/iwdg.c  (55 行)

> 独立看门狗初始化

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    iwdg.c
  * @brief   This file provides code for the configuration
  *          of the IWDG instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "iwdg.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

IWDG_HandleTypeDef hiwdg;

/* IWDG init function */
void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = 2500;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
```


#### Core/Inc/gpio.h  (49 行)

> GPIO 引脚宏定义

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */
```


#### Core/Inc/spi.h  (55 行)

> SPI 句柄声明

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.h
  * @brief   This file contains all the function prototypes for
  *          the spi.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern SPI_HandleTypeDef hspi1;

extern SPI_HandleTypeDef hspi2;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_SPI1_Init(void);
void MX_SPI2_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */
```


#### Core/Inc/tim.h  (54 行)

> TIM 句柄声明

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim2;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_TIM2_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
```


#### Core/Inc/usart.h  (55 行)

> USART 句柄声明

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart2;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
```


#### Core/Inc/iwdg.h  (52 行)

> IWDG 句柄声明

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    iwdg.h
  * @brief   This file contains all the function prototypes for
  *          the iwdg.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __IWDG_H__
#define __IWDG_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern IWDG_HandleTypeDef hiwdg;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_IWDG_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __IWDG_H__ */
```


#### Core/Inc/stm32f1xx_it.h  (66 行)

> 中断服务函数声明

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.h
  * @brief   This file contains the headers of the interrupt handlers.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32F1xx_IT_H
#define __STM32F1xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void DebugMon_Handler(void);
void TIM3_IRQHandler(void);
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __STM32F1xx_IT_H */
```


### 03 · APP · OTA 业务核心（MQTT 帧解析 / W25Q64 / 标志页）


#### Core/Src/app_ota.c  (525 行)

> APP 侧 OTA：start/data/check/end JSON 解析、base64 解码、位图去重、W25Q64 写入、CRC32 回读、写标志复位

```c
/**
 * @file app_ota.c
 * @brief APP 侧 OTA：解析 MQTT JSON 帧，base64 解码后写 W25Q64，校验通过置标志并复位。
 * @details 帧协议（JSON，走 command 主题）：
 *          start: {"type":"ota","cmd":"start","size":38656,"crc":123,"ver":2}
 *          data : {"type":"ota","cmd":"data","seq":0,"data":"<base64>"}
 *          end  : {"type":"ota","cmd":"end"}
 *          每片固件 96 字节，base64 后 128 字符；写入按 256B 页边界拆分，避免跨页回卷。
 */
#include "app_ota.h"
#include "app_common.h"
#include "app_config.h"
#include "app_esp8266.h"
#include "app_tasks.h"
#include "ota_common.h"
#include "bsp_w25qxx.h"
#include "bsp_esp8266.h"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_flash_ex.h"
#include <stdio.h>

#include <string.h>
#include <stdlib.h>

#define OTA_PKG_RAW_SIZE      96U    /* 每包解码后字节数，与 Python 脚本一致 */
#define OTA_JSON_BUF_SIZE     160U   /* 96B base64 为 128 字符，留余量，省栈 */
/* 收帧位图：无序接收，丢了的帧由脚本按缺口清单补发（最多 598 帧，75 字节） */
#define OTA_FW_MAX_FRAMES     ((OTA_FW_MAX_SIZE + OTA_PKG_RAW_SIZE - 1U) / OTA_PKG_RAW_SIZE)
#define OTA_RX_MAP_BYTES      ((OTA_FW_MAX_FRAMES + 7U) / 8U)

/* OTA 与 StorageTask 共用 SPI2 上的 W25Q64，必须同一把互斥锁 */
extern osMutexId_t SpiMutexHandle;

/* 接收状态 */
static uint32_t otaExpectedSize = 0U;
static uint32_t otaExpectedCrc = 0U;
static uint32_t otaExpectedFrames = 0U;
static uint32_t otaRecvCount = 0U;
static uint8_t  otaRxMap[OTA_RX_MAP_BYTES];   /* bit=1 表示该 seq 已写入 W25Q64 */
static uint8_t  otaActive = 0U;
static uint8_t  otaAckPending = 0U;    /* 接收进度有变化，待上报给脚本 */
static char     otaNeedText[10U + (OTA_RX_MAP_BYTES * 2U)];  /* "ota_need_<hex>" 缺口清单 */

/* ---------- base64 解码表：非法字符返回 0xFF ---------- */
static uint8_t Base64_Value(char c)
{
    if ((c >= 'A') && (c <= 'Z')) return (uint8_t)(c - 'A');
    if ((c >= 'a') && (c <= 'z')) return (uint8_t)(c - 'a' + 26U);
    if ((c >= '0') && (c <= '9')) return (uint8_t)(c - '0' + 52U);
    if (c == '+') return 62U;
    if (c == '/') return 63U;
    return 0xFFU;
}

/** 解码 base64 字符串，返回解码字节数；遇到 '=' 或非法字符停止。 */
static uint16_t Base64_Decode(const char *src, uint16_t srcLen, uint8_t *dst)
{
    uint16_t i = 0U;
    uint16_t out = 0U;
    uint32_t acc = 0U;
    uint8_t bits = 0U;

    for (i = 0U; i < srcLen; ++i)
    {
        uint8_t v = Base64_Value(src[i]);
        if (v == 0xFFU) break;          /* '=' 或非法字符，结束 */
        acc = (acc << 6U) | v;
        bits += 6U;
        if (bits >= 8U)
        {
            bits -= 8U;
            dst[out++] = (uint8_t)((acc >> bits) & 0xFFU);
        }
    }
    return out;
}

/* ---------- JSON 里取整数：找到 "key": 后读数字 ---------- */
static uint8_t Json_GetInt(const uint8_t *buf, uint16_t len, const char *key, uint32_t *value)
{
    char pattern[24];
    uint16_t keyLen = (uint16_t)strlen(key);
    uint16_t i;

    if (keyLen + 2U > sizeof(pattern)) return 0U;
    pattern[0] = '"';
    memcpy(&pattern[1], key, keyLen);
    pattern[keyLen + 1U] = '"';

    for (i = 0U; (i + keyLen + 2U) < len; ++i)
    {
        if (memcmp(&buf[i], pattern, keyLen + 2U) == 0)
        {
            uint16_t p = (uint16_t)(i + keyLen + 2U);
            uint32_t num = 0U;
            while ((p < len) && (buf[p] != ':')) ++p;
            ++p;
            while ((p < len) && ((buf[p] == ' ') || (buf[p] == '"'))) ++p;
            while ((p < len) && (buf[p] >= '0') && (buf[p] <= '9'))
            {
                num = num * 10U + (uint32_t)(buf[p] - '0');
                ++p;
            }
            *value = num;
            return 1U;
        }
    }
    return 0U;
}

/* ---------- JSON 里取字符串值：找到 "data":" 后读到 '"' ----------
 * 注意必须把冒号一起匹配：数据帧里同时存在 "cmd":"data" 和 "data":"..."，
 * 只匹配 "data" 会先命中 cmd 的值 "data"，解出 4 个字符（3 字节）。 */
static uint16_t Json_GetString(const uint8_t *buf, uint16_t len, const char *key,
                               uint8_t *out, uint16_t outSize)
{
    char pattern[24];
    uint16_t keyLen = (uint16_t)strlen(key);
    uint16_t patLen = (uint16_t)(keyLen + 3U);
    uint16_t i;

    if (patLen > sizeof(pattern)) return 0U;
    pattern[0] = '"';
    memcpy(&pattern[1], key, keyLen);
    pattern[keyLen + 1U] = '"';
    pattern[keyLen + 2U] = ':';

    for (i = 0U; (i + patLen) < len; ++i)
    {
        if (memcmp(&buf[i], pattern, patLen) == 0)
        {
            uint16_t p = (uint16_t)(i + patLen);
            uint16_t n = 0U;
            while ((p < len) && ((buf[p] == ' ') || (buf[p] == '\t'))) ++p;
            if ((p >= len) || (buf[p] != '"')) return 0U;
            ++p;
            while ((p < len) && (buf[p] != '"') && (n < outSize))
            {
                out[n++] = buf[p++];
            }
            return n;
        }
    }
    return 0U;
}

/* ---------- 片内 Flash 标志页写入：先擦页再按字写 ---------- */
static uint8_t Ota_WriteFlag(uint8_t state, uint32_t size, uint32_t crc, uint32_t count)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t pageError = 0U;
    uint32_t words[4];
    uint32_t i;

    words[0] = OTA_FLAG_MAGIC;
    words[1] = (uint32_t)state | ((uint32_t)0U << 8U);   /* state 在偏移4，version 偏移6 暂0 */
    words[2] = size;
    words[3] = crc;

    HAL_FLASH_Unlock();
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = OTA_FLAG_ADDR;
    erase.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase, &pageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0U;
    }
    for (i = 0U; i < 4U; ++i)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              OTA_FLAG_ADDR + i * 4U, words[i]) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return 0U;
        }
    }
    /* bootCount 写在偏移16，第5个字 */
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                          OTA_FLAG_ADDR + OTA_OFF_BOOTCOUNT, count) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0U;
    }
    HAL_FLASH_Lock();
    return 1U;
}

/* ---------- W25Q64 互斥：与 StorageTask 共用 SPI2 ---------- */
static void Ota_Lock(void)
{
    (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
}

static void Ota_Unlock(void)
{
    (void)osMutexRelease(SpiMutexHandle);
}

/* ---------- 起始帧：记录总长和 CRC，擦除新固件区 ---------- */
static uint8_t Ota_OnStart(const uint8_t *frame, uint16_t len)
{
    uint32_t size = 0U;
    uint32_t crc = 0U;
    uint32_t sector;
    uint8_t erased;

    if ((Json_GetInt(frame, len, "size", &size) == 0U) ||
        (Json_GetInt(frame, len, "crc", &crc) == 0U))
    {
        App_Print("[OTA] start frame missing size/crc\r\n");
        return 0U;
    }
    if ((size == 0U) || (size > OTA_FW_MAX_SIZE))
    {
        App_Print("[OTA] bad image size\r\n");
        return 0U;
    }

    /* 按 4KB 扇区擦除新固件区，覆盖最大固件长度。
     * 每个扇区单独加锁并在锁外让出 CPU：擦一个扇区可能几十~几百 ms，
     * 不能让 StorageTask 长时间等锁导致心跳超时（3 s 停喂狗）。 */
    for (sector = 0U; sector < (OTA_FW_MAX_SIZE / OTA_SECTOR_SIZE); ++sector)
    {
        Ota_Lock();
        erased = W25QXX_EraseSector(OTA_NEW_FW_ADDR + sector * OTA_SECTOR_SIZE);
        Ota_Unlock();
        if (erased == 0U)
        {
            App_Print("[OTA] erase new fw area FAIL\r\n");
            return 0U;
        }
        osDelay(1U);
        Health_Beat();      /* 擦除耗时较长，分扇区喂心跳避免被判失联 */
    }

    otaExpectedSize = size;
    otaExpectedCrc = crc;
    otaExpectedFrames = (size + OTA_PKG_RAW_SIZE - 1U) / OTA_PKG_RAW_SIZE;
    otaRecvCount = 0U;
    memset(otaRxMap, 0, sizeof(otaRxMap));
    otaActive = 1U;
    /* 擦除完成才置位：脚本发完 start 后等这个确认再开始发数据，不用猜擦除耗时 */
    otaAckPending = 1U;
    App_Print("[OTA] start OK, waiting for data frames\r\n");
    return 1U;
}

/* ---------- 数据帧：解码后按 seq*96 的固定偏移写 W25Q64（允许乱序/重复） ---------- */
static uint8_t Ota_OnData(const uint8_t *frame, uint16_t len)
{
    uint8_t b64[OTA_JSON_BUF_SIZE];
    uint8_t raw[OTA_PKG_RAW_SIZE];
    char line[64];
    uint32_t seq = 0U;
    uint32_t offset;
    uint32_t expectLen;
    uint16_t b64Len;
    uint16_t rawLen;
    uint32_t address;
    uint16_t written;
    uint16_t remain;
    uint16_t pageLeft;
    uint16_t chunk;
    uint8_t mapByte;
    uint8_t mapBit;

    if (otaActive == 0U) return 0U;   /* 未 start 或已失败：剩余帧静默丢弃 */
    if (Json_GetInt(frame, len, "seq", &seq) == 0U)
    {
        App_Print("[OTA] data frame missing seq\r\n");
        return 0U;
    }
    if (seq >= otaExpectedFrames)
    {
        (void)snprintf(line, sizeof(line), "[OTA] seq %lu out of range, dropped\r\n",
                       (unsigned long)seq);
        App_Print(line);
        return 0U;
    }

    /* 已收到过的帧（脚本补发窗口重叠）：直接忽略，不重复写 Flash */
    mapByte = otaRxMap[seq >> 3U];
    mapBit = (uint8_t)(1U << (seq & 7U));
    if ((mapByte & mapBit) != 0U)
    {
        return 1U;
    }

    offset = seq * OTA_PKG_RAW_SIZE;
    expectLen = ((otaExpectedSize - offset) > OTA_PKG_RAW_SIZE)
                ? OTA_PKG_RAW_SIZE : (otaExpectedSize - offset);

    b64Len = Json_GetString(frame, len, "data", b64, sizeof(b64));
    if (b64Len == 0U)
    {
        App_Print("[OTA] data frame empty\r\n");
        return 0U;
    }
    rawLen = Base64_Decode((const char *)b64, b64Len, raw);
    if ((rawLen == 0U) || (rawLen != (uint16_t)expectLen))
    {
        (void)snprintf(line, sizeof(line), "[OTA] seq %lu len %u != %lu, dropped\r\n",
                       (unsigned long)seq, (unsigned int)rawLen, (unsigned long)expectLen);
        App_Print(line);
        return 0U;
    }

    address = OTA_NEW_FW_ADDR + offset;
    /* 包大小 96B 不整除 256B 页，必须按页边界拆分，否则跨页页编程会回卷覆盖页首。
     * 乱序写入安全：每个 seq 的字节区间固定且只写一次（位图去重），写不同偏移
     * 不会影响同页其它字节（NOR 编程只把 1 变 0）。 */
    Ota_Lock();
    written = 0U;
    remain = rawLen;
    while (remain > 0U)
    {
        pageLeft = (uint16_t)(256U - (address & 0xFFU));
        chunk = (remain < pageLeft) ? remain : pageLeft;
        if (W25QXX_PageProgram(address, &raw[written], chunk) == 0U)
        {
            Ota_Unlock();
            App_Print("[OTA] page program FAIL\r\n");
            otaActive = 0U;
            return 0U;
        }
        address += chunk;
        written = (uint16_t)(written + chunk);
        remain = (uint16_t)(remain - chunk);
    }
    Ota_Unlock();

    otaRxMap[seq >> 3U] |= mapBit;
    ++otaRecvCount;
    return 1U;
}

/* ---------- check 帧：打印进度并触发一次 ota_ack_<已收帧数> 回执 ----------
 * 分窗发送用：脚本每发一小窗（默认 8 帧）就发一条 check 并等 ota_ack_<n>，
 * n 等于"到目前为止收到的唯一帧数"，对不上就补发这一窗，从而避免
 * 发得比 ESP/broker 消化得快导致中间大段丢帧（见 2026-12-22 22:02 那轮日志）。 */
static uint8_t Ota_OnCheck(void)
{
    char line[64];

    if (otaActive == 0U) return 0U;
    (void)snprintf(line, sizeof(line), "[OTA] check: rx %lu/%lu\r\n",
                   (unsigned long)otaRecvCount, (unsigned long)otaExpectedFrames);
    App_Print(line);
    otaAckPending = 1U;     /* 由 ESP 任务在串口静默后发 ota_ack_<otaRecvCount> */
    return 1U;
}

/* ---------- 生成缺口清单 "ota_need_<hex>"：位=1 表示该 seq 还没收到 ---------- */
static const char *Ota_BuildNeedList(uint32_t *missCount)
{
    static const char hex[] = "0123456789abcdef";
    uint32_t bytes = (otaExpectedFrames + 7U) / 8U;
    uint32_t i;
    uint32_t b;
    uint32_t missing = 0U;
    uint16_t n = 0U;

    memcpy(otaNeedText, "ota_need_", 9U);
    n = 9U;
    for (i = 0U; i < bytes; ++i)
    {
        uint8_t miss = 0U;
        uint8_t got = otaRxMap[i];
        for (b = 0U; b < 8U; ++b)
        {
            uint32_t seq = i * 8U + b;
            if (seq >= otaExpectedFrames) break;
            if ((got & (uint8_t)(1U << b)) == 0U)
            {
                miss |= (uint8_t)(1U << b);
                ++missing;
            }
        }
        otaNeedText[n++] = hex[(miss >> 4U) & 0x0FU];
        otaNeedText[n++] = hex[miss & 0x0FU];
    }
    otaNeedText[n] = '\0';
    *missCount = missing;
    return otaNeedText;
}

/* ---------- 结束帧：回读全量 CRC 校验，写标志，复位 ---------- */
static uint8_t Ota_OnEnd(void)
{
    uint8_t buf[128];
    uint32_t offset = 0U;
    uint32_t crc;
    uint32_t readLen;
    uint32_t missing = 0U;
    uint32_t i;      /* C89：循环变量提前声明 */

    if (otaActive == 0U)
    {
        App_Print("[OTA] end before start, ignored\r\n");
        return 0U;
    }
    if (otaRecvCount != otaExpectedFrames)
    {
        /* 没齐：把缺口清单回给脚本（脚本已停发，AT 发布不会和接收相撞），
         * 设备保持 active 等脚本补发；不退出、不丢已收帧。 */
        (void)Ota_BuildNeedList(&missing);
        (void)snprintf((char *)buf, sizeof(buf),
                       "[OTA] missing %lu/%lu frames drop %lu ore %lu\r\n",
                       (unsigned long)missing, (unsigned long)otaExpectedFrames,
                       (unsigned long)ESP_GetDropCount(), (unsigned long)ESP_GetOverrunCount());
        App_Print((const char *)buf);
        if (ESP_OtaPublishResult(otaNeedText) == 0U)
        {
            App_Print("[OTA] need list publish FAIL\r\n");
        }
        return 0U;
    }

    /* 流式 CRC32：分块回读避免占用大 RAM，逐字节按 0xEDB88320 更新。
     * 回读阶段整段持锁（约几十 KB，远小于心跳 3 s 门限）。 */
    Ota_Lock();
    crc = 0xFFFFFFFFUL;
    while (offset < otaExpectedSize)
    {
        readLen = (otaExpectedSize - offset) > sizeof(buf) ? sizeof(buf) : (otaExpectedSize - offset);
        if (W25QXX_Read(OTA_NEW_FW_ADDR + offset, buf, (uint16_t)readLen) == 0U)
        {
            Ota_Unlock();
            App_Print("[OTA] readback FAIL\r\n");
            otaActive = 0U;
            (void)ESP_OtaPublishResult("ota_err_read");
            return 0U;
        }
        /* 流式 CRC：逐字节更新，多项式 0xEDB88320 */
        for (i = 0U; i < readLen; ++i)
        {
            uint8_t bit;
            crc ^= buf[i];
            for (bit = 0U; bit < 8U; ++bit)
            {
                crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
            }
        }
        offset += readLen;
    }
    Ota_Unlock();
    crc = ~crc;

    if (crc != otaExpectedCrc)
    {
        App_Print("[OTA] CRC mismatch\r\n");
        otaActive = 0U;
        (void)ESP_OtaPublishResult("ota_err_crc");
        return 0U;
    }

    if (Ota_WriteFlag(OTA_STATE_READY, otaExpectedSize, crc, OTA_TEST_BOOT_COUNT) == 0U)
    {
        App_Print("[OTA] write flag FAIL\r\n");
        otaActive = 0U;
        (void)ESP_OtaPublishResult("ota_err_flag");
        return 0U;
    }
    otaActive = 0U;
    App_Print("[OTA] ready, rebooting...\r\n");
    (void)ESP_OtaPublishResult("ota_done");   /* 复位前告诉脚本校验通过 */
    NVIC_SystemReset();
    return 1U;   /* 实际不会返回 */
}

uint8_t App_Ota_HandleFrame(const uint8_t *frame, uint16_t length)
{
    if ((frame == 0) || (length == 0U)) return 0U;

    if (ESP_BufferContains(frame, length, "\"cmd\":\"start\"") != 0U)
        return Ota_OnStart(frame, length);
    if (ESP_BufferContains(frame, length, "\"cmd\":\"data\"") != 0U)
        return Ota_OnData(frame, length);
    if (ESP_BufferContains(frame, length, "\"cmd\":\"end\"") != 0U)
        return Ota_OnEnd();
    if (ESP_BufferContains(frame, length, "\"cmd\":\"check\"") != 0U)
        return Ota_OnCheck();
    return 0U;
}

void App_Ota_RequestAck(void)
{
    if (otaActive != 0U) otaAckPending = 1U;
}

uint8_t App_Ota_TakeAck(uint32_t *seq)
{
    if ((otaActive == 0U) || (otaAckPending == 0U)) return 0U;
    otaAckPending = 0U;
    *seq = otaRecvCount;
    return 1U;
}

void App_Ota_MarkAckPending(void)
{
    if (otaActive != 0U) otaAckPending = 1U;
}

uint8_t App_Ota_IsActive(void)
{
    return otaActive;
}

void App_Ota_ConfirmBoot(void)
{
    /* 上电后若标志是 TESTING，说明新固件跑起来了，确认成功 */
    /* 读取标志页偏移 4 的 state，仅当为 TESTING 时写 CONFIRMED */
    uint8_t state = *(volatile uint8_t *)(OTA_FLAG_ADDR + OTA_OFF_STATE);

    if (state == OTA_STATE_TESTING)
    {
        if (Ota_WriteFlag(OTA_STATE_CONFIRMED, 0U, 0U, 0U) != 0U)
        {
            App_Print("[OTA] boot confirmed\r\n");
        }
    }
}
```


#### Core/Src/app_esp8266.c  (723 行)

> ESP8266 MQTT 任务：连接/重连/订阅、遥测发布、OTA ack 与结果发布

```c
/**
 * @file app_esp8266.c
 * @brief ESP8266 业务层：Wi-Fi/MQTT 连接、记录发布、命令接收。
 * @details AT 收发在 bsp_esp8266.c；本文件只处理业务流程与队列。
 */
#include "app_esp8266.h"

#include "app_types.h"
#include "app_tasks.h"
#include "app_config.h"
#include "app_ota.h"
#include "bsp_esp8266.h"
#include "cmsis_os2.h"
#include "main.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#define MQTT_TELEMETRY_BUFFER_SIZE 384U
#define MQTT_RECONNECT_DELAY_MS 5000U

/* Broker 候选表：按优先级轮换；实测只有 34.243.217.54 可达，故直连 IP，域名兜底。 */
static const char * const mqttBrokerCandidates[] =
{
    "34.243.217.54",    /* 首选：实测稳定可达 */
    "44.232.241.40",    /* 备用：另一条 A 记录 */
    "broker.emqx.io"    /* 兜底：域名解析，IP 变动时仍能自愈 */
};
#define MQTT_BROKER_CANDIDATE_COUNT \
    (sizeof(mqttBrokerCandidates) / sizeof(mqttBrokerCandidates[0]))

static uint8_t mqttBrokerIndex = 0U;    /* 当前候选下标，仅连接失败时轮换 */

static uint8_t MQTT_EnsureWiFiConnected(void);
static uint8_t MQTT_SntpSyncTime(void);
static uint8_t MQTT_ConnectAndSubscribe(void);
static uint8_t MQTT_PublishRecord(const StorageRecord_t *record);

/* 待发布记录队列：StorageTask 落盘后投递，本任务唯一消费者 */
extern osMessageQueueId_t MqttPublishQueueHandle;
extern osMessageQueueId_t DeviceCommandQueueHandle;

/* ESP_SendCommand / ESP_StartAsyncReceive / 接收缓冲与 UART 回调见 bsp_esp8266.c */

static uint8_t MQTT_EnsureWiFiConnected(void)
{
    char joinCommand[80];

    if (ESP_SendCommand("AT+CWJAP?\r\n", "+CWJAP:", 3000U))
    {
        return 1U;
    }

    App_Print("[ESP TASK] WIFI NOT CONNECTED, JOINING...\r\n");

    /* Station 模式 */
    if (!ESP_SendCommand("AT+CWMODE=1\r\n", "OK", 2000U))
    {
        App_Print("[ESP TASK] CWMODE FAILED\r\n");
        return 0U;
    }

    (void)snprintf(joinCommand, sizeof(joinCommand),
                   "AT+CWJAP=\"%s\",\"%s\"\r\n", ESP_WIFI_SSID, ESP_WIFI_PASSWORD);
    /* CWJAP 回包分段（WIFI CONNECTED -> WIFI GOT IP -> OK），静默判定可能提前结束，
       所以以 WIFI CONNECTED 为成功标志，不能等 OK。 */
    if (!ESP_SendCommand(joinCommand, "WIFI CONNECTED", 10000U))
    {
        App_Print("[ESP TASK] WIFI JOIN FAILED\r\n");
        return 0U;
    }
    if (!ESP_SendCommand("AT+CIFSR\r\n", ".", 3000U))
    {
        App_Print("[ESP TASK] CIFSR FAILED\r\n");
        return 0U;
    }
    App_Print("[ESP TASK] WIFI JOINED\r\n");
    return 1U;
}

/** WiFi 连上后向 NTP 校时并建立本地基准；失败不阻断 MQTT。 */
static uint8_t MQTT_SntpSyncTime(void)
{
    static const char * const monthNames[12] =
    {
        "Jan", "Feb", "Mar", "Apr", "May", "Jun",
        "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"
    };
    const uint8_t *rx;
    const uint8_t *timePos;
    char monthName[8];
    char diagLine[80];
    int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
    uint8_t attempt;
    uint16_t waitIndex;

    /* 东八区，配 3 个 NTP 服务器轮换；老固件不支持多参数则退回单服务器。 */
    if (ESP_SendCommand("AT+CIPSNTPCFG=1,8,\"cn.ntp.org.cn\",\"ntp.aliyun.com\",\"pool.ntp.org\"\r\n",
                        "OK", 5000U) == 0U)
    {
        if (ESP_SendCommand("AT+CIPSNTPCFG=1,8,\"cn.ntp.org.cn\"\r\n","OK", 5000U) == 0U)
        {
            App_Print("[ESP TIME] SNTP CONFIG FAILED\r\n");
            return 0U;
        }
    }

    /* 首次同步需几秒：最多查 10 次，每次前喂心跳延时 2 s。 */
    for (attempt = 0U; attempt < 10U; ++attempt)
    {
        for (waitIndex = 0U; waitIndex < 20U; ++waitIndex)
        {
            Health_Beat();
            osDelay(100U);
        }

        if (ESP_SendCommand("AT+CIPSNTPTIME?\r\n", "+CIPSNTPTIME:", 3000U) == 0U)
        {
            App_Print("[ESP TIME] SNTP QUERY NO RESPONSE\r\n");
            continue;
        }

        rx = ESP_GetRxBuffer();
        /* 按字节长度查找，strstr 遇 0 字节会截断 */
        timePos = ESP_FindInBuffer(rx, ESP_GetRxLength(), "+CIPSNTPTIME:");
        if (timePos == NULL)
        {
            continue;
        }
        if (sscanf((const char *)timePos, "+CIPSNTPTIME:%*s %7s %d %d:%d:%d %d",
                   monthName, &day, &hour, &minute, &second, &year) != 6)
        {
            continue;
        }

        for (month = 0; month < 12; ++month)
        {
            if (strncmp(monthName, monthNames[month], 3) == 0)
            {
                month += 1;   /* 0-based -> 1-based */
                break;
            }
        }
        if ((month < 1) || (month > 12))
        {
            continue;   /* 月份没解析出来 */
        }

        /* 打印年份用于诊断：1970=尚未同步 */
        (void)snprintf(diagLine, sizeof(diagLine),"[ESP TIME] NTP year=%d try=%d/10\r\n", year, attempt + 1U);
        App_Print(diagLine);

        /* 年份合理才算成功，排除 1970 初始值 */
        if ((year >= 2020) && (year <= 2100))
        {
            App_SetNetworkTime((uint16_t)year, (uint8_t)month, (uint8_t)day,(uint8_t)hour, (uint8_t)minute, (uint8_t)second);
            App_Print("[ESP TIME] SNTP SYNCED\r\n");
            return 1U;
        }
    }

    App_Print("[ESP TIME] SNTP FAILED, USE TICK FALLBACK\r\n");
    return 0U;
}

/** 执行一次完整 WiFi/MQTT 连接；任一步失败返回 0。 */
static uint8_t MQTT_ConnectAndSubscribe(void)
{
    char connectCommand[96];
    char brokerLine[64];

    (void)snprintf(brokerLine, sizeof(brokerLine),
                   "[ESP TASK] CONNECTING MQTT -> %s\r\n",
                   mqttBrokerCandidates[mqttBrokerIndex]);
    App_Print(brokerLine);

    if (!ESP_SendCommand("AT\r\n", "OK", 2000U))
    {
        App_Print("[ESP TASK] AT TEST FAILED\r\n");
        return 0U;
    }
    if (!ESP_SendCommand("ATE0\r\n", "OK", 2000U))
    {
        App_Print("[ESP TASK] ECHO OFF FAILED\r\n");
        return 0U;
    }
    if (!MQTT_EnsureWiFiConnected())
    {
        App_Print("[ESP TASK] WIFI NOT READY\r\n");
        return 0U;
    }
    /* 先校时，失败不阻断 MQTT */
    (void)MQTT_SntpSyncTime();
    if (!ESP_SendCommand("AT+MQTTCLEAN=0\r\n", NULL, 3000U))
    {
        App_Print("[ESP TASK] MQTT CLEAN NO RESPONSE\r\n");
        return 0U;
    }
    /* scheme=1：MQTT over TCP(1883)；0 非法，第三方固件定义可能不同。 */
    if (!ESP_SendCommand("AT+MQTTUSERCFG=0,1,\"" ESP_MQTT_CLIENT_ID "\",\"\",\"\",0,0,\"\"\r\n",
                         "OK", 3000U))
    {
        App_Print("[ESP TASK] MQTT USERCFG FAILED\r\n");
        return 0U;
    }
    if (!ESP_SendCommand("AT+MQTTCONNCFG=0,60,0,\"\",\"\",0,0\r\n",
                         "OK", 3000U))
    {
        App_Print("[ESP TASK] MQTT CONNCFG FAILED\r\n");
        return 0U;
    }
        (void)snprintf(connectCommand, sizeof(connectCommand),
                   "AT+MQTTCONN=0,\"%s\",1883,0\r\n",
                   mqttBrokerCandidates[mqttBrokerIndex]);
    if (!ESP_SendCommand(connectCommand, "OK", 20000U))
    {
        App_Print("[ESP TASK] MQTT CONNECT FAILED, DIAGNOSING...\r\n");
        /* 诊断1：查 ESP 实际拿到的 IP，确认不是 0.0.0.0 / 169.254.x.x */
        (void)ESP_SendCommand("AT+CIFSR\r\n", NULL, 3000U);
        /* 诊断2：查 ESP 解析到哪个 A 记录，确认是否命中不通的 AWS 节点 */
        (void)ESP_SendCommand("AT+CIPDOMAIN=\"broker.emqx.io\"\r\n", NULL, 5000U);
        return 0U;
    }
    if (!ESP_SendCommand("AT+MQTTCONN?\r\n", "+MQTTCONN:0,4", 3000U))
    {
        App_Print("[ESP TASK] MQTT STATE CHECK FAILED\r\n");
        return 0U;
    }
    if (!ESP_SendCommand("AT+MQTTSUB=0,\"shengtu/program3/device/stm32_001/command\",1\r\n",
                         "OK", 5000U))
    {
        App_Print("[ESP TASK] COMMAND SUBSCRIBE FAILED\r\n");
        return 0U;
    }
    if (!ESP_SendCommand("AT+MQTTCONN?\r\n", "+MQTTCONN:0,6", 3000U))
    {
        App_Print("[ESP TASK] SUBSCRIBE STATE CHECK FAILED\r\n");
        return 0U;
    }
    if (ESP_StartAsyncReceive() == 0U)
    {
        return 0U;
    }

    App_Print("[ESP TASK] MQTT READY, WAITING FOR TRACE RECORD\r\n");
    App_Print("[ESP TASK] WAITING FOR COMMAND\r\n");
    return 1U;
}

static uint8_t MQTT_PublishRecord(const StorageRecord_t *record)
{
    char telemetry[MQTT_TELEMETRY_BUFFER_SIZE];
    char publishCommand[180];
    int telemetryLength;
    int32_t weight10;
    int32_t weightBefore10;
    int32_t weightDelta10;
    int32_t temperature10;
    int32_t humidity10;

    if (record == NULL)
    {
        return 0U;
    }

    /* timestamp 在采集时一处生成，这里沿用不刷新；下游只读，重发去重键稳定。 */
    /* 浮点转十分位整数，避免依赖 printf 浮点格式 */
    weight10 = (int32_t)(record->weightAfter * 10.0f);
    weightBefore10 = (int32_t)(record->weightBefore * 10.0f);
    weightDelta10 = (int32_t)(record->weightDelta * 10.0f);
    temperature10 = (int32_t)record->sensorData.temperature;   /* 已是 ×10 定点数 */
    humidity10 = (int32_t)record->sensorData.humidity;         /* 已是 ×10 定点数 */

    /* ASCII JSON，按字节长度发布 */
    telemetryLength = snprintf(telemetry, sizeof(telemetry),
        "{\"type\":\"usage\",\"device_id\":\"stm32_001\",\"seq\":%lu,"
        "\"timestamp\":\"%s\",\"operator_uid\":\"%s\","
        "\"reagent_uid\":\"%s\",\"weight_before\":%ld.%ld,"
        "\"weight_after\":%ld.%ld,\"weight_delta\":%ld.%ld,"
        "\"temperature\":%ld.%ld,\"humidity\":%ld.%ld,"
        "\"distance_cm\":%u,\"bottle_present\":%u}",
        (unsigned long)record->sequence,
        record->sensorData.timestamp,
        record->operatorId,
        record->reagentId,
        (long)(weightBefore10 / 10L),
        (long)(weightBefore10 >= 0 ? weightBefore10 % 10L : -(weightBefore10 % 10L)),
        (long)(weight10 / 10L), (long)(weight10 >= 0 ? weight10 % 10L : -(weight10 % 10L)),
        (long)(weightDelta10 / 10L),
        (long)(weightDelta10 >= 0 ? weightDelta10 % 10L : -(weightDelta10 % 10L)),
        (long)(temperature10 / 10L), (long)(temperature10 >= 0 ? temperature10 % 10L : -(temperature10 % 10L)),
        (long)(humidity10 / 10L), (long)(humidity10 >= 0 ? humidity10 % 10L : -(humidity10 % 10L)),
        record->sensorData.distanceCm,
        record->sensorData.bottlePresent);

    if ((telemetryLength <= 0) || ((uint32_t)telemetryLength >= sizeof(telemetry)))
    {
        App_Print("[ESP MQTT] RECORD TOO LONG\r\n");
        return 0U;
    }

    (void)snprintf(publishCommand, sizeof(publishCommand),
        "AT+MQTTPUBRAW=0,\"shengtu/program3/device/stm32_001/telemetry\",%d,1,0\r\n",
        telemetryLength);

    if (ESP_SendCommand(publishCommand, ">", 3000U) == 0U)
    {
        App_Print("[ESP MQTT] PUBLISH START FAILED\r\n");
        return 0U;
    }
    /* PUBRAW 按定长发送，负载后不能再跟 \r\n */
    if (ESP_SendCommand(telemetry, "OK", 5000U) == 0U)
    {
        App_Print("[ESP MQTT] RECORD PUBLISH FAILED\r\n");
        return 0U;
    }
	
    {
        StorageCommand_t command = {STORAGE_COMMAND_MARK_SENT, record->sequence};
        StorageTask_HandleCommand(&command);
    }
    App_Print("[ESP MQTT] TRACE RECORD PUBLISHED\r\n");
    return 1U;
}

/* ---------- 异步接收帧解析 ---------- */

#define MQTT_STATUS_TOPIC  "shengtu/program3/device/stm32_001/status"

/** OTA 进度上报：脚本每发一窗就等这个确认，丢失的帧由脚本从确认点补发。
 *  只在串口静默时调用（此时没有数据在收），避免 AT 命令与 MQTT 推送互相打架。
 *  本版固件的 AT+MQTTPUB 一律回 ERROR，只能用 AT+MQTTPUBRAW：
 *  ">" 提示后发送定长负载（不能再跟 \r\n，多出的空行会被判 ERROR），响应为 OK。 */
static uint8_t Ota_PublishAck(uint32_t seq)
{
    char payload[24];
    char command[96];
    int length;

    length = snprintf(payload, sizeof(payload), "ota_ack_%lu", (unsigned long)seq);
    (void)snprintf(command, sizeof(command),
                   "AT+MQTTPUBRAW=0,\"" MQTT_STATUS_TOPIC "\",%d,0,0\r\n", length);
    /* Quick 版本：看到响应立刻返回，尽快把串口交还给异步接收，别把脚本
     * 收到确认后马上发来的下一窗数据清掉。
     * QoS 用 0：QoS1 要等 broker 的 PUBACK，实测这个 ESP-AT 固件会卡在发布
     * （后续命令全回 busy p...，十几秒后 +MQTTDISCONNECTED；侥幸回 +MQTTPUB:OK
     * 也会接着收不到订阅消息）。状态消息很小、脚本本来就带超时重试，QoS0 够用。 */
    if (ESP_SendCommandQuick(command, ">", 800U) == 0U)
    {
        (void)ESP_StartAsyncReceive();    /* 无论成败都要恢复异步接收，否则收不到后续帧 */
        return 0U;
    }
    if (ESP_SendCommandQuick(payload, "OK", 3000U) == 0U)
    {
        (void)ESP_StartAsyncReceive();
        return 0U;
    }
    (void)ESP_StartAsyncReceive();        /* Quick 结束已暂停接收，这里恢复异步接收 */
    return 1U;
}

/** OTA 结束结果上报：此时脚本已停发，串口空闲，用 Quick 发送后立刻恢复异步接收。
 *  成功返回 1；失败也恢复接收，不影响后续命令。 */
uint8_t ESP_OtaPublishResult(const char *text)
{
    char command[96];
    int length = (int)strlen(text);

    (void)snprintf(command, sizeof(command),
                   "AT+MQTTPUBRAW=0,\"" MQTT_STATUS_TOPIC "\",%d,0,0\r\n", length);
    /* 实测 121B 的缺口清单在重连后 QoS1 回执可能 >1 s，超时太短会误报 FAIL
     * （负载其实已发出，脚本也收到了）。放宽到 3 s。QoS 已改 0，见 Ota_PublishAck 注释。 */
    if (ESP_SendCommandQuick(command, ">", 3000U) == 0U)
    {
        (void)ESP_StartAsyncReceive();
        return 0U;
    }
    if (ESP_SendCommandQuick(text, "OK", 3000U) == 0U)
    {
        (void)ESP_StartAsyncReceive();
        return 0U;
    }
    (void)ESP_StartAsyncReceive();
    return 1U;
}


/** 找一条完整的 +MQTTSUBRECV 通知：+MQTTSUBRECV:<link>,"<topic>",<len>,<data>\r\n
 *  返回 1 表示找到：start=头起点，dataOffset/dataLen=MQTT 负载位置与长度，end=消费终点。
 *  残条/半条跳过；无完整通知返回 0。 */
static uint8_t Esp_ParseSubrecv(const uint8_t *buf, uint16_t len,
                                uint16_t *start, uint16_t *dataOffset,
                                uint16_t *dataLen, uint16_t *end)
{
    uint16_t i;
    uint16_t p;
    uint32_t value;
    uint16_t digits;

    if (len < 14U) return 0U;
    for (i = 0U; (uint16_t)(i + 14U) <= len; ++i)
    {
        if (memcmp(&buf[i], "+MQTTSUBRECV:", 13U) != 0) continue;

        p = (uint16_t)(i + 13U);
        while ((p < len) && (buf[p] != ',')) ++p;        /* link 号到 ',' */
        if (p >= len) continue;
        ++p;
        while ((p < len) && ((buf[p] == ' ') || (buf[p] == '\r') || (buf[p] == '\n'))) ++p;
        if ((p >= len) || (buf[p] != '"')) continue;     /* 残条：跳过找下一条 */
        ++p;
        while ((p < len) && (buf[p] != '"')) ++p;        /* topic 到闭引号 */
        if (p >= len) continue;
        ++p;
        if ((p >= len) || (buf[p] != ',')) continue;
        ++p;
        value = 0U;
        digits = 0U;
        while ((p < len) && (buf[p] >= '0') && (buf[p] <= '9'))
        {
            value = value * 10U + (uint32_t)(buf[p] - '0');
            ++p;
            ++digits;
        }
        if ((digits == 0U) || (value > 0xFFFEU)) continue;
        if ((p >= len) || (buf[p] != ',')) continue;
        ++p;
        if (((uint32_t)p + value) > (uint32_t)len) continue;   /* 数据区未到齐 */

        *start = i;
        *dataOffset = p;
        *dataLen = (uint16_t)value;
        *end = (uint16_t)(p + value);
        if (((uint16_t)(*end + 1U) < len) && (buf[*end] == '\r') && (buf[*end + 1U] == '\n'))
            *end = (uint16_t)(*end + 2U);
        else if ((*end < len) && (buf[*end] == '\r'))
            *end = (uint16_t)(*end + 1U);
        return 1U;
    }
    return 0U;
}

/** 找一行完整文本（以 \n 结尾），返回行尾后一字节偏移；没有返回 0。 */
static uint16_t Esp_FindLineEnd(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    for (i = 0U; i < len; ++i)
    {
        if (buf[i] == '\n') return (uint16_t)(i + 1U);
    }
    return 0U;
}

/** ESP8266 任务主流程：连接、发布、订阅并接收命令。 */
void AppTask_RunEsp8266(void *argument)
{
    uint8_t mqttReady = 0U;
    uint8_t hasPendingRecord = 0U;
    uint16_t rxLength = 0U;
    const uint8_t *rxBuffer = NULL;
    uint32_t waitIndex;
    uint32_t sntpRetryTicks = 0U;   /* 周期补校计数：掉电重启后首次校时失败时兜底 */
    uint32_t ackSeq = 0U;
    uint32_t ackTryTick = 0U;       /* 上次尝试上报进度的时刻，失败时限频重试 */
    uint32_t rxQuietTick = 0U;      /* 最近一次收到数据的时刻，用于判断总线静默 */
    uint32_t rxWarnTick = 0U;       /* 缓冲溢出诊断打印限频 */
    uint32_t otaDiagTick = 0U;      /* OTA 接收诊断打印限频（每 5 s 一行，仅打印） */
    uint8_t otaDiagCount = 0U;      /* 本次 OTA 已打印的诊断行数，最多 16 行 */
    StorageRecord_t record;

    (void)argument;
    App_Print("[ESP TASK] START\r\n");
    /* 等上电稳定 3 s，500 ms 分片上报心跳 */
    for (waitIndex = 0U; waitIndex < 30U; ++waitIndex)
    {
        Health_Beat();
        osDelay(100U);
    }

    for (;;)
    {
        Health_Beat();
        if (mqttReady == 0U)
        {
            mqttReady = MQTT_ConnectAndSubscribe();
            if (mqttReady == 0U)
            {
                /* 失败才轮换下一个 broker，成功保持当前下标。 */
                mqttBrokerIndex = (uint8_t)((mqttBrokerIndex + 1U) % MQTT_BROKER_CANDIDATE_COUNT);
                App_Print("[ESP TASK] RECONNECT IN 5 SECONDS\r\n");
                /* 重连等待 5 s，500 ms 分片上报心跳 */
                for (waitIndex = 0U;
                     waitIndex < (MQTT_RECONNECT_DELAY_MS / 100U);
                     ++waitIndex)
                {
                    Health_Beat();
                    osDelay(100U);
                }
            }
            continue;
        }

        osDelay(10U);

        /* 首次 SNTP 失败时 MQTT 仍可连；每 60 s 补校一次，期间暂停异步接收。 */
        if (App_IsTimeSynced() == 0U)
        {
            if (sntpRetryTicks == 0U)
            {
                sntpRetryTicks = osKernelGetTickCount();
            }
            if ((uint32_t)(osKernelGetTickCount() - sntpRetryTicks) >= 60000U)
            {
                sntpRetryTicks = osKernelGetTickCount();
                ESP_PauseReceive();
                (void)MQTT_SntpSyncTime();
                (void)ESP_StartAsyncReceive();
            }
        }

        /* ---------- 1. 即时处理 MQTT 数据：只消费已处理字节，接收中断不停 ---------- */
        rxLength = ESP_GetRxLength();
        rxBuffer = ESP_GetRxBuffer();
        if (rxLength > 0U)
        {
            uint16_t subStart = 0U;
            uint16_t subDataOffset = 0U;
            uint16_t subDataLen = 0U;
            uint16_t subEnd = 0U;

            rxQuietTick = osKernelGetTickCount();

            if (Esp_ParseSubrecv(rxBuffer, rxLength, &subStart, &subDataOffset,
                                 &subDataLen, &subEnd) != 0U)
            {
                const uint8_t *frame = &rxBuffer[subDataOffset];
                uint8_t isOta;

                (void)subStart;
                isOta = ESP_BufferContains(frame, subDataLen, "\"type\":\"ota\"");
                /* data 帧不整条打印，避免拖慢接收；start/end 仍打印 */
                if ((isOta == 0U) ||
                    (ESP_BufferContains(frame, subDataLen, "\"cmd\":\"data\"") == 0U))
                {
                    App_Print("[ESP MQTT RX] ");
                    HAL_UART_Transmit(&huart1, (uint8_t *)frame, subDataLen, 1000U);
                    App_Print("\r\n");
                }

                if (mqttReady != 0U)
                {
                    if (isOta != 0U)
                    {
                        (void)App_Ota_HandleFrame(frame, subDataLen);
                        ESP_ConsumeRxBytes(subEnd);
                        continue;      /* 缓冲里可能还有下一条，立即处理 */
                    }
                    else
                    {
                        DeviceCommand_t command = DEVICE_COMMAND_NONE;
                        uint8_t validCommandEnvelope;

                        /* 只接受本设备且类型正确的命令，防止公共 Broker 旧保留消息误触发 */
                        validCommandEnvelope =
                            (ESP_BufferContains(frame, subDataLen, "\"type\":\"command\"") != 0U) &&
                            (ESP_BufferContains(frame, subDataLen, "\"device_id\":\"stm32_001\"") != 0U);

                        if ((validCommandEnvelope != 0U) &&
                            (ESP_BufferContains(frame, subDataLen, "\"command\":\"open_door\"") != 0U))
                            command = DEVICE_COMMAND_OPEN_DOOR;
                        else if ((validCommandEnvelope != 0U) &&
                                 (ESP_BufferContains(frame, subDataLen, "\"command\":\"close_door\"") != 0U))
                            command = DEVICE_COMMAND_CLOSE_DOOR;

                        if (command != DEVICE_COMMAND_NONE)
                        {
                            (void)osMessageQueuePut(DeviceCommandQueueHandle,
                                                    &command, 0U, 0U);
                            App_Print("[ESP MQTT] DEVICE COMMAND QUEUED\r\n");
                        }
                        else
                        {
                            App_Print("[ESP MQTT] INVALID COMMAND IGNORED\r\n");
                        }
                    }
                }
                ESP_ConsumeRxBytes(subEnd);
            }
            else
            {
                /* 非 SUBRECV：普通事件行（WIFI CONNECTED / ready / +MQTTDISCONNECTED 等） */
                uint16_t lineEnd = Esp_FindLineEnd(rxBuffer, rxLength);

                if (lineEnd > 0U)
                {
                    if (ESP_BufferContains(rxBuffer, lineEnd, "WIFI CONNECTED") != 0U)
                        App_Print("[ESP RX] WIFI CONNECTED\r\n");
                    if (ESP_BufferContains(rxBuffer, lineEnd, "WIFI GOT IP") != 0U)
                        App_Print("[ESP RX] WIFI GOT IP\r\n");
                    if (ESP_BufferContains(rxBuffer, lineEnd, "+MQTTDISCONNECTED:") != 0U)
                    {
                        mqttReady = 0U;
                        App_Print("[ESP TASK] MQTT DISCONNECTED, START RECONNECT\r\n");
                    }
                    else if (ESP_BufferContains(rxBuffer, lineEnd, "ready") != 0U)
                    {
                        mqttReady = 0U;
                        App_Print("[ESP TASK] ESP8266 RESTARTED, START RECONNECT\r\n");
                    }
                    ESP_ConsumeRxBytes(lineEnd);
                }
                else if (rxLength >= 900U)
                {
                    /* 缓冲快满且找不到完整帧：头部多半是半截帧，只丢到下一个
                     * "+MQTTSUBRECV:" 帧头之前，保留尾部可解析的数据，别整段清空。 */
                    uint16_t skip = 1U;
                    while ((uint16_t)(skip + 13U) <= rxLength)
                    {
                        if (memcmp(&rxBuffer[skip], "+MQTTSUBRECV:", 13U) == 0) break;
                        ++skip;
                    }
                    if ((uint16_t)(skip + 13U) > rxLength) skip = rxLength;
                    ESP_ConsumeRxBytes(skip);
                    /* 这条分支只在缓冲被塞满时才会走到：限频打一条诊断 */
                    if ((uint32_t)(osKernelGetTickCount() - rxWarnTick) >= 1000U)
                    {
                        char warnLine[72];
                        rxWarnTick = osKernelGetTickCount();
                        (void)snprintf(warnLine, sizeof(warnLine),
                                       "[ESP RX] overflow, skip %u drop %lu ore %lu\r\n",
                                       (unsigned int)skip,
                                       (unsigned long)ESP_GetDropCount(),
                                       (unsigned long)ESP_GetOverrunCount());
                        App_Print(warnLine);
                    }
                }
            }
        }

        /* ---------- 2. 发布排队记录：OTA 接收中或缓冲有数据时延后（AT 命令会清空缓冲） ---------- */
        if ((App_Ota_IsActive() == 0U) && (ESP_GetRxLength() == 0U) &&
            ((hasPendingRecord != 0U) ||
             (osMessageQueueGet(MqttPublishQueueHandle, &record, NULL, 0U) == osOK)))
        {
            hasPendingRecord = 1U;
            if (MQTT_PublishRecord(&record) != 0U)
            {
                hasPendingRecord = 0U;
                (void)ESP_StartAsyncReceive();
            }
            else
            {
                /* 记录留在 record 中，重连后先重发再取下一条 */
                mqttReady = 0U;
                App_Print("[ESP MQTT] RECORD RETAINED FOR RETRY\r\n");
            }
        }

        /* ---------- 3. OTA 进度确认：只由 check 帧（或 start 完成）触发一次，
         *    等串口静默后上报；发完刷新静默时刻，避免占用串口后误判为"已静默"。
         *    静默门限 300 ms、重试间隔 1500 ms：脚本此时停发等确认，串口必然空闲，
         *    避免 AT 命令和 +MQTTSUBRECV 撞车（busy p / OK 被淹没 / 丢帧）。 ---------- */
        if ((mqttReady != 0U) && (App_Ota_IsActive() != 0U) && (ESP_GetRxLength() == 0U) &&
            ((uint32_t)(osKernelGetTickCount() - rxQuietTick) >= 300U) &&
            ((uint32_t)(osKernelGetTickCount() - ackTryTick) >= 1500U) &&
            (App_Ota_TakeAck(&ackSeq) != 0U))
        {
            ackTryTick = osKernelGetTickCount();
            if (Ota_PublishAck(ackSeq) != 0U)
            {
                rxQuietTick = osKernelGetTickCount();
                App_Print("[OTA] ack sent\r\n");
            }
            else
            {
                rxQuietTick = osKernelGetTickCount();
                /* 现在只有 start 完成才会置待发确认（数据流期间设备不回任何消息），
                 * 脚本收到确认前不会发数据，失败后 1.5 s 重试是安全的。 */
                App_Ota_MarkAckPending();
                App_Print("[OTA] ack FAIL, retry\r\n");
            }
        }

        /* ---------- 4. 诊断打印（只读计数，不改任何逻辑）：OTA 期间每 5 s 一行
         *    total 增量 = 这 5 s 里 ESP 往 USART2 吐了多少字节（每帧约 250B，6.7 帧/s 约 1.6KB/5s）
         *    total 不动  → ESP 压根没吐字节（下行断在 ESP/broker 侧）
         *    cr1 的 0x20 位=RXNEIE，st=1 表示 HAL 处于 BUSY_RX；这两项异常说明接收没开起来 ---------- */
        if (App_Ota_IsActive() != 0U)
        {
            if ((uint32_t)(osKernelGetTickCount() - otaDiagTick) >= 5000U)
            {
                char diagLine[96];
                otaDiagTick = osKernelGetTickCount();
                ++otaDiagCount;
                if (otaDiagCount <= 16U)
                {
                    (void)snprintf(diagLine, sizeof(diagLine),
                                   "[OTA DIAG] rxlen=%u total=%lu drop=%lu ore=%lu st=%02X cr1=%04X sr=%04X\r\n",
                                   (unsigned int)ESP_GetRxLength(),
                                   (unsigned long)ESP_GetRxTotalBytes(),
                                   (unsigned long)ESP_GetDropCount(),
                                   (unsigned long)ESP_GetOverrunCount(),
                                   (unsigned int)ESP_GetHalRxState(),
                                   (unsigned int)ESP_GetUsartCr1(),
                                   (unsigned int)ESP_GetUsartSr());
                    App_Print(diagLine);
                }
            }
        }
        else
        {
            otaDiagCount = 0U;
        }
    }
}

/** 重写 BSP 的弱钩子：AT 等待期间继续上报 ESP 任务心跳。 */
void ESP_OnWaitTick(void)
{
    Health_Beat();
}
```


#### Core/Inc/app_ota.h  (32 行)

> App_Ota_* 接口声明

```c
/**
 * @file app_ota.h
 * @brief APP 侧 OTA：接收固件分包、写 W25Q64、校验后置标志并复位。
 */
#ifndef APP_OTA_H
#define APP_OTA_H

#include <stdint.h>

/** App_Ota_HandleFrame 返回值 */
#define OTA_FRAME_IGNORED  0U   /* 未处理或处理失败 */
#define OTA_FRAME_OK       1U   /* 已处理 */

/** 收到一帧 OTA 命令（已确认是本设备 JSON）。返回 OTA_FRAME_*。 */
uint8_t App_Ota_HandleFrame(const uint8_t *frame, uint16_t length);

/** 置位"待上报进度"：脚本发完一窗发 check 帧时调用，由 ESP 任务立即回 ota_ack_<seq>。 */
void App_Ota_RequestAck(void);

/** 取出待上报的接收进度（已写入的下一帧序号）；无请求返回 0。 */
uint8_t App_Ota_TakeAck(uint32_t *seq);

/** 进度上报失败后重新置位，下个周期再试。 */
void App_Ota_MarkAckPending(void);

/** OTA 接收进行中（收到 start 后、end 完成或失败前）：期间禁止发 AT 命令，避免打断接收。 */
uint8_t App_Ota_IsActive(void);

/** APP 启动后调用：若标志为 TESTING，则确认升级成功（置 CONFIRMED）。 */
void App_Ota_ConfirmBoot(void);

#endif /* APP_OTA_H */
```


#### Core/Inc/app_esp8266.h  (18 行)

> ESP_OtaPublishResult 等接口声明

```c
/**
 * @file app_esp8266.h
 * @brief ESP8266 MQTT 业务：连接、发布、命令订阅（由 ESP8266Task 调用）。
 * @details USART2：PA2(TX)->ESP_RXD，PA3(RX)->ESP_TXD；调试日志走 USART1(PA9/PA10)。
 */
#ifndef APP_ESP8266_H
#define APP_ESP8266_H

#include <stdint.h>

/** 运行 ESP8266 任务：连接 MQTT、发布追溯记录并接收控制命令。 */
void AppTask_RunEsp8266(void *argument);

/** OTA 结束时在 status 主题发一条结果文本（"ota_done" / "ota_err_xxx"），
 *  仅在所有数据帧收完后调用（此时脚本已停发、串口空闲）。成功返回 1。 */
uint8_t ESP_OtaPublishResult(const char *text);

#endif /* APP_ESP8266_H */
```


#### Core/Inc/ota_common.h  (44 行)

> OTA 公共协议（与 Bootloader 下同名文件一致）

```c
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
```


### 04 · APP · 业务模块（遥测 / 存储 / 传感器 / RFID / 轨迹）


#### Core/Src/app_common.c  (135 行)

> 公共工具：App_Print 等

```c
/**
 * @file app_common.c
 * @brief 公共工具：串口日志、SNTP 校时与本地 tick 守时。
 * @details 无 RTC：联网时 SNTP 校正基准，断网后按 tick 单调累加；公历换算自行实现。
 */
#include "app_common.h"
#include "app_config.h"
#include "usart.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* 时间基准：baseEpochSec 为校时时刻的 Unix 秒，baseTickMs 为当时的 HAL_GetTick()；
 * 当前时间 = baseEpochSec + (HAL_GetTick() - baseTickMs) / 1000，uint32 减法兼容 tick 回绕。 */
static int64_t  s_baseEpochSec = 0;
static uint32_t s_baseTickMs    = 0U;
static uint8_t  s_baseInit      = 0U;
static uint8_t  s_timeSynced    = 0U;

/* 公历 <-> 1970-01-01 起的天数（Howard Hinnant 算法，纯整数、无闰年查表） */
static int32_t App_DaysFromCivil(int y, unsigned m, unsigned d)
{
    y -= (m <= 2U);
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153U * (m + (m > 2U ? -3U : 9U)) + 2U) / 5U + d - 1U;
    const unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return era * 146097 + (int)doe - 719468;
}

static void App_CivilFromDays(int32_t z, int *year, unsigned *month, unsigned *day)
{
    z += 719468;
    const int era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int y = (int)yoe + era * 400;
    const unsigned doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    const unsigned mp = (5U * doy + 2U) / 153U;
    const unsigned d = doy - (153U * mp + 2U) / 5U + 1U;
    const unsigned m = mp + (mp < 10U ? 3U : -9U);
    *year = y + (m <= 2U);
    *month = m;
    *day = d;
}

static int64_t App_MakeEpoch(int y, unsigned mo, unsigned d,
                             unsigned h, unsigned mi, unsigned se)
{
    return (int64_t)App_DaysFromCivil(y, mo, d) * 86400LL
           + (int64_t)h * 3600LL + (int64_t)mi * 60LL + (int64_t)se;
}

/* 首次使用时用配置里的固定时间建立基准，之后由 tick 推进 */
static void App_EnsureBase(void)
{
    int y = 2026, mo = 9, d = 15, h = 12, mi = 0, se = 0;
    if (s_baseInit == 0U)
    {
        (void)sscanf(APP_FIXED_TIMESTAMP, "%d-%d-%d %d:%d:%d",
                     &y, &mo, &d, &h, &mi, &se);
        s_baseEpochSec = App_MakeEpoch(y, (unsigned)mo, (unsigned)d,
                                       (unsigned)h, (unsigned)mi, (unsigned)se);
        s_baseTickMs = HAL_GetTick();
        s_baseInit = 1U;
    }
}

void App_Print(const char *text)
{
    /* 日志整串一次发出 */
    HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 1000U);
}

/** CRC32：逐位计算，多项式 0xEDB88320。 */
uint32_t App_Crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t bit;

    for (i = 0U; i < length; ++i)
    {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; ++bit)
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}

void App_SetNetworkTime(uint16_t year,  uint8_t month,  uint8_t day,
                        uint8_t hour,   uint8_t minute, uint8_t second)
{
    /* 用网络时间重设基准，tick 从现在重新起算 */
    s_baseEpochSec = App_MakeEpoch((int)year, month, day, hour, minute, second);
    s_baseTickMs = HAL_GetTick();
    s_baseInit = 1U;
    s_timeSynced = 1U;
}

uint8_t App_IsTimeSynced(void)
{
    return s_timeSynced;
}

void App_CopyFixedTime(char timestamp[20])
{
    int64_t nowSec;
    int32_t days;
    int32_t secOfDay;
    int year;
    unsigned month, day, hour, minute, second;

    App_EnsureBase();

    /* 基准秒 + 开机以来整秒偏移 */
    nowSec = s_baseEpochSec + (int64_t)((HAL_GetTick() - s_baseTickMs) / 1000U);

    days = (int32_t)(nowSec / 86400LL);
    secOfDay = (int32_t)(nowSec % 86400LL);
    if (secOfDay < 0)
    {
        secOfDay += 86400;
        days -= 1;
    }

    App_CivilFromDays(days, &year, &month, &day);
    hour = (unsigned)(secOfDay / 3600);
    minute = (unsigned)((secOfDay % 3600) / 60);
    second = (unsigned)(secOfDay % 60);

    (void)snprintf(timestamp, 20,
                   "%04d-%02u-%02u %02u:%02u:%02u",
                   year, month, day, hour, minute, second);
}
```


#### Core/Src/app_health.c  (151 行)

> 心跳与健康状态维护

```c
/**
 * @file app_health.c
 * @brief 健康监测任务：心跳巡检、3 s 失联判定、IWDG 喂狗、栈高水位打印。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_KeyLedBuzzer.h"
#include "iwdg.h"
#include <stdio.h>
#include <string.h>

/* RTOS 对象（定义在 freertos.c） */
extern osThreadId_t ESP8266TaskHandle;
extern osThreadId_t SensorTaskHandle;
extern osThreadId_t RfidTaskHandle;
extern osThreadId_t TraceTaskHandle;
extern osThreadId_t StorageTaskHandle;
extern osThreadId_t HealthTaskHandle;

/* 心跳表：静态存句柄变量地址，无需初始化函数 */
typedef struct
{
    osThreadId_t *handle;
    uint32_t lastTick;
    uint8_t alive;                /* 上次巡检结论：1=正常，0=失联 */
} TaskHeartbeat_t;

static TaskHeartbeat_t healthTable[] =
{
    { &ESP8266TaskHandle, 0U, 1U },
    { &SensorTaskHandle,  0U, 1U },
    { &RfidTaskHandle,    0U, 1U },
    { &TraceTaskHandle,   0U, 1U },
    { &StorageTaskHandle, 0U, 1U }
};

#define HEALTH_ROW_COUNT (sizeof(healthTable) / sizeof(healthTable[0]))

void Health_Beat(void)
{
    osThreadId_t self = osThreadGetId();
    uint32_t index;

    for (index = 0U; index < HEALTH_ROW_COUNT; ++index)
    {
        if (*healthTable[index].handle == self)
        {
            healthTable[index].lastTick = osKernelGetTickCount();
            return;
        }
    }
}

/* 打印全部 6 个任务的栈高水位：返回"历史剩余最小值"，单位 word，乘 4 得字节。 */
static void App_PrintStackWatermarks(void)
{
    static const char * const names[6] =
    {
        "ESP8266Task", "SensorTask", "RfidTask",
        "TraceTask", "StorageTask", "HealthTask"
    };
    osThreadId_t * const handles[6] =
    {
        &ESP8266TaskHandle, &SensorTaskHandle, &RfidTaskHandle,
        &TraceTaskHandle, &StorageTaskHandle, &HealthTaskHandle
    };
    uint32_t index;
    char line[96];

    App_Print("[HWM] stack high-water mark (min free, bytes):\r\n");
    for (index = 0U; index < 6U; ++index)
    {
        uint32_t remainWords = 0U;
        if (*handles[index] != NULL)
        {
            remainWords = uxTaskGetStackHighWaterMark(*handles[index]);
        }
        (void)snprintf(line, sizeof(line), "[HWM] %-13s %5lu B free\r\n",
                       names[index], (unsigned long)(remainWords * 4U));
        App_Print(line);
    }
}

void AppTask_RunHealth(void *argument)
{
    uint32_t checkElapsedMs = 0U;
    uint32_t hwmElapsedMs = 0U;
    uint32_t index;
    char message[96];

    (void)argument;
    StatusIndicator_Init();
    App_Print("\r\n[SYS] Traceability terminal START\r\n");
    for (;;)
    {
        StatusIndicator_Process();
        osDelay(20U);
        checkElapsedMs += 20U;
        hwmElapsedMs += 20U;

        /* 每 5 s 打印栈高水位 */
        if (hwmElapsedMs >= 5000U)
        {
            hwmElapsedMs = 0U;
            App_PrintStackWatermarks();
        }

        /* 任一任务心跳超时就停止喂狗，IWDG 约 4 s 复位 */
        if (checkElapsedMs >= HEALTH_CHECK_PERIOD_MS)
        {
            uint32_t now = osKernelGetTickCount();
            uint8_t allAlive = 1U;

            checkElapsedMs = 0U;
            for (index = 0U; index < HEALTH_ROW_COUNT; ++index)
            {
                TaskHeartbeat_t *row = &healthTable[index];
                osThreadId_t handle = *row->handle;
                uint32_t ageMs;

                if (handle == NULL) continue;   /* 任务没创建成功，不参与判定 */
                ageMs = now - row->lastTick;

                if (ageMs > HEALTH_TIMEOUT_MS)
                {
                    allAlive = 0U;
                    if (row->alive != 0U)
                    {
                        row->alive = 0U;
                        (void)snprintf(message, sizeof(message),
                                       "[Health] %s heartbeat LOST %lums, stop feeding watchdog\r\n",
                                       osThreadGetName(handle), (unsigned long)ageMs);
                        App_Print(message);
                    }
                }
                else if (row->alive == 0U)
                {
                    row->alive = 1U;
                    (void)snprintf(message, sizeof(message), "[Health] %s heartbeat recovered\r\n",
                                   osThreadGetName(handle));
                    App_Print(message);
                }
            }
            if (allAlive != 0U) HAL_IWDG_Refresh(&hiwdg);
        }
    }
}
```


#### Core/Src/app_storage.c  (298 行)

> 存储任务：W25Q64 数据暂存（与 OTA 共用 SpiMutexHandle）

```c
/**
 * @file app_storage.c
 * @brief 存储任务：W25Q64 落盘、回读校验、断网补发。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "app_common.h"
#include "cmsis_os2.h"
#include "bsp_w25qxx.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMutexId_t SpiMutexHandle;
extern osMessageQueueId_t MqttPublishQueueHandle;
extern osMessageQueueId_t StorageCommandQueueHandle;
extern osMessageQueueId_t StorageQueueHandle;

static uint32_t nextWriteSlot = STORAGE_LOG_SLOT_COUNT;
static uint32_t nextRecordSequence = 1U;
static uint8_t storageHasPending;
static uint8_t pendingQueued[STORAGE_LOG_SLOT_COUNT];

static uint8_t StorageCache_ReadSlot(uint32_t slot, uint8_t *marker,
                                     StorageRecord_t *record)
{
    uint8_t header[10];
    uint32_t address = STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE;
    uint32_t magic;
    uint16_t length;
    uint32_t sequence;
    uint32_t expectedCrc;
    uint32_t actualCrc;
    uint8_t crcData[4U + sizeof(StorageRecord_t)];

    if (W25QXX_Read(address, marker, 1U) == 0U) return 0U;
    if (*marker == 0xFFU) return 1U;
    if ((*marker != SLOT_PENDING) && (*marker != SLOT_SENT)) return 0U;
    if (W25QXX_Read(address + SLOT_MAGIC_OFFSET, header, sizeof(header)) == 0U) return 0U;
    memcpy(&magic, &header[0], sizeof(magic));
    memcpy(&length, &header[4], sizeof(length));
    memcpy(&sequence, &header[6], sizeof(sequence));
    if ((magic != SLOT_MAGIC) || (length != sizeof(StorageRecord_t))) return 0U;
    if (W25QXX_Read(address + SLOT_RECORD_OFFSET, (uint8_t *)record, length) == 0U) return 0U;
    memcpy(&crcData[0], &sequence, sizeof(sequence));
    memcpy(&crcData[4], record, sizeof(StorageRecord_t));
    if (W25QXX_Read(address + SLOT_CRC_OFFSET, (uint8_t *)&expectedCrc,
                    sizeof(expectedCrc)) == 0U) return 0U;
    actualCrc = App_Crc32(crcData, sizeof(crcData));
    return (actualCrc == expectedCrc && record->sequence == sequence) ? 1U : 0U;
}

static void StorageCache_QueueUnqueuedPending(void)
{
    uint32_t slot;
    uint8_t marker;
    StorageRecord_t record;

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
    {
        if (pendingQueued[slot] != 0U) continue;
        if ((StorageCache_ReadSlot(slot, &marker, &record) != 0U) &&
            (marker == SLOT_PENDING) &&
            (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 0U) == osOK))
            pendingQueued[slot] = 1U;
    }
}

/* 启动扫描恢复 pending 队列与下一个空槽 */
static void StorageCache_ScanOnBoot(void)
{
    uint32_t slot;
    uint8_t marker;
    uint8_t slotData[STORAGE_LOG_SLOT_SIZE];
    StorageRecord_t record;
    nextWriteSlot = STORAGE_LOG_SLOT_COUNT;
    nextRecordSequence = 1U;
    storageHasPending = 0U;
    memset(pendingQueued, 0, sizeof(pendingQueued));

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
    {
        if (W25QXX_Read(STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE,
                        slotData, sizeof(slotData)) == 0U) continue;
        marker = slotData[SLOT_MARKER_OFFSET];
        if (marker == 0xFFU)
        {
            uint16_t i;
            uint8_t blank = 1U;
            for (i = 0U; i < sizeof(slotData); ++i)
            {
                if (slotData[i] != 0xFFU) { blank = 0U; break; }
            }
            if ((blank != 0U) && (nextWriteSlot == STORAGE_LOG_SLOT_COUNT))
                nextWriteSlot = slot;
            continue;
        }
        if (StorageCache_ReadSlot(slot, &marker, &record) == 0U)
        {
            App_Print("[STORAGE] Invalid slot detected, skip\r\n");
            continue;
        }
        if (marker == SLOT_PENDING)
        {
            storageHasPending = 1U;
            if (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 0U) == osOK)
                pendingQueued[slot] = 1U;
        }
        if (record.sequence >= nextRecordSequence)
            nextRecordSequence = record.sequence + 1U;
    }
}

/* 写入并回读校验通过后才交给 MQTT */
static uint8_t StorageCache_WritePending(const StorageRecord_t *record)
{
    uint8_t buffer[STORAGE_LOG_SLOT_SIZE];
    uint32_t magic = SLOT_MAGIC;
    uint16_t length = sizeof(StorageRecord_t);
    uint32_t crc;
    uint32_t address;
    uint32_t slot;
    StorageRecord_t verifyRecord;
    uint8_t marker;

    if (nextWriteSlot >= STORAGE_LOG_SLOT_COUNT)
    {
        uint8_t hasLivePending = 0U;
        for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
        {
            if ((StorageCache_ReadSlot(slot, &marker, &verifyRecord) != 0U) &&
                (marker == SLOT_PENDING))
            {
                hasLivePending = 1U;
                break;
            }
        }
        if (hasLivePending != 0U)
        {
            App_Print("[STORAGE] Cache full with pending records, overwrite rejected\r\n");
            return 0U;
        }
        if (W25QXX_EraseSector(STORAGE_LOG_BASE_ADDRESS) == 0U) return 0U;
        nextWriteSlot = 0U;
        memset(pendingQueued, 0, sizeof(pendingQueued));
    }

    memset(buffer, 0xFF, sizeof(buffer));
    memcpy(&buffer[SLOT_MAGIC_OFFSET], &magic, sizeof(magic));
    memcpy(&buffer[SLOT_LENGTH_OFFSET], &length, sizeof(length));
    memcpy(&buffer[SLOT_SEQUENCE_OFFSET], &record->sequence, sizeof(record->sequence));
    memcpy(&buffer[SLOT_RECORD_OFFSET], record, sizeof(*record));
    {
        uint8_t crcData[4U + sizeof(StorageRecord_t)];
        memcpy(&crcData[0], &record->sequence, sizeof(record->sequence));
        memcpy(&crcData[4], record, sizeof(*record));
        crc = App_Crc32(crcData, sizeof(crcData));
    }
    memcpy(&buffer[SLOT_CRC_OFFSET], &crc, sizeof(crc));
    address = STORAGE_LOG_BASE_ADDRESS + nextWriteSlot * STORAGE_LOG_SLOT_SIZE;
    if (W25QXX_PageProgram(address + SLOT_MAGIC_OFFSET, &buffer[SLOT_MAGIC_OFFSET],
                           (uint16_t)(SLOT_CRC_OFFSET + sizeof(crc) - SLOT_MAGIC_OFFSET)) == 0U)
    {
        App_Print("[STORAGE] Slot body write FAIL\r\n");
        return 0U;
    }
    marker = SLOT_PENDING;
    if (W25QXX_PageProgram(address, &marker, 1U) == 0U)
    {
        App_Print("[STORAGE] Marker program FAIL\r\n");
        return 0U;
    }
    if (StorageCache_ReadSlot(nextWriteSlot, &marker, &verifyRecord) == 0U)
    {
        App_Print("[STORAGE] Readback invalid (magic/crc)\r\n");
        return 0U;
    }
    if ((marker != SLOT_PENDING) || (verifyRecord.sequence != record->sequence))
    {
        App_Print("[STORAGE] Readback mismatch\r\n");
        return 0U;
    }
    ++nextWriteSlot;
    storageHasPending = 1U;
    return 1U;
}

static void StorageCache_MarkSent(uint32_t sequence)
{
    uint32_t slot;
    StorageRecord_t rec;
    uint8_t marker;
    uint8_t matched = 0U;
    uint8_t markFailed = 0U;

    for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; slot++)
    {
        if (StorageCache_ReadSlot(slot, &marker, &rec) == 0U) continue;
        if ((marker == SLOT_PENDING) && (rec.sequence == sequence))
        {
            uint8_t sent = SLOT_SENT;
            matched = 1U;
            if (W25QXX_PageProgram(STORAGE_LOG_BASE_ADDRESS + slot * STORAGE_LOG_SLOT_SIZE,
                                   &sent, 1U) == 0U)
            {
                App_Print("[STORAGE] sent flag update FAIL, will resend after reboot\r\n");
                markFailed = 1U;
            }
        }
    }
    if ((matched != 0U) && (markFailed == 0U))
    {
        storageHasPending = 0U;
        for (slot = 0U; slot < STORAGE_LOG_SLOT_COUNT; ++slot)
        {
            if ((StorageCache_ReadSlot(slot, &marker, &rec) != 0U) &&
                (marker == SLOT_PENDING))
            {
                storageHasPending = 1U;
            }
        }
        if (storageHasPending == 0U) memset(pendingQueued, 0, sizeof(pendingQueued));
        else StorageCache_QueueUnqueuedPending();
    }
}

void AppTask_RunStorage(void *argument)
{
    StorageRecord_t record;
    StorageCommand_t command;
    uint8_t jedecMfr;
    uint8_t jedecType;
    uint8_t jedecCap;
    char diag[64];

    (void)argument;
    (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
    W25QXX_Init();
    if (W25QXX_ReadJedecId(&jedecMfr, &jedecType, &jedecCap) != 0U)
    {
        (void)snprintf(diag, sizeof(diag), "[SYS] W25Q64 JEDEC ID: %02X %02X %02X\r\n",
                       (unsigned int)jedecMfr, (unsigned int)jedecType, (unsigned int)jedecCap);
    }
    else
    {
        (void)strcpy(diag, "[SYS] W25Q64 JEDEC ID read FAIL\r\n");
    }
    App_Print(diag);
    StorageCache_ScanOnBoot();
    (void)osMutexRelease(SpiMutexHandle);
    App_Print("[SYS] W25Q64 storage task init OK\r\n");
    for (;;)
    {
        Health_Beat();
        if (osMessageQueueGet(StorageCommandQueueHandle, &command, NULL, 0U) == osOK)
        {
            (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
            if (command.type == STORAGE_COMMAND_MARK_SENT)
                StorageCache_MarkSent(command.sequence);
            (void)osMutexRelease(SpiMutexHandle);
        }
        else if (osMessageQueueGet(StorageQueueHandle, &record, NULL, 20U) == osOK)
        {
            uint8_t stored;
            record.sequence = nextRecordSequence++;
            (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
            stored = StorageCache_WritePending(&record);
            if (stored != 0U)
            {
                pendingQueued[nextWriteSlot - 1U] = 0U;
            }
            (void)osMutexRelease(SpiMutexHandle);
            if (stored != 0U)
            {
                if (osMessageQueuePut(MqttPublishQueueHandle, &record, 0U, 1000U) == osOK)
                {
                    pendingQueued[nextWriteSlot - 1U] = 1U;
                    App_Print("[STORAGE] Flash verify OK, record queued to MQTT\r\n");
                }
                else
                    App_Print("[STORAGE] Record saved, MQTT queue full, resend after reboot\r\n");
            }
            else
            {
                --nextRecordSequence;   /* 写失败，回收本次序号，避免空洞 */
                App_Print("[STORAGE] Record NOT saved, publish not allowed\r\n");
            }
        }
    }
}

void StorageTask_HandleCommand(const StorageCommand_t *command)
{
    if ((command != NULL) && (StorageCommandQueueHandle != NULL))
        (void)osMessageQueuePut(StorageCommandQueueHandle, command, 0U, 0U);
}
```


#### Core/Src/app_sensor.c  (118 行)

> 传感器采集业务

```c
/**
 * @file app_sensor.c
 * @brief 采集任务：收到 SensorReadySem 后采快照（重量/温湿度/测距），做超标告警并投递。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_KeyLedBuzzer.h"
#include "bsp_dht11.h"
#include "bsp_hc_sr04.h"
#include "bsp_hx711.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osSemaphoreId_t SensorReadySemHandle;
extern osMessageQueueId_t SensorDataQueueHandle;

/* 环境超标报警：GSP 常温库 10~30°C / 35%~75%RH，判据用 ×10 定点数，超限调 StatusIndicator_Alarm()。 */
static void App_CheckEnvironmentAlarm(int16_t temperature10, int16_t humidity10)
{
    if ((temperature10 < ENV_TEMP_LOW_10) || (temperature10 > ENV_TEMP_HIGH_10) ||
        (humidity10 < ENV_HUMI_LOW_10) || (humidity10 > ENV_HUMI_HIGH_10))
    {
        char message[160];
        int32_t temp10 = (int32_t)temperature10;
        int32_t humi10 = (int32_t)humidity10;
        (void)snprintf(message, sizeof(message),
            "[ALARM] Temp/RH out of range temperature=%ld.%ldC humidity=%ld.%ld%% (normal 10~30C/35~75%%RH)\r\n",
            (long)(temp10 / 10L), (long)(temp10 % 10L),
            (long)(humi10 / 10L), (long)(humi10 % 10L));
        App_Print(message);
        StatusIndicator_Alarm();
    }
}

void AppTask_RunSensor(void *argument)
{
    SensorData_t data;
    DHT11_Data_t dht;
    uint32_t distance;
    (void)argument;
    float weight;
    uint8_t attempt;
    HCSR04_Init();
    HX711_Init();
    DHT11_Init();
    App_Print("[SYS] Sensor task init OK\r\n");

    for (;;)
    {
        /* 等待 TraceTask 的就绪信号，500 ms 切片以便期间上报心跳 */
        Health_Beat();
        while (osSemaphoreAcquire(SensorReadySemHandle, 500U) != osOK)
        {
            Health_Beat();
        }
        memset(&data, 0, sizeof(data));
        App_CopyFixedTime(data.timestamp);

        /* 等机械振动衰减后再判断重量是否稳定 */
        osDelay(SCALE_SETTLE_TIME_MS);
        for (attempt = 0U; attempt < WEIGHT_READ_RETRY_COUNT; ++attempt)
        {
            /* 单次稳定称重最坏要 1.3 s，循环内补心跳，避免被判失联 */
            Health_Beat();
            if (HX711_ReadStableWeightGram(&weight) != 0U)
            {
                break;
            }
            App_Print("[FLOW] HX711 weight abnormal, keep off the scale, re-measuring\r\n");
            osDelay(200U);
        }
        if (attempt >= WEIGHT_READ_RETRY_COUNT)
        {
            App_Print("[FLOW] HX711 failed 3 times, sampling cancelled\r\n");
            continue;
        }
        data.weight = weight;
        App_Print("[FLOW] HX711 stable weight OK\r\n");

        /* DHT11 读真实值；读失败时用固定兜底值，避免流程卡死 */
        if (DHT11_Read(&dht) == 0U)
        {
            App_Print("[FLOW] DHT11 read FAIL, using fallback temp/RH\r\n");
            data.temperature = DHT11_FALLBACK_TEMPERATURE_10;
            data.humidity = DHT11_FALLBACK_HUMIDITY_10;
        }
        else
        {
            data.temperature = (int16_t)(dht.temperatureInteger * 10 + dht.temperatureDecimal);
            data.humidity = (int16_t)(dht.humidityInteger * 10 + dht.humidityDecimal);
            App_Print("[FLOW] DHT11 temp/RH read OK\r\n");
        }

        /* 环境超标时报警 */
        App_CheckEnvironmentAlarm(data.temperature, data.humidity);

#if (HCSR04_TEST_BYPASS != 0)
        /* 临时旁路：无超声波硬件，固定按 10cm 判为瓶子在位，保证快照能入队 */
        (void)distance;
        data.distanceCm = 10U;
        data.bottlePresent = 1U;
#else
        if (HCSR04_ReadMedianDistanceCm(&distance) == 0U)
        {
            App_Print("[FLOW] Distance check FAIL\r\n");
            continue;
        }
        data.distanceCm = (uint16_t)distance;
        data.bottlePresent = (distance <= BOTTLE_DETECT_DISTANCE_CM) ? 1U : 0U;
#endif
        /* 快照交给 TraceTask */
        if (osMessageQueuePut(SensorDataQueueHandle, &data, 0U, 0U) == osOK)
            App_Print("[FLOW] Sensor data enqueued OK\r\n");
    }
}
```


#### Core/Src/app_rfid.c  (95 行)

> RFID 读卡业务

```c
/**
 * @file app_rfid.c
 * @brief RFID 读卡任务：周期轮询 RC522，产生刷卡事件投递 RfidEventQueue。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_rc522.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMutexId_t SpiMutexHandle;
extern osMessageQueueId_t RfidEventQueueHandle;

/* 同卡冷却：防止接触抖动反复上报 */
#define RFID_SAME_CARD_COOLDOWN_MS 1000U

static void App_FormatUid(char *text, size_t textSize, const uint8_t uid[4])
{
    (void)snprintf(text, textSize, "%02X%02X%02X%02X", uid[0], uid[1], uid[2], uid[3]);
}

void AppTask_RunRfid(void *argument)
{
    (void)argument;

    uint8_t uid[4], lastUid[4] = {0U};
    uint8_t hasLastUid = 0U;
    uint32_t lastReportTick = 0U;
    uint32_t nowTick;
    RfidEvent_t event;
    RC522_CardType_t cardType;
    RC522_Status_t status;
    uint8_t version = 0U;
    char message[96];

    /* 初始化 RC522 期间独占 SPI 总线 */
    (void)osMutexAcquire(SpiMutexHandle, osWaitForever);
    status = (RC522_Init() != 0U) ? RC522_STATUS_OK : RC522_STATUS_ERROR;
    if (status != RC522_STATUS_OK)
    {
        version = RC522_ReadVersion();
    }
    (void)osMutexRelease(SpiMutexHandle);
    if (status == RC522_STATUS_OK)
    {
        App_Print("[SYS] RC522 init OK\r\n");
    }
    else
    {
        (void)snprintf(message, sizeof(message),
                       "[SYS] RC522 init FAIL, version=0x%02X\r\n", version);
        App_Print(message);
    }

    for (;;)
    {
        Health_Beat();
        if (osMutexAcquire(SpiMutexHandle, 100U) == osOK)
        {
            status = RC522_ReadCard(uid, &cardType);
            (void)osMutexRelease(SpiMutexHandle);
        }
        else status = RC522_STATUS_ERROR;
        if (status == RC522_STATUS_NO_CARD) hasLastUid = 0U;
        else if ((status == RC522_STATUS_OK) && ((hasLastUid == 0U) || (memcmp(uid, lastUid, 4U) != 0)))
        {
            nowTick = osKernelGetTickCount();
            /* 冷却期内同 UID 忽略 */
            if ((memcmp(uid, lastUid, 4U) == 0) && ((nowTick - lastReportTick) < RFID_SAME_CARD_COOLDOWN_MS))
            {
                osDelay(100U);
                continue;
            }
            memcpy(lastUid, uid, 4U);
            hasLastUid = 1U;
            lastReportTick = nowTick;
            memset(&event, 0, sizeof(event));
            App_FormatUid(event.cardId, sizeof(event.cardId), uid);
            event.cardType = (uint8_t)cardType;
            /* 只投递事件，业务状态由 TraceTask 处理 */
            if (osMessageQueuePut(RfidEventQueueHandle, &event, 0U, 0U) == osOK)
            {
                const char *typeText = (cardType == RC522_CARD_OPERATOR) ? "Operator card recognized" :
                                       (cardType == RC522_CARD_REAGENT) ? "Reagent bottle card recognized" :
                                       "Unregistered card ignored";
                (void)snprintf(message, sizeof(message), "[FLOW] %s, UID=%s\r\n", typeText, event.cardId);
                App_Print(message);
            }
        }
        osDelay(100U);
    }
}
```


#### Core/Src/app_trace.c  (304 行)

> 轨迹/定位数据业务

```c
/**
 * @file app_trace.c
 * @brief 追溯状态机任务：消费卡事件/传感器数据/命令，驱动八态领用归还流程，
 *        生成记录投递 StorageQueue，并操作舵机。
 */
#include "app_tasks.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "bsp_servo.h"
#include "bsp_hc_sr04.h"
#include "bsp_rc522.h"
#include "bsp_dht11.h"
#include <stdio.h>
#include <string.h>

/* 本任务使用的 RTOS 对象（定义在 freertos.c） */
extern osMessageQueueId_t RfidEventQueueHandle;
extern osMessageQueueId_t SensorDataQueueHandle;
extern osMessageQueueId_t StorageQueueHandle;
extern osMessageQueueId_t DeviceCommandQueueHandle;
extern osSemaphoreId_t SensorReadySemHandle;

static void App_PrintRecord(const StorageRecord_t *record)
{
    char message[240];
    int32_t temperature10 = record->sensorData.temperature;   /* 已是 ×10 定点数 */
    int32_t humidity10 = record->sensorData.humidity;         /* 已是 ×10 定点数 */
    int32_t weightBefore10 = (int32_t)(record->weightBefore * 10.0f);
    int32_t weightAfter10 = (int32_t)(record->weightAfter * 10.0f);
    int32_t weightDelta10 = (int32_t)(record->weightDelta * 10.0f);

    (void)snprintf(message, sizeof(message),
                   "[REC] operator=%s reagent=%s time=%s "
                   "before=%ld.%ldg after=%ld.%ldg used=%ld.%ldg "
                   "temperature=%ld.%ldC humidity=%ld.%ld%% distance=%ucm\r\n",
                   record->operatorId, record->reagentId, record->sensorData.timestamp,
                   (long)(weightBefore10 / 10L),
                   (long)(weightBefore10 >= 0 ? weightBefore10 % 10L : -(weightBefore10 % 10L)),
                   (long)(weightAfter10 / 10L),
                   (long)(weightAfter10 >= 0 ? weightAfter10 % 10L : -(weightAfter10 % 10L)),
                   (long)(weightDelta10 / 10L),
                   (long)(weightDelta10 >= 0 ? weightDelta10 % 10L : -(weightDelta10 % 10L)),
                   (long)(temperature10 / 10L), (long)(temperature10 % 10L),
                   (long)(humidity10 / 10L), (long)(humidity10 % 10L),
                   record->sensorData.distanceCm);
    App_Print(message);
}

static void App_PrintWeight(const char *label, float weight)
{
    char message[96];
    int32_t weight10 = (int32_t)(weight * 10.0f);

    (void)snprintf(message, sizeof(message),
                   "[FLOW] %s: %ld.%ldg\r\n", label,
                   (long)(weight10 / 10L),
                   (long)(weight10 >= 0 ? weight10 % 10L : -(weight10 % 10L)));
    App_Print(message);
}

/* 等待原语：等卡/等位置/等称重；每次只推进一步，主循环仍会喂心跳、收命令。 */

/* 等卡：读到期望类型返回 1；100 ms 超时或类型不符返回 0。 */
static uint8_t Trace_WaitCard(uint8_t cardType, RfidEvent_t *out)
{
    if ((osMessageQueueGet(RfidEventQueueHandle, out, NULL, 100U) == osOK) &&
        (out->cardType == cardType))
        return 1U;
    return 0U;
}

/* 等位置：按 wantPresent 判在位/取走，连续确认 BOTTLE_CONFIRM_COUNT 次返回 1。 */
static uint8_t Trace_CheckBottle(uint8_t wantPresent, uint8_t *detectedCount)
{
#if (HCSR04_TEST_BYPASS != 0)
    /* 临时旁路：无超声波硬件，按“命中”计数直接放行，便于联调刷卡与称重 */
    (void)wantPresent;
    ++(*detectedCount);
    osDelay(100U);
    return (*detectedCount >= BOTTLE_CONFIRM_COUNT) ? 1U : 0U;
#else
    uint32_t distance = 0U;
    uint8_t hit;

    if (wantPresent != 0U)
        hit = (HCSR04_ReadMedianDistanceCm(&distance) != 0U) && (distance <= BOTTLE_DETECT_DISTANCE_CM);
    else
        hit = (HCSR04_ReadMedianDistanceCm(&distance) == 0U) || (distance > BOTTLE_DETECT_DISTANCE_CM);

    if (hit != 0U)
        ++(*detectedCount);
    else
        *detectedCount = 0U;

    osDelay(100U);
    return (*detectedCount >= BOTTLE_CONFIRM_COUNT) ? 1U : 0U;
#endif
}

/* 等称重：500 ms 分片等 SensorDataQueue 并喂心跳；超时 SENSOR_RESULT_TIMEOUT_MS 返回 0。 */
static uint8_t Trace_WaitWeight(SensorData_t *sensor)
{
    uint32_t waitedMs = 0U;

    for (;;)
    {
        if (osMessageQueueGet(SensorDataQueueHandle, sensor, NULL, 500U) == osOK)
            return 1U;
        Health_Beat();
        waitedMs += 500U;
        if (waitedMs >= SENSOR_RESULT_TIMEOUT_MS)
            return 0U;
    }
}

void AppTask_RunTrace(void *argument)
{
    typedef enum
    {
        TRACE_WAIT_OPERATOR = 0,
        TRACE_WAIT_BOTTLE_BEFORE,
        TRACE_WAIT_REAGENT_BEFORE,
        TRACE_WAIT_SENSOR_BEFORE,
        TRACE_WAIT_BOTTLE_REMOVED,
        TRACE_WAIT_BOTTLE_RETURNED,
        TRACE_WAIT_REAGENT_AFTER,
        TRACE_WAIT_SENSOR_AFTER
    } TraceState_t;
    TraceState_t state = TRACE_WAIT_OPERATOR;
    RfidEvent_t event;
    SensorData_t sensor;
    StorageRecord_t record;
    char operatorId[16] = {0};
    char reagentId[16] = {0};
    float weightBefore = 0.0f;
    uint8_t detectedCount = 0U;
    DeviceCommand_t command;
    (void)argument;
    if (Servo_Init() == 0U) { Servo_Close(); App_Print("[SYS] Servo init FAIL\r\n"); }
    App_Print("[FLOW] Waiting for operator card\r\n");

    for (;;)
    {
        Health_Beat();
        /* 执行 MQTT 开关门命令，舵机只在本任务操作 */
        if (osMessageQueueGet(DeviceCommandQueueHandle, &command, NULL, 0U) == osOK)
        {
            switch (command)
            {
                case DEVICE_COMMAND_OPEN_DOOR:
                    Servo_Open();
                    App_Print("[CTRL] MQTT remote OPEN executed\r\n");
                    break;

                case DEVICE_COMMAND_CLOSE_DOOR:
                    Servo_Close();
                    App_Print("[CTRL] MQTT remote CLOSE executed\r\n");
                    break;

                default:
                    break;
            }
        }

        switch (state)
        {
            case TRACE_WAIT_OPERATOR:
                if (Trace_WaitCard((uint8_t)RC522_CARD_OPERATOR, &event) != 0U)
                {
                    strcpy(operatorId, event.cardId);
                    Servo_Open();
                    App_Print("[FLOW] Operator matched, servo OPEN OK\r\n");
                    App_Print("[FLOW] Place reagent bottle on the scale\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_BEFORE;
                }
                break;

            case TRACE_WAIT_BOTTLE_BEFORE:
                if (Trace_CheckBottle(1U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle detected, swipe reagent bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_BEFORE;
                }
                break;

            case TRACE_WAIT_REAGENT_BEFORE:
                if (Trace_WaitCard((uint8_t)RC522_CARD_REAGENT, &event) != 0U)
                {
                    strcpy(reagentId, event.cardId);
                    App_Print("[FLOW] Reagent bottle verified, start pre-use weighing\r\n");
                    (void)osSemaphoreRelease(SensorReadySemHandle);
                    state = TRACE_WAIT_SENSOR_BEFORE;
                }
                break;

            case TRACE_WAIT_SENSOR_BEFORE:
                if (Trace_WaitWeight(&sensor) == 0U)
                {
                    App_Print("[FLOW] Pre-use weighing timeout, re-swipe bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_BEFORE;
                }
                else if (sensor.bottlePresent == 0U)
                {
                    App_Print("[FLOW] Pre-use check: no bottle detected, replace it\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_BEFORE;
                }
                else
                {
                    weightBefore = sensor.weight;
                    App_PrintWeight("weight before", weightBefore);
                    App_Print("[FLOW] Pre-use weight recorded, remove and use the bottle\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_REMOVED;
                }
                break;

            case TRACE_WAIT_BOTTLE_REMOVED:
                /* Read failure/no echo or distance over threshold means bottle removed */
                if (Trace_CheckBottle(0U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle removal detected, return it to the scale after use\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_RETURNED;
                }
                break;

            case TRACE_WAIT_BOTTLE_RETURNED:
                if (Trace_CheckBottle(1U, &detectedCount) != 0U)
                {
                    App_Print("[FLOW] Bottle return detected, swipe the same bottle card again\r\n");
                    state = TRACE_WAIT_REAGENT_AFTER;
                }
                break;

            case TRACE_WAIT_REAGENT_AFTER:
                if (Trace_WaitCard((uint8_t)RC522_CARD_REAGENT, &event) != 0U)
                {
                    if (strcmp(event.cardId, reagentId) != 0)
                    {
                        App_Print("[FLOW] Bottle card mismatch, return the original bottle and re-swipe\r\n");
                    }
                    else
                    {
                        App_Print("[FLOW] Bottle recheck OK, start post-use weighing\r\n");
                        (void)osSemaphoreRelease(SensorReadySemHandle);
                        state = TRACE_WAIT_SENSOR_AFTER;
                    }
                }
                break;

            case TRACE_WAIT_SENSOR_AFTER:
                if (Trace_WaitWeight(&sensor) == 0U)
                {
                    App_Print("[FLOW] Post-use weighing timeout, re-swipe bottle card\r\n");
                    state = TRACE_WAIT_REAGENT_AFTER;
                }
                else if (sensor.bottlePresent == 0U)
                {
                    App_Print("[FLOW] Post-use check: no bottle detected, replace it\r\n");
                    detectedCount = 0U;
                    state = TRACE_WAIT_BOTTLE_RETURNED;
                }
                else
                {
                    memset(&record, 0, sizeof(record));
                    record.sensorData = sensor;
                    record.weightBefore = weightBefore;
                    record.weightAfter = sensor.weight;
                    record.weightDelta = record.weightBefore - record.weightAfter;
                    if ((record.weightDelta > -WEIGHT_CHANGE_DEADBAND_G) &&
                        (record.weightDelta < WEIGHT_CHANGE_DEADBAND_G))
                        record.weightDelta = 0.0f;
                    App_PrintWeight("weight after", record.weightAfter);
                    App_PrintWeight("weight used", record.weightDelta);
                    strcpy(record.operatorId, operatorId);
                    strcpy(record.reagentId, reagentId);
                    App_PrintRecord(&record);

                    /* 只投递记录，不等待 Flash 擦写 */
                    if (osMessageQueuePut(StorageQueueHandle, &record, 0U, 0U) == osOK)
                    {
                        App_Print("[FLOW] Record submitted to storage, waiting for Flash write\r\n");
                    }
                    else
                    {
                        App_Print("[FLOW] W25Q64 storage queue full, record not submitted\r\n");
                    }

                    Servo_Close();
                    App_Print("[FLOW] Servo CLOSE OK, use cycle complete\r\n");
                    App_Print("[FLOW] Waiting for next operator card\r\n");
                    state = TRACE_WAIT_OPERATOR;
                }
                break;

            default:
                state = TRACE_WAIT_OPERATOR;
                break;
        }
    }
}
```


#### Core/Inc/app_common.h  (26 行)

> 公共宏与函数声明

```c
/**
 * @file app_common.h
 * @brief 公共工具：串口日志、网络校时与本地守时时间戳。
 */
#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stdint.h>

/** 串口日志输出（整串一次发出）。 */
void App_Print(const char *text);

/** CRC32（多项式 0xEDB88320）；APP 与 bootloader 共用同一份实现。 */
uint32_t App_Crc32(const uint8_t *data, uint32_t length);

/** 用 SNTP 时间重设本地基准；之后本地时间 = 基准 + tick 累加，断网不倒退。 */
void App_SetNetworkTime(uint16_t year,  uint8_t month,  uint8_t day,
                        uint8_t hour,   uint8_t minute, uint8_t second);

/** 查询是否已经成功做过 SNTP 校时：1=已校时，0=仍用固定基准。 */
uint8_t App_IsTimeSynced(void);

/** 取当前时间填 timestamp[20]，格式 "yyyy-MM-dd HH:mm:ss"。 */
void App_CopyFixedTime(char timestamp[20]);

#endif /* APP_COMMON_H */
```


#### Core/Inc/app_storage.h  (16 行)

> 存储任务接口

```c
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
```


#### Core/Inc/app_tasks.h  (25 行)

> 任务句柄与队列声明

```c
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
```


#### Core/Inc/app_types.h  (61 行)

> 业务数据类型定义

```c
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
```


### 05 · BSP 驱动层（ESP8266 / W25Q64 / 传感器 / 执行器）


#### BSP/Inc/bsp_esp8266.h  (66 行)

> ESP8266 AT 指令底层接口（含 ESP_SendCommandQuick）

```c
/**
 * @file bsp_esp8266.h
 * @brief ESP8266 AT 驱动：USART2 收发、接收缓冲与应答匹配。
 * @details PA2(TX) 接 ESP8266_RXD，PA3(RX) 接 ESP8266_TXD；业务逻辑在 app_esp8266.c。
 */
#ifndef BSP_ESP8266_H
#define BSP_ESP8266_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 发 AT 命令并等期望应答；expected 为 NULL 接受任意非空应答；成功返回 1。 */
uint8_t ESP_SendCommand(const char *command, const char *expected, uint32_t timeoutMs);

/** 同 ESP_SendCommand，但一看到 expected 立刻返回（不等 300 ms 静默）。
 *  只给"发出后要马上切回异步接收"的场景用（OTA 进度确认），避免脚本收到确认后
 *  立刻发来的下一窗数据落进 AT 等待窗口被清掉。连接流程仍用 ESP_SendCommand。 */
uint8_t ESP_SendCommandQuick(const char *command, const char *expected, uint32_t timeoutMs);

/** 清空接收缓冲并重新开启 USART2 单字节中断接收。 */
uint8_t ESP_StartAsyncReceive(void);


/** 暂停接收并冻结缓冲；解析后调 ESP_StartAsyncReceive() 恢复。 */
void ESP_PauseReceive(void);

/** 读取当前接收字节数；中断中更新，解析前建议先调用 ESP_PauseReceive()。 */
uint16_t ESP_GetRxLength(void);

/** 读取接收缓冲首地址；暂停接收或发送结束时驱动保证以 '\0' 收尾。 */
const uint8_t *ESP_GetRxBuffer(void);

/** 消费缓冲头部已处理 count 字节，剩余前移；接收中断不停，不丢后续字节。 */
void ESP_ConsumeRxBytes(uint16_t count);

/** 诊断计数：接收缓冲满时 ISR 丢掉的字节数。 */
uint32_t ESP_GetDropCount(void);

/** 诊断计数：USART2 溢出/错误中断(ORE/FE/NE)次数。 */
uint32_t ESP_GetOverrunCount(void);

/** 诊断计数：USART2 累计收到的字节数（含 AT 响应，仅打印用）。 */
uint32_t ESP_GetRxTotalBytes(void);

/** 诊断：USART2 寄存器与 HAL 接收状态（确认接收中断仍开着）。 */
uint16_t ESP_GetUsartCr1(void);
uint16_t ESP_GetUsartSr(void);
uint8_t ESP_GetHalRxState(void);

/** 按长度查找文本首次位置，兼容 0 字节；找不到返回 NULL。 */
const uint8_t *ESP_FindInBuffer(const uint8_t *buffer, uint16_t bufferLength, const char *text);

/** 按长度判断文本是否出现（兼容 0 字节）。 */
uint8_t ESP_BufferContains(const uint8_t *buffer, uint16_t bufferLength, const char *text);

/** AT 等待期间每 10 ms 调用的钩子，默认空实现；业务层重写为 Health_Beat()。 */
void ESP_OnWaitTick(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ESP8266_H */
```


#### BSP/Src/bsp_esp8266.c  (321 行)

> ESP8266 AT 串口驱动：收帧缓冲、异步接收、Quick 指令发送

```c
/**
 * @file bsp_esp8266.c
 * @brief ESP8266 AT 驱动：USART2 单字节中断接收、AT 收发与应答匹配。
 * @details 接收缓冲和 UART 回调都在本文件；业务层通过 bsp_esp8266.h 访问。
 */
#include "bsp_esp8266.h"

#include "app_common.h"
#include "cmsis_os2.h"
#include "main.h"
#include "usart.h"

#include <string.h>

#define ESP_RX_BUFFER_SIZE       1024U   /* 一条 +MQTTSUBRECV 约 243B，需容纳多条积压 */
#define ESP_AT_POLL_MS           10U
#define ESP_QUIET_TIME_MS        300U

static uint8_t espRxByte;
static uint8_t espRxBuffer[ESP_RX_BUFFER_SIZE];
static volatile uint16_t espRxLength;
/* 诊断计数：缓冲满被 ISR 丢掉的字节数、USART 溢出(ORE)次数。
 * 解析层收不到帧时用它们区分"STM32 这边丢了"还是"ESP 根本没发"。 */
static volatile uint32_t espRxDropBytes;
static volatile uint32_t espRxOverrunCount;
/* 诊断计数：USART2 累计收到的字节数（任何来源，含 AT 响应），判断"ESP 到底有没有吐字节" */
static volatile uint32_t espRxTotalBytes;

/** 等待 AT 应答时的心跳钩子：业务层 app_esp8266.c 重写为 Health_Beat()。 */
__WEAK void ESP_OnWaitTick(void)
{
}

/** 按字节长度查找文本首次出现的位置，兼容 0 字节；找不到返回 NULL。 */
const uint8_t *ESP_FindInBuffer(const uint8_t *buffer, uint16_t bufferLength, const char *text)
{
    uint16_t index;
    size_t textLength = strlen(text);

    if ((textLength == 0U) || (textLength > bufferLength))
    {
        return NULL;
    }

    for (index = 0U; index <= (uint16_t)(bufferLength - textLength); index++)
    {
        if (memcmp(&buffer[index], text, textLength) == 0)
        {
            return &buffer[index];
        }
    }

    return NULL;
}

/** 按字节长度判断文本是否出现，供只需存在性判断的调用点使用。 */
uint8_t ESP_BufferContains(const uint8_t *buffer, uint16_t bufferLength, const char *text)
{
    return (ESP_FindInBuffer(buffer, bufferLength, text) != NULL) ? 1U : 0U;
}

/** 停止 USART2 接收并冻结缓冲，补上字符串结束符供业务按字节解析。 */
void ESP_PauseReceive(void)
{
    HAL_UART_AbortReceive(&huart2);
    espRxBuffer[espRxLength] = '\0';
}

/** 返回当前已接收字节数；中断中递增，解析前应先暂停接收。 */
uint16_t ESP_GetRxLength(void)
{
    return espRxLength;
}

/** 返回接收缓冲首地址；暂停接收后缓冲已补 '\0'，可按 C 字符串解析。 */
const uint8_t *ESP_GetRxBuffer(void)
{
    return espRxBuffer;
}

/** 消费缓冲头部已处理的 count 字节：剩余数据前移，接收中断不暂停，
 *  处理期间到达的新字节继续追加到尾部，不丢数据。 */
void ESP_ConsumeRxBytes(uint16_t count)
{
    uint16_t remain;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (count >= espRxLength)
    {
        espRxLength = 0U;
    }
    else
    {
        remain = (uint16_t)(espRxLength - count);
        memmove(espRxBuffer, &espRxBuffer[count], remain);
        espRxLength = remain;
    }
    __set_PRIMASK(primask);
}

/** 清缓冲、重新开启单字节中断接收：发送命令和异步接收共用。 */
static uint8_t ESP_ResetAndStartReceive(void)
{
    HAL_UART_AbortReceive(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    espRxLength = 0U;
    memset(espRxBuffer, 0, sizeof(espRxBuffer));

    if (HAL_UART_Receive_IT(&huart2, &espRxByte, 1U) != HAL_OK)
    {
        return 0U;
    }
    return 1U;
}

/** 清缓冲并重新开启单字节中断接收，供异步接收（如 MQTT 推送）使用。 */
uint8_t ESP_StartAsyncReceive(void)
{
    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP TASK] ASYNC RECEIVE START FAILED\r\n");
        return 0U;
    }
    return 1U;
}

/** 发 AT 命令并等期望应答，静默 300 ms 视为结束；等待中每 10 ms 调 ESP_OnWaitTick()。 */
uint8_t ESP_SendCommand(const char *command,const char *expected,uint32_t timeoutMs)
{
    uint16_t lastLength = 0U;
    uint32_t elapsedTime = 0U;
    uint32_t quietTime = 0U;

    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP RX] INTERRUPT START FAILED\r\n");
        return 0U;
    }

    App_Print("[ESP TX] ");
    App_Print(command);
    if ((strlen(command) < 2U) ||
        (strcmp(command + strlen(command) - 2U, "\r\n") != 0))
    {
        App_Print("\r\n");
    }

    if (HAL_UART_Transmit(&huart2, (uint8_t *)command, strlen(command), 1000U) != HAL_OK)
    {
        HAL_UART_AbortReceive(&huart2);
        App_Print("[ESP TX] SEND FAILED\r\n");
        return 0U;
    }

    while (elapsedTime < timeoutMs)
    {
        osDelay(ESP_AT_POLL_MS);
        elapsedTime += ESP_AT_POLL_MS;
        /* AT 等待最长 20 s，期间通过钩子上报业务心跳 */
        ESP_OnWaitTick();

        if (espRxLength != lastLength)
        {
            lastLength = espRxLength;
            quietTime = 0U;
        }
        else if (espRxLength > 0U)
        {
            quietTime += ESP_AT_POLL_MS;
            if (quietTime >= ESP_QUIET_TIME_MS)
            {
                break;
            }
        }
    }

    ESP_PauseReceive();

    if (espRxLength == 0U)
    {
        App_Print("[ESP RX] NO RESPONSE\r\n");
        return 0U;
    }

    App_Print("[ESP RX] ");
    HAL_UART_Transmit(&huart1, espRxBuffer, espRxLength, 1000U);
    App_Print("\r\n");

    if ((expected != NULL) && (ESP_BufferContains(espRxBuffer, espRxLength, expected) == 0U))
    {
        App_Print("[ESP RX] EXPECTED TEXT NOT FOUND\r\n");
        return 0U;
    }

    return 1U;
}

/** 看到 expected 立即返回的 AT 发送：不等 300 ms 静默，用于 OTA 确认这类
 *  "发完马上要切回异步接收"的场合，缩短 AT 占用串口的时间。 */
uint8_t ESP_SendCommandQuick(const char *command, const char *expected, uint32_t timeoutMs)
{
    uint32_t elapsedTime = 0U;

    if (ESP_ResetAndStartReceive() == 0U)
    {
        App_Print("[ESP RX] INTERRUPT START FAILED\r\n");
        return 0U;
    }

    App_Print("[ESP TX] ");
    App_Print(command);
    if ((strlen(command) < 2U) ||
        (strcmp(command + strlen(command) - 2U, "\r\n") != 0))
    {
        App_Print("\r\n");
    }

    if (HAL_UART_Transmit(&huart2, (uint8_t *)command, strlen(command), 1000U) != HAL_OK)
    {
        HAL_UART_AbortReceive(&huart2);
        App_Print("[ESP TX] SEND FAILED\r\n");
        return 0U;
    }

    while (elapsedTime < timeoutMs)
    {
        osDelay(ESP_AT_POLL_MS);
        elapsedTime += ESP_AT_POLL_MS;
        ESP_OnWaitTick();

        if ((espRxLength > 0U) && (expected != NULL) &&
            (ESP_BufferContains(espRxBuffer, espRxLength, expected) != 0U))
        {
            break;
        }
    }

    ESP_PauseReceive();

    if (espRxLength == 0U)
    {
        App_Print("[ESP RX] NO RESPONSE\r\n");
        return 0U;
    }

    App_Print("[ESP RX] ");
    HAL_UART_Transmit(&huart1, espRxBuffer, espRxLength, 1000U);
    App_Print("\r\n");

    if ((expected != NULL) && (ESP_BufferContains(espRxBuffer, espRxLength, expected) == 0U))
    {
        App_Print("[ESP RX] EXPECTED TEXT NOT FOUND\r\n");
        return 0U;
    }

    return 1U;
}

/** 返回缓冲满被丢弃的字节数与 USART 溢出次数（诊断用）。 */
uint32_t ESP_GetDropCount(void)
{
    return espRxDropBytes;
}

uint32_t ESP_GetOverrunCount(void)
{
    return espRxOverrunCount;
}

/** 诊断：USART2 累计收到的字节数（中断里递增）。 */
uint32_t ESP_GetRxTotalBytes(void)
{
    return espRxTotalBytes;
}

/** 诊断：USART2 的 CR1/SR 与 HAL 接收状态，确认接收中断是否还开着。 */
uint16_t ESP_GetUsartCr1(void)
{
    return (uint16_t)USART2->CR1;
}

uint16_t ESP_GetUsartSr(void)
{
    return (uint16_t)USART2->SR;
}

uint8_t ESP_GetHalRxState(void)
{
    return (uint8_t)huart2.RxState;
}

/** 接收一个 USART2 字节并继续单字节中断接收。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        ++espRxTotalBytes;          /* 诊断：进过 USART2 的字节都算，不管后面是否被丢 */
        if (espRxLength < (ESP_RX_BUFFER_SIZE - 1U))
        {
            espRxBuffer[espRxLength++] = espRxByte;
        }
        else
        {
            ++espRxDropBytes;      /* 缓冲满：这一字节丢掉，计数便于定位 */
        }
        HAL_UART_Receive_IT(&huart2, &espRxByte, 1U);
    }
}

/** USART2 噪声或溢出错误后恢复接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        ++espRxOverrunCount;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        HAL_UART_Receive_IT(&huart2, &espRxByte, 1U);
    }
}
```


#### BSP/Inc/bsp_w25qxx.h  (30 行)

> W25Q64 驱动接口

```c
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
```


#### BSP/Src/bsp_w25qxx.c  (240 行)

> W25Q64 扇区擦除 / 页编程 / 读数据

```c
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
```


#### BSP/Inc/bsp_KeyLedBuzzer.h  (16 行)

> 按键/LED/蜂鸣器接口

```c
/**
 * @file bsp_KeyLedBuzzer.h
 * @brief LED、蜂鸣器报警提示：PA8 LED、PA15 蜂鸣器（高电平有效）。
 * @details 仅用于温湿度超标等报警：Alarm 点亮约 200 ms，Process 由 HealthTask 周期调用熄灭。
 *          本工程未使用按键，文件名中的 Key 为历史命名。
 */
#ifndef BSP_KEY_LED_BUZZER_H
#define BSP_KEY_LED_BUZZER_H

#include <stdint.h>

void StatusIndicator_Init(void);
void StatusIndicator_Alarm(void);
void StatusIndicator_Process(void);

#endif /* BSP_KEY_LED_BUZZER_H */
```


#### BSP/Src/bsp_KeyLedBuzzer.c  (68 行)

> 按键/LED/蜂鸣器驱动

```c
/**
 * @file bsp_KeyLedBuzzer.c
 * @brief LED、蜂鸣器报警提示：报警时点亮一次，约 200 ms 后由 HealthTask 熄灭。
 * @details PA8 驱动 LED、PA15 驱动有源蜂鸣器，高电平有效；不阻塞调用任务。
 */
#include "bsp_KeyLedBuzzer.h"
#include "main.h"

/* 点亮时长；HealthTask 每 200 ms 巡检，实际略长。 */
#define INDICATOR_ON_MS 200U

static volatile uint8_t indicatorActive;
static volatile uint32_t indicatorOffTick;

static void StatusLed_On(void)
{
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
}

static void StatusLed_Off(void)
{
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
}

static void Buzzer_On(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

static void Buzzer_Off(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

/** 上电初始化：输出全灭，状态复位。 */
void StatusIndicator_Init(void)
{
    StatusLed_Off();
    Buzzer_Off();
    indicatorActive = 0U;
    indicatorOffTick = 0U;
}

/** 触发一次报警：点亮 LED 和蜂鸣器，约 200 ms 后熄灭。 */
void StatusIndicator_Alarm(void)
{
    /* 先写熄灭时刻再置活动标志，避免 HealthTask 抢占时读到半更新状态。 */
    indicatorOffTick = HAL_GetTick() + INDICATOR_ON_MS;
    indicatorActive = 1U;
    StatusLed_On();
    Buzzer_On();
}

/** 到期熄灭，由 HealthTask 周期调用。 */
void StatusIndicator_Process(void)
{
    if (indicatorActive == 0U)
    {
        return;
    }

    if ((int32_t)(HAL_GetTick() - indicatorOffTick) >= 0)
    {
        StatusLed_Off();
        Buzzer_Off();
        indicatorActive = 0U;
    }
}
```


#### BSP/Inc/bsp_dht11.h  (25 行)

> DHT11 接口

```c
/**
 * @file bsp_dht11.h
 * @brief DHT11 温湿度驱动：DATA 接 PA1，VCC 接 3.3V/5V，GND 共地。
 * @details 单总线协议；裸传感器需在 DATA 外加 4.7k~10k 上拉。
 */
#ifndef BSP_DHT11_H
#define BSP_DHT11_H

#include <stdint.h>

typedef struct
{
    uint8_t humidityInteger;
    uint8_t humidityDecimal;
    uint8_t temperatureInteger;
    uint8_t temperatureDecimal;
} DHT11_Data_t;

/** 初始化 DWT 计时和 DATA 引脚，等上电稳定。 */
void DHT11_Init(void);

/** 读一组温湿度并校验；成功返回 1，失败返回 0。 */
uint8_t DHT11_Read(DHT11_Data_t *data);

#endif /* BSP_DHT11_H */
```


#### BSP/Src/bsp_dht11.c  (164 行)

> DHT11 温湿度驱动

```c
/**
 * @file bsp_dht11.c
 * @brief DHT11 温湿度驱动：PA1 单总线、DWT 微秒计时。
 * @details 主机拉低 18 ms 启动 -> 释放总线 -> 等 80us 低/高/低应答 ->
 *          读 5 字节（每位高电平 >=50 us 为 1，高位在前）-> 校验和。
 *          开漏只能拉低或松手，高电平靠外部上拉；释放到读完约 4 ms 内关中断。
 */
#include "bsp_dht11.h"
#include "main.h"

/* 系统时钟 72 MHz，DWT 每计 1 个周期即 1/72 us。 */
#define DHT11_CPU_MHZ         72U
#define DHT11_EDGE_TIMEOUT_US 120U
#define DHT11_ONE_MIN_US       50U

/** DWT 忙等微秒（HAL_Delay 最小 1 ms）。 */
static void DHT11_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * DHT11_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 开漏输出：写 0 拉低，写 1 松手释放总线。 */
static void DHT11_SetOutput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = DHT11_DATA_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &gpio);
}

/** 浮空输入：主机只读，总线由 DHT11 或外部上拉驱动。 */
static void DHT11_SetInput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = DHT11_DATA_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &gpio);
}

/** 等 DATA 到指定电平，超时返回 0。 */
static uint8_t DHT11_WaitLevel(GPIO_PinState level, uint32_t timeoutUs)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t timeoutCycles = timeoutUs * DHT11_CPU_MHZ;

    while (HAL_GPIO_ReadPin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin) != level)
    {
        if ((DWT->CYCCNT - start) > timeoutCycles)
        {
            return 0U;
        }
    }
    return 1U;
}

/** 读 1 字节，高位在前，高电平 >=50 us 判 1。 */
static uint8_t DHT11_ReadByte(uint8_t *value)
{
    uint8_t bit;
    uint32_t highStart;
    uint32_t highTimeUs;

    *value = 0U;
    for (bit = 0U; bit < 8U; ++bit)
    {
        if (DHT11_WaitLevel(GPIO_PIN_SET, DHT11_EDGE_TIMEOUT_US) == 0U)
        {
            return 0U;
        }

        highStart = DWT->CYCCNT;
        if (DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) == 0U)
        {
            return 0U;
        }
        highTimeUs = (DWT->CYCCNT - highStart) / DHT11_CPU_MHZ;

        *value <<= 1U;
        if (highTimeUs >= DHT11_ONE_MIN_US)
        {
            *value |= 1U;
        }
    }
    return 1U;
}

/** 开 DWT 计时，DATA 置输入，等上电稳定 1 s。 */
void DHT11_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    DHT11_SetInput();
    HAL_Delay(1000U);
}

/** 读一组温湿度并校验；成功返回 1，失败返回 0。 */
uint8_t DHT11_Read(DHT11_Data_t *data)
{
    uint8_t raw[5];
    uint8_t index;
    uint8_t success = 0U;
    uint32_t primask;

    if (data == NULL)
    {
        return 0U;
    }

    /* 拉低 18 ms 以上启动，这里取 20 ms。 */
    DHT11_SetOutput();
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_RESET);
    HAL_Delay(20U);

    /* 释放到读完约 4 ms，关中断保护微秒时序。 */
    primask = __get_PRIMASK();
    __disable_irq();
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_SET);
    DHT11_DelayUs(30U);
    DHT11_SetInput();

    if ((DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) != 0U) &&
        (DHT11_WaitLevel(GPIO_PIN_SET, DHT11_EDGE_TIMEOUT_US) != 0U) &&
        (DHT11_WaitLevel(GPIO_PIN_RESET, DHT11_EDGE_TIMEOUT_US) != 0U))
    {
        success = 1U;
        for (index = 0U; index < 5U; ++index)
        {
            if (DHT11_ReadByte(&raw[index]) == 0U)
            {
                success = 0U;
                break;
            }
        }
    }

    if (primask == 0U)
    {
        __enable_irq();
    }
    DHT11_SetInput();

    if ((success == 0U) || ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4]))
    {
        return 0U;
    }

    data->humidityInteger = raw[0];
    data->humidityDecimal = raw[1];
    data->temperatureInteger = raw[2];
    data->temperatureDecimal = raw[3];
    return 1U;
}
```


#### BSP/Inc/bsp_hc_sr04.h  (16 行)

> HC-SR04 接口

```c
/**
 * @file bsp_hc_sr04.h
 * @brief HC-SR04 测距：Trig 接 PB9，Echo 接 PB8（5 V 需分压）。
 */
#ifndef BSP_HC_SR04_H
#define BSP_HC_SR04_H

#include <stdint.h>

/** 初始化 Trig 脚并启动 DWT 微秒计时。 */
void HCSR04_Init(void);

/** 采 3 次取中值；至少一次有效返回 1，全失败返回 0。 */
uint8_t HCSR04_ReadMedianDistanceCm(uint32_t *distanceCm);

#endif /* BSP_HC_SR04_H */
```


#### BSP/Src/bsp_hc_sr04.c  (145 行)

> HC-SR04 超声波测距驱动

```c
/**
 * @file bsp_hc_sr04.c
 * @brief HC-SR04 测距：PB9 Trig 触发、PB8 Echo 计时。
 * @details DWT 测 Echo 高电平脉宽，距离(cm) = 脉宽(us) / 58；采样间隔用 vTaskDelay 让出 CPU。
 *          Echo 为 5 V，需分压后进 PB8；对外采 3 次取中值，需在任务上下文调用。
 */
#include "bsp_hc_sr04.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

/* STM32F103 的系统时钟由 CubeMX 配置为 72 MHz。 */
#define HCSR04_CPU_MHZ       72U
#define HCSR04_TIMEOUT_US    30000U
#define HCSR04_MIN_DISTANCE_CM 2U
#define HCSR04_MAX_DISTANCE_CM 400U
#define HCSR04_SAMPLE_COUNT   3U

/** DWT 忙等微秒延时，用于 10 us 触发脉冲。 */
static void HCSR04_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * HCSR04_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 两个 DWT 计数值之差换算为微秒（无符号相减可自然跨过 32 位回绕）。 */
static uint32_t HCSR04_ElapsedUs(uint32_t start, uint32_t end)
{
    return (end - start) / HCSR04_CPU_MHZ;
}

/** 初始化触发脚为低电平，并开启 DWT 周期计数器。 */
void HCSR04_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);
    HAL_Delay(100U);
}

/** 单次测距：发 10 us 触发脉冲，测 Echo 高电平宽度并换算距离；越界或超时返回 0。 */
static uint8_t HCSR04_ReadDistanceCm(uint32_t *distanceCm)
{
    uint32_t waitStart;
    uint32_t echoStart;
    uint32_t echoEnd;
    uint32_t timeoutCycles = HCSR04_TIMEOUT_US * HCSR04_CPU_MHZ;

    if (distanceCm == NULL)
    {
        return 0U;
    }

    /* 发 10 us 触发脉冲。 */
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);
    HCSR04_DelayUs(2U);
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_SET);
    HCSR04_DelayUs(10U);
    HAL_GPIO_WritePin(HCSR04_TRIG_GPIO_Port, HCSR04_TRIG_Pin, GPIO_PIN_RESET);

    /* 等 Echo 上升沿，超时返回 0。 */
    waitStart = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(HCSR04_ECHO_GPIO_Port, HCSR04_ECHO_Pin) == GPIO_PIN_RESET)
    {
        if ((DWT->CYCCNT - waitStart) > timeoutCycles)
        {
            return 0U;
        }
    }
    echoStart = DWT->CYCCNT;

    /* 等 Echo 下降沿。 */
    while (HAL_GPIO_ReadPin(HCSR04_ECHO_GPIO_Port, HCSR04_ECHO_Pin) == GPIO_PIN_SET)
    {
        if ((DWT->CYCCNT - echoStart) > timeoutCycles)
        {
            return 0U;
        }
    }
    echoEnd = DWT->CYCCNT;

    *distanceCm = HCSR04_ElapsedUs(echoStart, echoEnd) / 58U;

    /* 2~400 cm 之外丢弃。 */
    if ((*distanceCm < HCSR04_MIN_DISTANCE_CM) ||
        (*distanceCm > HCSR04_MAX_DISTANCE_CM))
    {
        return 0U;
    }

    return 1U;
}

/** 连续采 3 次有效距离并取中值，抑制单次回波跳变；全部失败返回 0。 */
uint8_t HCSR04_ReadMedianDistanceCm(uint32_t *distanceCm)
{
    uint32_t samples[HCSR04_SAMPLE_COUNT];
    uint32_t value;
    uint8_t count = 0U;
    uint8_t i;
    uint8_t j;

    if (distanceCm == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < HCSR04_SAMPLE_COUNT; ++i)
    {
        if (HCSR04_ReadDistanceCm(&value) != 0U)
        {
            samples[count++] = value;
        }

        /* 避免上一次回波影响下一次测量。 */
        vTaskDelay(pdMS_TO_TICKS(60U));
    }

    if (count == 0U)
    {
        return 0U;
    }

    for (i = 0U; i < count; ++i)
    {
        for (j = (uint8_t)(i + 1U); j < count; ++j)
        {
            if (samples[j] < samples[i])
            {
                value = samples[i];
                samples[i] = samples[j];
                samples[j] = value;
            }
        }
    }

    *distanceCm = samples[count / 2U];
    return 1U;
}
```


#### BSP/Inc/bsp_hx711.h  (16 行)

> HX711 接口

```c
/**
 * @file bsp_hx711.h
 * @brief HX711 称重驱动：DT 接 PB0，SCK 接 PB1，3.3V 供电、共地。
 */
#ifndef BSP_HX711_H
#define BSP_HX711_H

#include <stdint.h>

/** SCK 置低并初始化微秒计时。 */
void HX711_Init(void);

/** 采 9 次取中间 5 次平均；稳定且在量程内返回 1，否则返回 0。 */
uint8_t HX711_ReadStableWeightGram(float *weightGram);

#endif /* BSP_HX711_H */
```


#### BSP/Src/bsp_hx711.c  (175 行)

> HX711 称重驱动

```c
/**
 * @file bsp_hx711.c
 * @brief HX711 称重驱动：PB0(DT)/PB1(SCK) 模拟时序读 24 位 ADC。
 * @details 24 个 SCK 读数据，第 25 个固定 A 通道、增益 128；SCK 空闲必须为低。
 *          对外只给稳定重量：采 9 次排序取中间 5 次平均，波动 >3 g 或越界返回 0。
 */
#include "bsp_hx711.h"
#include "main.h"

/* 空载去皮与 558.5 g 标定系数。 */
#define HX711_DEFAULT_TARE_RAW           445165L
#define HX711_DEFAULT_COUNTS_PER_GRAM    493.35f

#define HX711_CPU_MHZ          72U
#define HX711_READY_TIMEOUT_MS 150U
#define HX711_STABLE_SAMPLE_COUNT 9U
#define HX711_STABLE_FIRST_INDEX  2U
#define HX711_STABLE_LAST_INDEX   6U
#define HX711_MAX_STABLE_SPREAD_G 3.0f
#define HX711_MIN_VALID_WEIGHT_G -5.0f
#define HX711_MAX_VALID_WEIGHT_G  2000.0f

/** DWT 忙等微秒，保证 SCK 高电平远小于 60 us。 */
static void HX711_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * HX711_CPU_MHZ;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

/** 初始化 SCK 为低并开启 DWT 微秒计时。 */
void HX711_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
}

/** DT 为低表示转换完成。 */
static uint8_t HX711_IsReady(void)
{
    return (HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin) == GPIO_PIN_RESET)
         ? 1U : 0U;
}

/** 读一帧 24 位补码原始值；等待就绪超时返回 0。 */
static uint8_t HX711_ReadRaw(int32_t *rawValue)
{
    uint32_t raw = 0U;
    uint32_t start;
    uint32_t interruptState;
    uint8_t bit;

    if (rawValue == NULL)
    {
        return 0U;
    }

    /* 等 DT 拉低，超时返回 0。 */
    start = HAL_GetTick();
    while (HX711_IsReady() == 0U)
    {
        if ((HAL_GetTick() - start) >= HX711_READY_TIMEOUT_MS)
        {
            return 0U;
        }
    }

    /* 24 个脉冲读数据 + 第 25 个选 A 通道增益 128；关中断约 100 us，防 SCK 高电平超 60 us 掉电。 */
    interruptState = __get_PRIMASK();
    __disable_irq();
    for (bit = 0U; bit < 24U; ++bit)
    {
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
        HX711_DelayUs(2U);
        raw = (raw << 1U) | (uint32_t)HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin);
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
        HX711_DelayUs(2U);
    }

    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
    HX711_DelayUs(2U);
    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
    HX711_DelayUs(2U);
    if (interruptState == 0U)
    {
        __enable_irq();
    }

    /* 24 位补码符号扩展到 int32_t。 */
    if ((raw & 0x00800000UL) != 0U)
    {
        raw |= 0xFF000000UL;
    }
    *rawValue = (int32_t)raw;
    return 1U;
}

/** 单次称重：原始值去皮后除以标定系数换算为克。 */
static uint8_t HX711_ReadWeightGram(float *weightGram)
{
    int32_t rawValue;

    if ((weightGram == NULL) || (HX711_ReadRaw(&rawValue) == 0U))
    {
        return 0U;
    }

    *weightGram = (float)(HX711_DEFAULT_TARE_RAW - rawValue) / HX711_DEFAULT_COUNTS_PER_GRAM;
    return 1U;
}

/** 连续采样 9 次排序取中间 5 次平均；波动过大或越界返回 0。 */
uint8_t HX711_ReadStableWeightGram(float *weightGram)
{
    float samples[HX711_STABLE_SAMPLE_COUNT];
    float value;
    float sum = 0.0f;
    uint8_t i;
    uint8_t j;

    if (weightGram == NULL)
    {
        return 0U;
    }

    /* 采 9 次并排序，剔除偶发尖峰。 */
    for (i = 0U; i < HX711_STABLE_SAMPLE_COUNT; ++i)
    {
        if (HX711_ReadWeightGram(&samples[i]) == 0U)
        {
            return 0U;
        }
    }

    for (i = 0U; i < HX711_STABLE_SAMPLE_COUNT; ++i)
    {
        for (j = (uint8_t)(i + 1U); j < HX711_STABLE_SAMPLE_COUNT; ++j)
        {
            if (samples[j] < samples[i])
            {
                value = samples[i];
                samples[i] = samples[j];
                samples[j] = value;
            }
        }
    }

    /* 中间 5 个极差 >3 g 判为未稳定。 */
    if ((samples[HX711_STABLE_LAST_INDEX] - samples[HX711_STABLE_FIRST_INDEX]) > HX711_MAX_STABLE_SPREAD_G)
    {
        return 0U;
    }

    for (i = HX711_STABLE_FIRST_INDEX; i <= HX711_STABLE_LAST_INDEX; ++i)
    {
        sum += samples[i];
    }
    value = sum / (float)(HX711_STABLE_LAST_INDEX - HX711_STABLE_FIRST_INDEX + 1U);

    /* 0~2000 g 之外判为接线或供电异常。 */
    if ((value < HX711_MIN_VALID_WEIGHT_G) || (value > HX711_MAX_VALID_WEIGHT_G))
    {
        return 0U;
    }

    /* 负漂移夹到 0。 */
    *weightGram = (value < 0.0f) ? 0.0f : value;
    return 1U;
}
```


#### BSP/Inc/bsp_rc522.h  (45 行)

> RC522 接口

```c
/**
 * @file bsp_rc522.h
 * @brief RC522 读卡驱动：SPI1（PA5 SCK / PA6 MISO / PA7 MOSI / PA4 CS），RST 接 PA11。
 * @details 3.3V 供电；IRQ 未接，由 RfidTask 轮询。读取 4 字节 UID 并按登记表分类。
 */
#ifndef BSP_RC522_H
#define BSP_RC522_H

#include <stdint.h>

/* 已登记的 4 字节 UID，按 uid[0]~uid[3] 匹配。 */
#define RC522_OPERATOR_UID_0 0x3AU
#define RC522_OPERATOR_UID_1 0x81U
#define RC522_OPERATOR_UID_2 0x56U
#define RC522_OPERATOR_UID_3 0x9DU

#define RC522_REAGENT_UID_0  0x07U
#define RC522_REAGENT_UID_1  0x0DU
#define RC522_REAGENT_UID_2  0x22U
#define RC522_REAGENT_UID_3  0x75U

typedef enum
{
    RC522_STATUS_OK = 0U,
    RC522_STATUS_NO_CARD,
    RC522_STATUS_ERROR
} RC522_Status_t;

typedef enum
{
    RC522_CARD_UNKNOWN = 0U,
    RC522_CARD_OPERATOR,
    RC522_CARD_REAGENT
} RC522_CardType_t;

/** 硬件复位并配置 RC522；成功返回 1。 */
uint8_t RC522_Init(void);

/** 读版本寄存器（0x37），用于诊断初始化失败。 */
uint8_t RC522_ReadVersion(void);

/** 读卡并分类；uid 可传 NULL，成功返回 OK。 */
RC522_Status_t RC522_ReadCard(uint8_t uid[4], RC522_CardType_t *cardType);

#endif /* BSP_RC522_H */
```


#### BSP/Src/bsp_rc522.c  (324 行)

> RC522 RFID 驱动

```c
/**
 * @file bsp_rc522.c
 * @brief RC522 读卡驱动：SPI1 寄存器访问 + 寻卡/防冲突读 UID。
 * @details 地址左移 1 位，最高位为读写方向；WUPA -> 防冲突 -> 4 字节 UID + 异或校验。
 *          模块必须 3.3 V 供电；IRQ 未接，轮询 + 超时；天线使能重试 3 次。
 */
#include "bsp_rc522.h"
#include "main.h"
#include "spi.h"

#define RC522_REG_COMMAND       0x01U
#define RC522_REG_COM_IRQ       0x04U
#define RC522_REG_ERROR         0x06U
#define RC522_REG_FIFO_DATA     0x09U
#define RC522_REG_FIFO_LEVEL    0x0AU
#define RC522_REG_CONTROL       0x0CU
#define RC522_REG_BIT_FRAMING   0x0DU
#define RC522_REG_MODE          0x11U
#define RC522_REG_TX_CONTROL    0x14U
#define RC522_REG_TX_ASK        0x15U
#define RC522_REG_T_MODE        0x2AU
#define RC522_REG_T_PRESCALER   0x2BU
#define RC522_REG_T_RELOAD_H    0x2CU
#define RC522_REG_T_RELOAD_L    0x2DU
#define RC522_REG_VERSION       0x37U

#define RC522_CMD_IDLE          0x00U
#define RC522_CMD_TRANSCEIVE    0x0CU
#define RC522_CMD_SOFT_RESET    0x0FU
#define RC522_PICC_WUPA         0x52U
#define RC522_PICC_ANTICOLL_CL1 0x93U

#define RC522_SPI_TIMEOUT_MS    100U
#define RC522_TRANSCEIVE_TIMEOUT_MS 30U

/** 片选拉低（低有效）。 */
static void RC522_Select(void)
{
    HAL_GPIO_WritePin(RC522_CS_GPIO_Port, RC522_CS_Pin, GPIO_PIN_RESET);
}

/** 片选拉高结束一帧。 */
static void RC522_Deselect(void)
{
    HAL_GPIO_WritePin(RC522_CS_GPIO_Port, RC522_CS_Pin, GPIO_PIN_SET);
}

/** 写寄存器：地址左移 1 位，bit0=0 表示写。 */
static uint8_t RC522_WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t frame[2];

    frame[0] = (uint8_t)((reg << 1U) & 0x7EU);
    frame[1] = value;
    RC522_Select();
    if (HAL_SPI_Transmit(&hspi1, frame, sizeof(frame),
                         RC522_SPI_TIMEOUT_MS) != HAL_OK)
    {
        RC522_Deselect();
        return 0U;
    }
    RC522_Deselect();
    return 1U;
}

/** 读寄存器：地址最高位置 1 表示读。 */
static uint8_t RC522_ReadRegister(uint8_t reg)
{
    uint8_t address = (uint8_t)(((reg << 1U) & 0x7EU) | 0x80U);
    uint8_t value = 0U;

    RC522_Select();
    HAL_SPI_Transmit(&hspi1, &address, 1U, RC522_SPI_TIMEOUT_MS);
    HAL_SPI_Receive(&hspi1, &value, 1U, RC522_SPI_TIMEOUT_MS);
    RC522_Deselect();
    return value;
}

/** 寄存器读-改-写：置位 / 清位掩码。 */
static void RC522_SetBits(uint8_t reg, uint8_t mask)
{
    RC522_WriteRegister(reg, (uint8_t)(RC522_ReadRegister(reg) | mask));
}

static void RC522_ClearBits(uint8_t reg, uint8_t mask)
{
    RC522_WriteRegister(reg, (uint8_t)(RC522_ReadRegister(reg) & (uint8_t)(~mask)));
}

/** 打开天线：重试 3 次回读校验 bit0/bit1 是否置位。 */
static uint8_t RC522_EnableAntenna(void)
{
    uint8_t attempt;
    uint8_t control;

    /* 0x80 是部分模块复位后的保留位状态，直接保留它并强制打开 bit0/bit1。 */
    for (attempt = 0U; attempt < 3U; ++attempt)
    {
        control = RC522_ReadRegister(RC522_REG_TX_CONTROL);
        RC522_WriteRegister(RC522_REG_TX_CONTROL, (uint8_t)(control | 0x03U));
        HAL_Delay(2U);

        if ((RC522_ReadRegister(RC522_REG_TX_CONTROL) & 0x03U) == 0x03U)
        {
            return 1U;
        }
    }
    return 0U;
}

/** 发一帧并等射频应答：写 FIFO -> 启动 TRANSCEIVE -> 轮询 IRQ，返回应答位数。 */
static RC522_Status_t RC522_Transceive(const uint8_t *sendData,
                                       uint8_t sendLength,
                                       uint8_t *receiveData,
                                       uint8_t *receiveLength,
                                       uint16_t *receiveBits)
{
    uint8_t irq = 0U;
    uint8_t error;
    uint8_t fifoLength;
    uint8_t lastBits;
    uint8_t index;
    uint32_t start;
    uint16_t bits;

    RC522_WriteRegister(RC522_REG_COMMAND, RC522_CMD_IDLE);
    RC522_WriteRegister(RC522_REG_COM_IRQ, 0x7FU);
    RC522_SetBits(RC522_REG_FIFO_LEVEL, 0x80U);

    for (index = 0U; index < sendLength; ++index)
    {
        RC522_WriteRegister(RC522_REG_FIFO_DATA, sendData[index]);
    }

    RC522_WriteRegister(RC522_REG_COMMAND, RC522_CMD_TRANSCEIVE);
    RC522_SetBits(RC522_REG_BIT_FRAMING, 0x80U);

    start = HAL_GetTick();
    do
    {
        irq = RC522_ReadRegister(RC522_REG_COM_IRQ);
        if ((irq & 0x30U) != 0U)
        {
            break;
        }
    } while ((HAL_GetTick() - start) < RC522_TRANSCEIVE_TIMEOUT_MS);

    RC522_ClearBits(RC522_REG_BIT_FRAMING, 0x80U);

    error = RC522_ReadRegister(RC522_REG_ERROR);
    fifoLength = RC522_ReadRegister(RC522_REG_FIFO_LEVEL);
    lastBits = (uint8_t)(RC522_ReadRegister(RC522_REG_CONTROL) & 0x07U);

    bits = (fifoLength == 0U)
         ? 0U
         : (lastBits != 0U)
         ? (uint16_t)(((uint16_t)(fifoLength - 1U) * 8U) + lastBits)
         : (uint16_t)((uint16_t)fifoLength * 8U);

    if ((irq & 0x01U) != 0U)
    {
        return RC522_STATUS_NO_CARD;
    }
    if ((irq & 0x30U) == 0U)
    {
        return RC522_STATUS_NO_CARD;
    }
    if ((error & 0x1BU) != 0U)
    {
        return RC522_STATUS_ERROR;
    }

    if (receiveBits != NULL)
    {
        *receiveBits = bits;
    }

    if ((receiveData != NULL) && (receiveLength != NULL))
    {
        if (fifoLength > *receiveLength)
        {
            fifoLength = *receiveLength;
        }
        *receiveLength = fifoLength;
        for (index = 0U; index < fifoLength; ++index)
        {
            receiveData[index] = RC522_ReadRegister(RC522_REG_FIFO_DATA);
        }
    }
    return RC522_STATUS_OK;
}

/** 读版本寄存器（0x37），用于诊断初始化失败。 */
uint8_t RC522_ReadVersion(void)
{
    return RC522_ReadRegister(RC522_REG_VERSION);
}

/** 硬复位 + 软复位，配置定时器与调制参数，开天线并回读版本号确认在线。 */
uint8_t RC522_Init(void)
{
    uint8_t version;

    RC522_Deselect();
    HAL_GPIO_WritePin(RC522_RST_GPIO_Port, RC522_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(10U);
    HAL_GPIO_WritePin(RC522_RST_GPIO_Port, RC522_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(50U);

    RC522_WriteRegister(RC522_REG_COMMAND, RC522_CMD_SOFT_RESET);
    HAL_Delay(50U);
    RC522_WriteRegister(RC522_REG_T_MODE, 0x8DU);
    RC522_WriteRegister(RC522_REG_T_PRESCALER, 0x3EU);
    RC522_WriteRegister(RC522_REG_T_RELOAD_L, 30U);
    RC522_WriteRegister(RC522_REG_T_RELOAD_H, 0U);
    RC522_WriteRegister(RC522_REG_TX_ASK, 0x40U);
    RC522_WriteRegister(RC522_REG_MODE, 0x3DU);
    if (RC522_EnableAntenna() == 0U)
    {
        return 0U;
    }

    version = RC522_ReadRegister(RC522_REG_VERSION);
    /* 0x91/0x92/0x88 为常见 MFRC522 版本，0x82 为兼容芯片版本。 */
    return ((version == 0x91U) || (version == 0x92U) ||
            (version == 0x88U) || (version == 0x82U)) ? 1U : 0U;
}

/** 寻卡并读 UID：WUPA(7 位) -> 防冲突 CL1 -> 校验 4 字节 UID 的异或校验和。 */
static RC522_Status_t RC522_ReadUid(uint8_t uid[4])
{
    uint8_t request = RC522_PICC_WUPA;
    uint8_t response[5];
    uint8_t responseLength = 2U;
    uint16_t responseBits = 0U;
    uint8_t anticollision[2] = {RC522_PICC_ANTICOLL_CL1, 0x20U};
    uint8_t checksum;
    RC522_Status_t status;

    if (uid == NULL)
    {
        return RC522_STATUS_ERROR;
    }

    RC522_WriteRegister(RC522_REG_BIT_FRAMING, 0x07U);
    status = RC522_Transceive(&request, 1U, response,
                              &responseLength, &responseBits);
    if ((status != RC522_STATUS_OK) || (responseBits != 16U))
    {
        return (status == RC522_STATUS_ERROR) ? RC522_STATUS_ERROR
                                              : RC522_STATUS_NO_CARD;
    }

    RC522_WriteRegister(RC522_REG_BIT_FRAMING, 0x00U);
    responseLength = sizeof(response);
    responseBits = 0U;
    status = RC522_Transceive(anticollision, sizeof(anticollision), response,
                              &responseLength, &responseBits);
    if ((status != RC522_STATUS_OK) || (responseLength != 5U) ||
        (responseBits != 40U))
    {
        return RC522_STATUS_ERROR;
    }

    checksum = (uint8_t)(response[0] ^ response[1] ^ response[2] ^ response[3]);
    if (checksum != response[4])
    {
        return RC522_STATUS_ERROR;
    }

    uid[0] = response[0];
    uid[1] = response[1];
    uid[2] = response[2];
    uid[3] = response[3];
    return RC522_STATUS_OK;
}

/** 按已登记的 4 字节 UID 判定卡类型：操作员工牌 / 试剂卡 / 未知卡。 */
static RC522_CardType_t RC522_ClassifyUid(const uint8_t uid[4])
{
    if ((uid[0] == RC522_OPERATOR_UID_0) &&
        (uid[1] == RC522_OPERATOR_UID_1) &&
        (uid[2] == RC522_OPERATOR_UID_2) &&
        (uid[3] == RC522_OPERATOR_UID_3))
    {
        return RC522_CARD_OPERATOR;
    }
    if ((uid[0] == RC522_REAGENT_UID_0) &&
        (uid[1] == RC522_REAGENT_UID_1) &&
        (uid[2] == RC522_REAGENT_UID_2) &&
        (uid[3] == RC522_REAGENT_UID_3))
    {
        return RC522_CARD_REAGENT;
    }
    return RC522_CARD_UNKNOWN;
}

/** 对外统一读卡入口：读取 UID（可选输出）并按登记表返回卡类型。 */
RC522_Status_t RC522_ReadCard(uint8_t uid[4], RC522_CardType_t *cardType)
{
    uint8_t localUid[4];
    RC522_Status_t status;

    if (cardType == NULL)
    {
        return RC522_STATUS_ERROR;
    }

    status = RC522_ReadUid(localUid);
    if (status != RC522_STATUS_OK)
    {
        return status;
    }

    if (uid != NULL)
    {
        uid[0] = localUid[0];
        uid[1] = localUid[1];
        uid[2] = localUid[2];
        uid[3] = localUid[3];
    }
    *cardType = RC522_ClassifyUid(localUid);
    return RC522_STATUS_OK;
}
```


#### BSP/Inc/bsp_servo.h  (20 行)

> 舵机接口

```c
/**
 * @file bsp_servo.h
 * @brief SG90 舵机控制：PA0(TIM2_CH1) 输出 50 Hz PWM，计数 1 格 = 1 us。
 * @details 舵机 VCC 用独立 5V，GND 与 STM32 共地。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>

/** 从中位开始输出 PWM；成功返回 1。 */
uint8_t Servo_Init(void);

/** 开门指令；方向和端点需按机械安装校准。 */
void Servo_Open(void);

/** 关门指令；无到位反馈。 */
void Servo_Close(void);

#endif /* BSP_SERVO_H */
```


#### BSP/Src/bsp_servo.c  (50 行)

> 舵机 PWM 驱动

```c
/**
 * @file bsp_servo.c
 * @brief SG90 舵机控制：PA0(TIM2_CH1) 输出 50 Hz PWM。
 * @details TIM2 计数 1 格为 1 us，CCR1 即高电平脉宽（1000~2000 us）。
 *          上电先输出中位再启动 PWM；开/关端点脉宽为临时校准值。
 */
#include "bsp_servo.h"
#include "tim.h"

#define SERVO_MIN_PULSE_US 1000U
#define SERVO_MAX_PULSE_US 2000U
#define SERVO_CENTER_US    1500U

/* 临时校准端点；装好盒门后按实际方向和限位调整这两个值。 */
#define SERVO_CLOSE_PULSE_US 1000U
#define SERVO_OPEN_PULSE_US  2000U

/** 先写中位再启动 PWM；成功返回 1。 */
uint8_t Servo_Init(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, SERVO_CENTER_US);
    return (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK) ? 1U : 0U;
}

/** 输出脉宽并限幅 1000~2000 us。 */
static void Servo_SetPulseUs(uint16_t pulseUs)
{
    if (pulseUs < SERVO_MIN_PULSE_US)
    {
        pulseUs = SERVO_MIN_PULSE_US;
    }
    else if (pulseUs > SERVO_MAX_PULSE_US)
    {
        pulseUs = SERVO_MAX_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulseUs);
}

/** 开门（仅发指令，无到位反馈）。 */
void Servo_Open(void)
{
    Servo_SetPulseUs(SERVO_OPEN_PULSE_US);
}

/** 关门（仅发指令，无到位反馈）。 */
void Servo_Close(void)
{
    Servo_SetPulseUs(SERVO_CLOSE_PULSE_US);
}
```


### 06 · 工程配置与链接脚本


#### Core/Inc/main.h  (91 行)

> APP 全局句柄与引脚宏

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DHT11_DATA_Pin GPIO_PIN_1
#define DHT11_DATA_GPIO_Port GPIOA
#define RC522_CS_Pin GPIO_PIN_4
#define RC522_CS_GPIO_Port GPIOA
#define HX711_DT_Pin GPIO_PIN_0
#define HX711_DT_GPIO_Port GPIOB
#define HX711_SCK_Pin GPIO_PIN_1
#define HX711_SCK_GPIO_Port GPIOB
#define W25Q_CS_Pin GPIO_PIN_12
#define W25Q_CS_GPIO_Port GPIOB
#define LED_STATUS_Pin GPIO_PIN_8
#define LED_STATUS_GPIO_Port GPIOA
#define RC522_RST_Pin GPIO_PIN_11
#define RC522_RST_GPIO_Port GPIOA
#define BUZZER_Pin GPIO_PIN_15
#define BUZZER_GPIO_Port GPIOA
#define ESP8266_RST_Pin GPIO_PIN_5
#define ESP8266_RST_GPIO_Port GPIOB
#define HCSR04_ECHO_Pin GPIO_PIN_8
#define HCSR04_ECHO_GPIO_Port GPIOB
#define HCSR04_TRIG_Pin GPIO_PIN_9
#define HCSR04_TRIG_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
```


#### Core/Inc/app_config.h  (61 行)

> 设备 ID、MQTT 主题、心跳等配置

```c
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
```


#### Core/Inc/FreeRTOSConfig.h  (165 行)

> FreeRTOS 配置

```c
/* USER CODE BEGIN Header */
/*
 * FreeRTOS Kernel V10.3.1
 * Portion Copyright (C) 2017 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 * Portion Copyright (C) 2019 StMicroelectronics, Inc.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * http://www.FreeRTOS.org
 * http://aws.amazon.com/freertos
 *
 * 1 tab == 4 spaces!
 */
/* USER CODE END Header */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * These parameters and more are described within the 'configuration' section of the
 * FreeRTOS API documentation available on the FreeRTOS.org web site.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* USER CODE BEGIN Includes */
/* Section where include file can be added */
/* USER CODE END Includes */

/* Ensure definitions are only used by the compiler, and not by the assembler. */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
  #include <stdint.h>
  extern uint32_t SystemCoreClock;
#endif
#ifndef CMSIS_device_header
#define CMSIS_device_header "stm32f1xx.h"
#endif /* CMSIS_device_header */

#define configUSE_PREEMPTION                     1
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCPU_CLOCK_HZ                       ( SystemCoreClock )
#define configTICK_RATE_HZ                       ((TickType_t)1000)
#define configMAX_PRIORITIES                     ( 56 )
#define configMINIMAL_STACK_SIZE                 ((uint16_t)128)
#define configTOTAL_HEAP_SIZE                    ((size_t)13312)
#define configMAX_TASK_NAME_LEN                  ( 16 )
#define configUSE_TRACE_FACILITY                 1
#define configUSE_16_BIT_TICKS                   0
#define configUSE_MUTEXES                        1
#define configQUEUE_REGISTRY_SIZE                8
#define configUSE_RECURSIVE_MUTEXES              1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0

/* 堆分配失败与栈溢出钩子 */
#define configUSE_MALLOC_FAILED_HOOK             1
#define configCHECK_FOR_STACK_OVERFLOW           2

/* Co-routine definitions. */
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          ( 2 )

/* Software timer definitions.
 * 工程未使用任何软件定时器，关闭以省去 timer daemon 任务栈与命令队列内存；
 * 时间由 TIM2 硬件时基 + SNTP 校时提供，与软件定时器无关。 */
#define configUSE_TIMERS                         0
#define configTIMER_TASK_PRIORITY                ( 1 )
#define configTIMER_QUEUE_LENGTH                 10
#define configTIMER_TASK_STACK_DEPTH             256

/* Set the following definitions to 1 to include the API function, or zero
to exclude the API function. */
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskCleanUpResources       0
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_vTaskDelayUntil             1
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      1
#define INCLUDE_xTimerPendFunctionCall      0
#define INCLUDE_xQueueGetMutexHolder        1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetCurrentTaskHandle   1
#define INCLUDE_eTaskGetState               1

/*
 * The CMSIS-RTOS V2 FreeRTOS wrapper is dependent on the heap implementation used
 * by the application thus the correct define need to be enabled below
 */
#define USE_FreeRTOS_HEAP_4

/* Cortex-M specific definitions. */
#ifdef __NVIC_PRIO_BITS
 /* __BVIC_PRIO_BITS will be specified when CMSIS is being used. */
 #define configPRIO_BITS         __NVIC_PRIO_BITS
#else
 #define configPRIO_BITS         4
#endif

/* The lowest interrupt priority that can be used in a call to a "set priority"
function. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15

/* The highest interrupt priority that can be used by any interrupt service
routine that makes calls to interrupt safe FreeRTOS API functions.  DO NOT CALL
INTERRUPT SAFE FREERTOS API FUNCTIONS FROM ANY INTERRUPT THAT HAS A HIGHER
PRIORITY THAN THIS! (higher priorities are lower numeric values. */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* Interrupt priorities used by the kernel port layer itself.  These are generic
to all Cortex-M ports, and do not rely on any particular library functions. */
#define configKERNEL_INTERRUPT_PRIORITY 		( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY must not be set to zero !!!!
See http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html. */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 	( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* Normal assert() semantics without relying on the provision of an assert.h
header file. */
/* USER CODE BEGIN 1 */
/* 断言时打印文件名与行号，便于串口定位 */
void vAssertCalled(const char *pcFile, unsigned long ulLine);
#define configASSERT( x ) if ((x) == 0) { vAssertCalled(__FILE__, __LINE__); }
/* USER CODE END 1 */

/* Definitions that map the FreeRTOS port interrupt handlers to their CMSIS
standard names. */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

/* IMPORTANT: After 10.3.1 update, Systick_Handler comes from NVIC (if SYS timebase = systick), otherwise from cmsis_os2.c */

#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 0

/* USER CODE BEGIN Defines */
/* Section where parameter definitions can be added (for instance, to override default ones in FreeRTOS.h) */
/* 工程未用 Event Flags，关闭其 ISR 版本：它依赖 xTimerPendFunctionCall，
 * 而该 API 已随 configUSE_TIMERS=0 一并关闭，不关这里会触发 cmsis_os2 编译错误。 */
#define configUSE_OS2_EVENTFLAGS_FROM_ISR  0
/* USER CODE END Defines */

#endif /* FREERTOS_CONFIG_H */
```


#### Core/Inc/stm32f1xx_hal_conf.h  (391 行)

> HAL 模块使能配置

```c
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_hal_conf.h
  * @brief   HAL configuration file.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2017 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32F1xx_HAL_CONF_H
#define __STM32F1xx_HAL_CONF_H

#ifdef __cplusplus
 extern "C" {
#endif

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/* ########################## Module Selection ############################## */
/**
  * @brief This is the list of modules to be used in the HAL driver
  */

#define HAL_MODULE_ENABLED
  /*#define HAL_ADC_MODULE_ENABLED   */
/*#define HAL_CRYP_MODULE_ENABLED   */
/*#define HAL_CAN_MODULE_ENABLED   */
/*#define HAL_CAN_LEGACY_MODULE_ENABLED   */
/*#define HAL_CEC_MODULE_ENABLED   */
/*#define HAL_CORTEX_MODULE_ENABLED   */
/*#define HAL_CRC_MODULE_ENABLED   */
/*#define HAL_DAC_MODULE_ENABLED   */
/*#define HAL_DMA_MODULE_ENABLED   */
/*#define HAL_ETH_MODULE_ENABLED   */
/*#define HAL_FLASH_MODULE_ENABLED   */
#define HAL_GPIO_MODULE_ENABLED
/* #define HAL_I2C_MODULE_ENABLED */
/*#define HAL_I2S_MODULE_ENABLED   */
/*#define HAL_IRDA_MODULE_ENABLED   */
#define HAL_IWDG_MODULE_ENABLED
/*#define HAL_NOR_MODULE_ENABLED   */
/*#define HAL_NAND_MODULE_ENABLED   */
/*#define HAL_PCCARD_MODULE_ENABLED   */
/*#define HAL_PCD_MODULE_ENABLED   */
/*#define HAL_HCD_MODULE_ENABLED   */
/*#define HAL_PWR_MODULE_ENABLED   */
/*#define HAL_RCC_MODULE_ENABLED   */
/*#define HAL_RTC_MODULE_ENABLED   */
/*#define HAL_SD_MODULE_ENABLED   */
/*#define HAL_MMC_MODULE_ENABLED   */
/*#define HAL_SDRAM_MODULE_ENABLED   */
/*#define HAL_SMARTCARD_MODULE_ENABLED   */
#define HAL_SPI_MODULE_ENABLED
/*#define HAL_SRAM_MODULE_ENABLED   */
#define HAL_TIM_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED
/*#define HAL_USART_MODULE_ENABLED   */
/*#define HAL_WWDG_MODULE_ENABLED   */

#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED

/* ########################## Oscillator Values adaptation ####################*/
/**
  * @brief Adjust the value of External High Speed oscillator (HSE) used in your application.
  *        This value is used by the RCC HAL module to compute the system frequency
  *        (when HSE is used as system clock source, directly or through the PLL).
  */
#if !defined  (HSE_VALUE)
  #define HSE_VALUE    8000000U /*!< Value of the External oscillator in Hz */
#endif /* HSE_VALUE */

#if !defined  (HSE_STARTUP_TIMEOUT)
  #define HSE_STARTUP_TIMEOUT    100U   /*!< Time out for HSE start up, in ms */
#endif /* HSE_STARTUP_TIMEOUT */

/**
  * @brief Internal High Speed oscillator (HSI) value.
  *        This value is used by the RCC HAL module to compute the system frequency
  *        (when HSI is used as system clock source, directly or through the PLL).
  */
#if !defined  (HSI_VALUE)
  #define HSI_VALUE    8000000U /*!< Value of the Internal oscillator in Hz*/
#endif /* HSI_VALUE */

/**
  * @brief Internal Low Speed oscillator (LSI) value.
  */
#if !defined  (LSI_VALUE)
 #define LSI_VALUE               40000U    /*!< LSI Typical Value in Hz */
#endif /* LSI_VALUE */                     /*!< Value of the Internal Low Speed oscillator in Hz
                                                The real value may vary depending on the variations
                                                in voltage and temperature. */

/**
  * @brief External Low Speed oscillator (LSE) value.
  *        This value is used by the UART, RTC HAL module to compute the system frequency
  */
#if !defined  (LSE_VALUE)
  #define LSE_VALUE    32768U /*!< Value of the External oscillator in Hz*/
#endif /* LSE_VALUE */

#if !defined  (LSE_STARTUP_TIMEOUT)
  #define LSE_STARTUP_TIMEOUT    5000U   /*!< Time out for LSE start up, in ms */
#endif /* LSE_STARTUP_TIMEOUT */

/* Tip: To avoid modifying this file each time you need to use different HSE,
   ===  you can define the HSE value in your toolchain compiler preprocessor. */

/* ########################### System Configuration ######################### */
/**
  * @brief This is the HAL system configuration section
  */
#define  VDD_VALUE                    3300U /*!< Value of VDD in mv */
#define  TICK_INT_PRIORITY            15U    /*!< tick interrupt priority (lowest by default)  */
#define  USE_RTOS                     0U
#define  PREFETCH_ENABLE              1U

#define  USE_HAL_ADC_REGISTER_CALLBACKS         0U /* ADC register callback disabled       */
#define  USE_HAL_CAN_REGISTER_CALLBACKS         0U /* CAN register callback disabled       */
#define  USE_HAL_CEC_REGISTER_CALLBACKS         0U /* CEC register callback disabled       */
#define  USE_HAL_DAC_REGISTER_CALLBACKS         0U /* DAC register callback disabled       */
#define  USE_HAL_ETH_REGISTER_CALLBACKS         0U /* ETH register callback disabled       */
#define  USE_HAL_HCD_REGISTER_CALLBACKS         0U /* HCD register callback disabled       */
#define  USE_HAL_I2C_REGISTER_CALLBACKS         0U /* I2C register callback disabled       */
#define  USE_HAL_I2S_REGISTER_CALLBACKS         0U /* I2S register callback disabled       */
#define  USE_HAL_MMC_REGISTER_CALLBACKS         0U /* MMC register callback disabled       */
#define  USE_HAL_NAND_REGISTER_CALLBACKS        0U /* NAND register callback disabled      */
#define  USE_HAL_NOR_REGISTER_CALLBACKS         0U /* NOR register callback disabled       */
#define  USE_HAL_PCCARD_REGISTER_CALLBACKS      0U /* PCCARD register callback disabled    */
#define  USE_HAL_PCD_REGISTER_CALLBACKS         0U /* PCD register callback disabled       */
#define  USE_HAL_RTC_REGISTER_CALLBACKS         0U /* RTC register callback disabled       */
#define  USE_HAL_SD_REGISTER_CALLBACKS          0U /* SD register callback disabled        */
#define  USE_HAL_SMARTCARD_REGISTER_CALLBACKS   0U /* SMARTCARD register callback disabled */
#define  USE_HAL_IRDA_REGISTER_CALLBACKS        0U /* IRDA register callback disabled      */
#define  USE_HAL_SRAM_REGISTER_CALLBACKS        0U /* SRAM register callback disabled      */
#define  USE_HAL_SPI_REGISTER_CALLBACKS         0U /* SPI register callback disabled       */
#define  USE_HAL_TIM_REGISTER_CALLBACKS         0U /* TIM register callback disabled       */
#define  USE_HAL_UART_REGISTER_CALLBACKS        0U /* UART register callback disabled      */
#define  USE_HAL_USART_REGISTER_CALLBACKS       0U /* USART register callback disabled     */
#define  USE_HAL_WWDG_REGISTER_CALLBACKS        0U /* WWDG register callback disabled      */

/* ########################## Assert Selection ############################## */
/**
  * @brief Uncomment the line below to expanse the "assert_param" macro in the
  *        HAL drivers code
  */
/* #define USE_FULL_ASSERT    1U */

/* ################## Ethernet peripheral configuration ##################### */

/* Section 1 : Ethernet peripheral configuration */

/* MAC ADDRESS: MAC_ADDR0:MAC_ADDR1:MAC_ADDR2:MAC_ADDR3:MAC_ADDR4:MAC_ADDR5 */
#define MAC_ADDR0   2U
#define MAC_ADDR1   0U
#define MAC_ADDR2   0U
#define MAC_ADDR3   0U
#define MAC_ADDR4   0U
#define MAC_ADDR5   0U

/* Definition of the Ethernet driver buffers size and count */
#define ETH_RX_BUF_SIZE                ETH_MAX_PACKET_SIZE /* buffer size for receive               */
#define ETH_TX_BUF_SIZE                ETH_MAX_PACKET_SIZE /* buffer size for transmit              */
#define ETH_RXBUFNB                    8U       /* 4 Rx buffers of size ETH_RX_BUF_SIZE  */
#define ETH_TXBUFNB                    4U       /* 4 Tx buffers of size ETH_TX_BUF_SIZE  */

/* Section 2: PHY configuration section */

/* DP83848_PHY_ADDRESS Address*/
#define DP83848_PHY_ADDRESS           0x01U
/* PHY Reset delay these values are based on a 1 ms Systick interrupt*/
#define PHY_RESET_DELAY                 0x000000FFU
/* PHY Configuration delay */
#define PHY_CONFIG_DELAY                0x00000FFFU

#define PHY_READ_TO                     0x0000FFFFU
#define PHY_WRITE_TO                    0x0000FFFFU

/* Section 3: Common PHY Registers */

#define PHY_BCR                         ((uint16_t)0x00)    /*!< Transceiver Basic Control Register   */
#define PHY_BSR                         ((uint16_t)0x01)    /*!< Transceiver Basic Status Register    */

#define PHY_RESET                       ((uint16_t)0x8000)  /*!< PHY Reset */
#define PHY_LOOPBACK                    ((uint16_t)0x4000)  /*!< Select loop-back mode */
#define PHY_FULLDUPLEX_100M             ((uint16_t)0x2100)  /*!< Set the full-duplex mode at 100 Mb/s */
#define PHY_HALFDUPLEX_100M             ((uint16_t)0x2000)  /*!< Set the half-duplex mode at 100 Mb/s */
#define PHY_FULLDUPLEX_10M              ((uint16_t)0x0100)  /*!< Set the full-duplex mode at 10 Mb/s  */
#define PHY_HALFDUPLEX_10M              ((uint16_t)0x0000)  /*!< Set the half-duplex mode at 10 Mb/s  */
#define PHY_AUTONEGOTIATION             ((uint16_t)0x1000)  /*!< Enable auto-negotiation function     */
#define PHY_RESTART_AUTONEGOTIATION     ((uint16_t)0x0200)  /*!< Restart auto-negotiation function    */
#define PHY_POWERDOWN                   ((uint16_t)0x0800)  /*!< Select the power down mode           */
#define PHY_ISOLATE                     ((uint16_t)0x0400)  /*!< Isolate PHY from MII                 */

#define PHY_AUTONEGO_COMPLETE           ((uint16_t)0x0020)  /*!< Auto-Negotiation process completed   */
#define PHY_LINKED_STATUS               ((uint16_t)0x0004)  /*!< Valid link established               */
#define PHY_JABBER_DETECTION            ((uint16_t)0x0002)  /*!< Jabber condition detected            */

/* Section 4: Extended PHY Registers */
#define PHY_SR                          ((uint16_t)0x10U)    /*!< PHY status register Offset                      */

#define PHY_SPEED_STATUS                ((uint16_t)0x0002U)  /*!< PHY Speed mask                                  */
#define PHY_DUPLEX_STATUS               ((uint16_t)0x0004U)  /*!< PHY Duplex mask                                 */

/* ################## SPI peripheral configuration ########################## */

/* CRC FEATURE: Use to activate CRC feature inside HAL SPI Driver
* Activated: CRC code is present inside driver
* Deactivated: CRC code cleaned from driver
*/

#define USE_SPI_CRC                     0U

/* Includes ------------------------------------------------------------------*/
/**
  * @brief Include module's header file
  */

#ifdef HAL_RCC_MODULE_ENABLED
#include "stm32f1xx_hal_rcc.h"
#endif /* HAL_RCC_MODULE_ENABLED */

#ifdef HAL_GPIO_MODULE_ENABLED
#include "stm32f1xx_hal_gpio.h"
#endif /* HAL_GPIO_MODULE_ENABLED */

#ifdef HAL_EXTI_MODULE_ENABLED
#include "stm32f1xx_hal_exti.h"
#endif /* HAL_EXTI_MODULE_ENABLED */

#ifdef HAL_DMA_MODULE_ENABLED
#include "stm32f1xx_hal_dma.h"
#endif /* HAL_DMA_MODULE_ENABLED */

#ifdef HAL_ETH_MODULE_ENABLED
#include "stm32f1xx_hal_eth.h"
#endif /* HAL_ETH_MODULE_ENABLED */

#ifdef HAL_CAN_MODULE_ENABLED
#include "stm32f1xx_hal_can.h"
#endif /* HAL_CAN_MODULE_ENABLED */

#ifdef HAL_CAN_LEGACY_MODULE_ENABLED
  #include "Legacy/stm32f1xx_hal_can_legacy.h"
#endif /* HAL_CAN_LEGACY_MODULE_ENABLED */

#ifdef HAL_CEC_MODULE_ENABLED
#include "stm32f1xx_hal_cec.h"
#endif /* HAL_CEC_MODULE_ENABLED */

#ifdef HAL_CORTEX_MODULE_ENABLED
#include "stm32f1xx_hal_cortex.h"
#endif /* HAL_CORTEX_MODULE_ENABLED */

#ifdef HAL_ADC_MODULE_ENABLED
#include "stm32f1xx_hal_adc.h"
#endif /* HAL_ADC_MODULE_ENABLED */

#ifdef HAL_CRC_MODULE_ENABLED
#include "stm32f1xx_hal_crc.h"
#endif /* HAL_CRC_MODULE_ENABLED */

#ifdef HAL_DAC_MODULE_ENABLED
#include "stm32f1xx_hal_dac.h"
#endif /* HAL_DAC_MODULE_ENABLED */

#ifdef HAL_FLASH_MODULE_ENABLED
#include "stm32f1xx_hal_flash.h"
#endif /* HAL_FLASH_MODULE_ENABLED */

#ifdef HAL_SRAM_MODULE_ENABLED
#include "stm32f1xx_hal_sram.h"
#endif /* HAL_SRAM_MODULE_ENABLED */

#ifdef HAL_NOR_MODULE_ENABLED
#include "stm32f1xx_hal_nor.h"
#endif /* HAL_NOR_MODULE_ENABLED */

#ifdef HAL_I2C_MODULE_ENABLED
#include "stm32f1xx_hal_i2c.h"
#endif /* HAL_I2C_MODULE_ENABLED */

#ifdef HAL_I2S_MODULE_ENABLED
#include "stm32f1xx_hal_i2s.h"
#endif /* HAL_I2S_MODULE_ENABLED */

#ifdef HAL_IWDG_MODULE_ENABLED
#include "stm32f1xx_hal_iwdg.h"
#endif /* HAL_IWDG_MODULE_ENABLED */

#ifdef HAL_PWR_MODULE_ENABLED
#include "stm32f1xx_hal_pwr.h"
#endif /* HAL_PWR_MODULE_ENABLED */

#ifdef HAL_RTC_MODULE_ENABLED
#include "stm32f1xx_hal_rtc.h"
#endif /* HAL_RTC_MODULE_ENABLED */

#ifdef HAL_PCCARD_MODULE_ENABLED
#include "stm32f1xx_hal_pccard.h"
#endif /* HAL_PCCARD_MODULE_ENABLED */

#ifdef HAL_SD_MODULE_ENABLED
#include "stm32f1xx_hal_sd.h"
#endif /* HAL_SD_MODULE_ENABLED */

#ifdef HAL_NAND_MODULE_ENABLED
#include "stm32f1xx_hal_nand.h"
#endif /* HAL_NAND_MODULE_ENABLED */

#ifdef HAL_SPI_MODULE_ENABLED
#include "stm32f1xx_hal_spi.h"
#endif /* HAL_SPI_MODULE_ENABLED */

#ifdef HAL_TIM_MODULE_ENABLED
#include "stm32f1xx_hal_tim.h"
#endif /* HAL_TIM_MODULE_ENABLED */

#ifdef HAL_UART_MODULE_ENABLED
#include "stm32f1xx_hal_uart.h"
#endif /* HAL_UART_MODULE_ENABLED */

#ifdef HAL_USART_MODULE_ENABLED
#include "stm32f1xx_hal_usart.h"
#endif /* HAL_USART_MODULE_ENABLED */

#ifdef HAL_IRDA_MODULE_ENABLED
#include "stm32f1xx_hal_irda.h"
#endif /* HAL_IRDA_MODULE_ENABLED */

#ifdef HAL_SMARTCARD_MODULE_ENABLED
#include "stm32f1xx_hal_smartcard.h"
#endif /* HAL_SMARTCARD_MODULE_ENABLED */

#ifdef HAL_WWDG_MODULE_ENABLED
#include "stm32f1xx_hal_wwdg.h"
#endif /* HAL_WWDG_MODULE_ENABLED */

#ifdef HAL_PCD_MODULE_ENABLED
#include "stm32f1xx_hal_pcd.h"
#endif /* HAL_PCD_MODULE_ENABLED */

#ifdef HAL_HCD_MODULE_ENABLED
#include "stm32f1xx_hal_hcd.h"
#endif /* HAL_HCD_MODULE_ENABLED */

#ifdef HAL_MMC_MODULE_ENABLED
#include "stm32f1xx_hal_mmc.h"
#endif /* HAL_MMC_MODULE_ENABLED */

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT
/**
  * @brief  The assert_param macro is used for function's parameters check.
  * @param  expr If expr is false, it calls assert_failed function
  *         which reports the name of the source file and the source
  *         line number of the call that failed.
  *         If expr is true, it returns no value.
  * @retval None
  */
#define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
/* Exported functions ------------------------------------------------------- */
void assert_failed(uint8_t* file, uint32_t line);
#else
#define assert_param(expr) ((void)0U)
#endif /* USE_FULL_ASSERT */

#ifdef __cplusplus
}
#endif

#endif /* __STM32F1xx_HAL_CONF_H */
```


#### MDK-ARM/stm32_001/stm32_001.sct  (15 行)

> APP 分散加载：0x08002800 / 53KB

```text
; *************************************************************
; *** Scatter-Loading Description File generated by uVision ***
; *************************************************************

LR_IROM1 0x08002800 0x0000D400  {    ; load region size_region
  ER_IROM1 0x08002800 0x0000D400  {  ; load address = execution address
   *.o (RESET, +First)
   *(InRoot$$Sections)
   .ANY (+RO)
  }
  RW_IRAM1 0x20000000 0x00005000  {  ; RW data
   .ANY (+RW +ZI)
  }
}
```


#### MDK-ARM/stm32_001.uvprojx  (1007 行)

> APP Keil 工程文件

```xml
<?xml version="1.0" encoding="UTF-8" standalone="no" ?>
<Project xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="project_projx.xsd">

  <SchemaVersion>2.1</SchemaVersion>

  <Header>### uVision Project, (C) Keil Software</Header>

  <Targets>
    <Target>
      <TargetName>stm32_001</TargetName>
      <ToolsetNumber>0x4</ToolsetNumber>
      <ToolsetName>ARM-ADS</ToolsetName>
      <pCCUsed>5060750::V5.06 update 6 (build 750)::ARMCC</pCCUsed>
      <uAC6>0</uAC6>
      <TargetOption>
        <TargetCommonOption>
          <Device>STM32F103C8</Device>
          <Vendor>STMicroelectronics</Vendor>
          <PackID>Keil.STM32F1xx_DFP.1.1.0</PackID>
          <PackURL>http://www.keil.com/pack/</PackURL>
          <Cpu>IRAM(0x20000000-0x20004FFF) IROM(0x8000000-0x800FFFF)  CLOCK(8000000) CPUTYPE("Cortex-M3") TZ</Cpu>
          <FlashUtilSpec></FlashUtilSpec>
          <StartupFile></StartupFile>
          <FlashDriverDll></FlashDriverDll>
          <DeviceId>0</DeviceId>
          <RegisterFile></RegisterFile>
          <MemoryEnv></MemoryEnv>
          <Cmp></Cmp>
          <Asm></Asm>
          <Linker></Linker>
          <OHString></OHString>
          <InfinionOptionDll></InfinionOptionDll>
          <SLE66CMisc></SLE66CMisc>
          <SLE66AMisc></SLE66AMisc>
          <SLE66LinkerMisc></SLE66LinkerMisc>
          <SFDFile>$$Device:STM32F103C8$SVD\STM32F103xx.svd</SFDFile>
          <bCustSvd>0</bCustSvd>
          <UseEnv>0</UseEnv>
          <BinPath></BinPath>
          <IncludePath></IncludePath>
          <LibPath></LibPath>
          <RegisterFilePath></RegisterFilePath>
          <DBRegisterFilePath></DBRegisterFilePath>
          <TargetStatus>
            <Error>0</Error>
            <ExitCodeStop>0</ExitCodeStop>
            <ButtonStop>0</ButtonStop>
            <NotGenerated>0</NotGenerated>
            <InvalidFlash>1</InvalidFlash>
          </TargetStatus>
          <OutputDirectory>stm32_001\</OutputDirectory>
          <OutputName>stm32_001</OutputName>
          <CreateExecutable>1</CreateExecutable>
          <CreateLib>0</CreateLib>
          <CreateHexFile>1</CreateHexFile>
          <DebugInformation>1</DebugInformation>
          <BrowseInformation>1</BrowseInformation>
          <ListingPath></ListingPath>
          <HexFormatSelection>1</HexFormatSelection>
          <Merge32K>0</Merge32K>
          <CreateBatchFile>0</CreateBatchFile>
          <BeforeCompile>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopU1X>0</nStopU1X>
            <nStopU2X>0</nStopU2X>
          </BeforeCompile>
          <BeforeMake>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopB1X>0</nStopB1X>
            <nStopB2X>0</nStopB2X>
          </BeforeMake>
          <AfterMake>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopA1X>0</nStopA1X>
            <nStopA2X>0</nStopA2X>
          </AfterMake>
          <SelectedForBatchBuild>1</SelectedForBatchBuild>
          <SVCSIdString></SVCSIdString>
        </TargetCommonOption>
        <CommonProperty>
          <UseCPPCompiler>0</UseCPPCompiler>
          <RVCTCodeConst>0</RVCTCodeConst>
          <RVCTZI>0</RVCTZI>
          <RVCTOtherData>0</RVCTOtherData>
          <ModuleSelection>0</ModuleSelection>
          <IncludeInBuild>1</IncludeInBuild>
          <AlwaysBuild>0</AlwaysBuild>
          <GenerateAssemblyFile>0</GenerateAssemblyFile>
          <AssembleAssemblyFile>0</AssembleAssemblyFile>
          <PublicsOnly>0</PublicsOnly>
          <StopOnExitCode>3</StopOnExitCode>
          <CustomArgument></CustomArgument>
          <IncludeLibraryModules></IncludeLibraryModules>
          <ComprImg>0</ComprImg>
        </CommonProperty>
        <DllOption>
          <SimDllName>SARMCM3.DLL</SimDllName>
          <SimDllArguments>-REMAP</SimDllArguments>
          <SimDlgDll>DCM.DLL</SimDlgDll>
          <SimDlgDllArguments>-pCM3</SimDlgDllArguments>
          <TargetDllName>SARMCM3.DLL</TargetDllName>
          <TargetDllArguments></TargetDllArguments>
          <TargetDlgDll>TCM.DLL</TargetDlgDll>
          <TargetDlgDllArguments>-pCM3</TargetDlgDllArguments>
        </DllOption>
        <DebugOption>
          <OPTHX>
            <HexSelection>1</HexSelection>
            <HexRangeLowAddress>0</HexRangeLowAddress>
            <HexRangeHighAddress>0</HexRangeHighAddress>
            <HexOffset>0</HexOffset>
            <Oh166RecLen>16</Oh166RecLen>
          </OPTHX>
        </DebugOption>
        <Utilities>
          <Flash1>
            <UseTargetDll>1</UseTargetDll>
            <UseExternalTool>0</UseExternalTool>
            <RunIndependent>0</RunIndependent>
            <UpdateFlashBeforeDebugging>1</UpdateFlashBeforeDebugging>
            <Capability>1</Capability>
            <DriverSelection>4101</DriverSelection>
          </Flash1>
          <bUseTDR>1</bUseTDR>
          <Flash2>BIN\UL2V8M.DLL</Flash2>
          <Flash3></Flash3>
          <Flash4></Flash4>
          <pFcarmOut></pFcarmOut>
          <pFcarmGrp></pFcarmGrp>
          <pFcArmRoot></pFcArmRoot>
          <FcArmLst>0</FcArmLst>
        </Utilities>
        <TargetArmAds>
          <ArmAdsMisc>
            <GenerateListings>0</GenerateListings>
            <asHll>1</asHll>
            <asAsm>1</asAsm>
            <asMacX>1</asMacX>
            <asSyms>1</asSyms>
            <asFals>1</asFals>
            <asDbgD>1</asDbgD>
            <asForm>1</asForm>
            <ldLst>0</ldLst>
            <ldmm>1</ldmm>
            <ldXref>1</ldXref>
            <BigEnd>0</BigEnd>
            <AdsALst>1</AdsALst>
            <AdsACrf>1</AdsACrf>
            <AdsANop>0</AdsANop>
            <AdsANot>0</AdsANot>
            <AdsLLst>1</AdsLLst>
            <AdsLmap>1</AdsLmap>
            <AdsLcgr>1</AdsLcgr>
            <AdsLsym>1</AdsLsym>
            <AdsLszi>1</AdsLszi>
            <AdsLtoi>1</AdsLtoi>
            <AdsLsun>1</AdsLsun>
            <AdsLven>1</AdsLven>
            <AdsLsxf>1</AdsLsxf>
            <RvctClst>0</RvctClst>
            <GenPPlst>0</GenPPlst>
            <AdsCpuType>"Cortex-M3"</AdsCpuType>
            <RvctDeviceName></RvctDeviceName>
            <mOS>0</mOS>
            <uocRom>0</uocRom>
            <uocRam>0</uocRam>
            <hadIROM>1</hadIROM>
            <hadIRAM>1</hadIRAM>
            <hadXRAM>0</hadXRAM>
            <uocXRam>0</uocXRam>
            <RvdsVP>0</RvdsVP>
            <hadIRAM2>0</hadIRAM2>
            <hadIROM2>0</hadIROM2>
            <StupSel>8</StupSel>
            <useUlib>1</useUlib>
            <EndSel>0</EndSel>
            <uLtcg>0</uLtcg>
            <nSecure>0</nSecure>
            <RoSelD>3</RoSelD>
            <RwSelD>4</RwSelD>
            <CodeSel>0</CodeSel>
            <OptFeed>0</OptFeed>
            <NoZi1>0</NoZi1>
            <NoZi2>0</NoZi2>
            <NoZi3>0</NoZi3>
            <NoZi4>0</NoZi4>
            <NoZi5>0</NoZi5>
            <Ro1Chk>0</Ro1Chk>
            <Ro2Chk>0</Ro2Chk>
            <Ro3Chk>0</Ro3Chk>
            <Ir1Chk>1</Ir1Chk>
            <Ir2Chk>0</Ir2Chk>
            <Ra1Chk>0</Ra1Chk>
            <Ra2Chk>0</Ra2Chk>
            <Ra3Chk>0</Ra3Chk>
            <Im1Chk>1</Im1Chk>
            <Im2Chk>0</Im2Chk>
            <OnChipMemories>
              <Ocm1>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm1>
              <Ocm2>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm2>
              <Ocm3>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm3>
              <Ocm4>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm4>
              <Ocm5>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm5>
              <Ocm6>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm6>
              <IRAM>
                <Type>0</Type>
                <StartAddress>0x20000000</StartAddress>
                <Size>0x5000</Size>
              </IRAM>
              <IROM>
                <Type>1</Type>
                <StartAddress>0x8000000</StartAddress>
                <Size>0x10000</Size>
              </IROM>
              <XRAM>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </XRAM>
              <OCR_RVCT1>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT1>
              <OCR_RVCT2>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT2>
              <OCR_RVCT3>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT3>
              <OCR_RVCT4>
                <Type>1</Type>
                <StartAddress>0x8002800</StartAddress>
                <Size>0xd400</Size>
              </OCR_RVCT4>
              <OCR_RVCT5>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT5>
              <OCR_RVCT6>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT6>
              <OCR_RVCT7>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT7>
              <OCR_RVCT8>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT8>
              <OCR_RVCT9>
                <Type>0</Type>
                <StartAddress>0x20000000</StartAddress>
                <Size>0x5000</Size>
              </OCR_RVCT9>
              <OCR_RVCT10>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT10>
            </OnChipMemories>
            <RvctStartVector></RvctStartVector>
          </ArmAdsMisc>
          <Cads>
            <interw>1</interw>
            <Optim>4</Optim>
            <oTime>0</oTime>
            <SplitLS>0</SplitLS>
            <OneElfS>1</OneElfS>
            <Strict>0</Strict>
            <EnumInt>0</EnumInt>
            <PlainCh>0</PlainCh>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <wLevel>2</wLevel>
            <uThumb>0</uThumb>
            <uSurpInc>0</uSurpInc>
            <uC99>1</uC99>
            <uGnu>0</uGnu>
            <useXO>0</useXO>
            <v6Lang>5</v6Lang>
            <v6LangP>3</v6LangP>
            <vShortEn>1</vShortEn>
            <vShortWch>1</vShortWch>
            <v6Lto>0</v6Lto>
            <v6WtE>0</v6WtE>
            <v6Rtti>0</v6Rtti>
            <VariousControls>
              <MiscControls></MiscControls>
              <Define>USE_HAL_DRIVER,STM32F103xB</Define>
              <Undefine></Undefine>
              <IncludePath>../Core/Inc;../Drivers/STM32F1xx_HAL_Driver/Inc;../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy;../Middlewares/Third_Party/FreeRTOS/Source/include;../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM3;../Drivers/CMSIS/Device/ST/STM32F1xx/Include;../Drivers/CMSIS/Include;../Core/Src;../BSP/Inc;../BSP/Src;../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2</IncludePath>
            </VariousControls>
          </Cads>
          <Aads>
            <interw>1</interw>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <thumb>0</thumb>
            <SplitLS>0</SplitLS>
            <SwStkChk>0</SwStkChk>
            <NoWarn>0</NoWarn>
            <uSurpInc>0</uSurpInc>
            <useXO>0</useXO>
            <uClangAs>0</uClangAs>
            <VariousControls>
              <MiscControls></MiscControls>
              <Define></Define>
              <Undefine></Undefine>
              <IncludePath>../Core/Inc;../Drivers/STM32F1xx_HAL_Driver/Inc;../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy;../Middlewares/Third_Party/FreeRTOS/Source/include;../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS;../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM3;../Drivers/CMSIS/Device/ST/STM32F1xx/Include;../Drivers/CMSIS/Include</IncludePath>
            </VariousControls>
          </Aads>
          <LDads>
            <umfTarg>1</umfTarg>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <noStLib>0</noStLib>
            <RepFail>1</RepFail>
            <useFile>1</useFile>
            <TextAddressRange></TextAddressRange>
            <DataAddressRange></DataAddressRange>
            <pXoBase></pXoBase>
            <ScatterFile>stm32_001\stm32_001.sct</ScatterFile>
            <IncludeLibs></IncludeLibs>
            <IncludeLibsPath></IncludeLibsPath>
            <Misc></Misc>
            <LinkerInputFile></LinkerInputFile>
            <DisabledWarnings></DisabledWarnings>
          </LDads>
        </TargetArmAds>
      </TargetOption>
      <Groups>
        <Group>
          <GroupName>Application/MDK-ARM</GroupName>
          <Files>
            <File>
              <FileName>startup_stm32f103xb.s</FileName>
              <FileType>2</FileType>
              <FilePath>startup_stm32f103xb.s</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Application/User/BSP</GroupName>
          <Files>
            <File>
              <FileName>bsp_dht11.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_dht11.c</FilePath>
            </File>
            <File>
              <FileName>bsp_esp8266.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_esp8266.c</FilePath>
            </File>
            <File>
              <FileName>bsp_hc_sr04.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_hc_sr04.c</FilePath>
            </File>
            <File>
              <FileName>bsp_hx711.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_hx711.c</FilePath>
            </File>
            <File>
              <FileName>bsp_KeyLedBuzzer.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_KeyLedBuzzer.c</FilePath>
            </File>
            <File>
              <FileName>bsp_rc522.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_rc522.c</FilePath>
            </File>
            <File>
              <FileName>bsp_servo.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_servo.c</FilePath>
            </File>
            <File>
              <FileName>bsp_w25qxx.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\BSP\Src\bsp_w25qxx.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Application/User/Core</GroupName>
          <Files>
            <File>
              <FileName>app_common.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_common.c</FilePath>
            </File>
            <File>
              <FileName>app_rfid.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_rfid.c</FilePath>
            </File>
            <File>
              <FileName>app_sensor.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_sensor.c</FilePath>
            </File>
            <File>
              <FileName>app_trace.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_trace.c</FilePath>
            </File>
            <File>
              <FileName>app_health.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_health.c</FilePath>
            </File>
            <File>
              <FileName>app_storage.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_storage.c</FilePath>
            </File>
            <File>
              <FileName>app_esp8266.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_esp8266.c</FilePath>
            </File>
            <File>
              <FileName>app_ota.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Core\Src\app_ota.c</FilePath>
            </File>
            <File>
              <FileName>main.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/main.c</FilePath>
            </File>
            <File>
              <FileName>gpio.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/gpio.c</FilePath>
            </File>
            <File>
              <FileName>freertos.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/freertos.c</FilePath>
            </File>
            <File>
              <FileName>iwdg.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/iwdg.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>spi.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/spi.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>tim.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/tim.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>usart.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/usart.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_it.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/stm32f1xx_it.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_msp.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/stm32f1xx_hal_msp.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_timebase_tim.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/stm32f1xx_hal_timebase_tim.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Drivers/STM32F1xx_HAL_Driver</GroupName>
          <Files>
            <File>
              <FileName>stm32f1xx_hal_gpio_ex.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_tim.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_tim_ex.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_rcc.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_rcc_ex.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_gpio.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_dma.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_cortex.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_pwr.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_flash.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_flash_ex.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_exti.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c</FilePath>
            </File>
            <File>
              <FileName>stm32f1xx_hal_iwdg.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_iwdg.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>stm32f1xx_hal_spi.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>stm32f1xx_hal_uart.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Drivers/CMSIS</GroupName>
          <Files>
            <File>
              <FileName>system_stm32f1xx.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/system_stm32f1xx.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Middlewares/FreeRTOS</GroupName>
          <Files>
            <File>
              <FileName>croutine.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/croutine.c</FilePath>
            </File>
            <File>
              <FileName>event_groups.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/event_groups.c</FilePath>
            </File>
            <File>
              <FileName>list.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/list.c</FilePath>
            </File>
            <File>
              <FileName>queue.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/queue.c</FilePath>
            </File>
            <File>
              <FileName>stream_buffer.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c</FilePath>
            </File>
            <File>
              <FileName>tasks.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/tasks.c</FilePath>
            </File>
            <File>
              <FileName>timers.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/timers.c</FilePath>
            </File>
            <File>
              <FileName>cmsis_os2.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c</FilePath>
              <FileOption>
                <CommonProperty>
                  <UseCPPCompiler>2</UseCPPCompiler>
                  <RVCTCodeConst>0</RVCTCodeConst>
                  <RVCTZI>0</RVCTZI>
                  <RVCTOtherData>0</RVCTOtherData>
                  <ModuleSelection>0</ModuleSelection>
                  <IncludeInBuild>1</IncludeInBuild>
                  <AlwaysBuild>2</AlwaysBuild>
                  <GenerateAssemblyFile>2</GenerateAssemblyFile>
                  <AssembleAssemblyFile>2</AssembleAssemblyFile>
                  <PublicsOnly>2</PublicsOnly>
                  <StopOnExitCode>11</StopOnExitCode>
                  <CustomArgument></CustomArgument>
                  <IncludeLibraryModules></IncludeLibraryModules>
                  <ComprImg>1</ComprImg>
                </CommonProperty>
                <FileArmAds>
                  <Cads>
                    <interw>2</interw>
                    <Optim>0</Optim>
                    <oTime>2</oTime>
                    <SplitLS>2</SplitLS>
                    <OneElfS>2</OneElfS>
                    <Strict>2</Strict>
                    <EnumInt>2</EnumInt>
                    <PlainCh>2</PlainCh>
                    <Ropi>2</Ropi>
                    <Rwpi>2</Rwpi>
                    <wLevel>0</wLevel>
                    <uThumb>2</uThumb>
                    <uSurpInc>2</uSurpInc>
                    <uC99>2</uC99>
                    <uGnu>2</uGnu>
                    <useXO>2</useXO>
                    <v6Lang>0</v6Lang>
                    <v6LangP>0</v6LangP>
                    <vShortEn>2</vShortEn>
                    <vShortWch>2</vShortWch>
                    <v6Lto>2</v6Lto>
                    <v6WtE>2</v6WtE>
                    <v6Rtti>2</v6Rtti>
                    <VariousControls>
                      <MiscControls></MiscControls>
                      <Define></Define>
                      <Undefine></Undefine>
                      <IncludePath></IncludePath>
                    </VariousControls>
                  </Cads>
                </FileArmAds>
              </FileOption>
            </File>
            <File>
              <FileName>heap_4.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c</FilePath>
            </File>
            <File>
              <FileName>port.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM3/port.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>::CMSIS</GroupName>
        </Group>
      </Groups>
    </Target>
  </Targets>

  <RTE>
    <apis/>
    <components>
      <component Cclass="CMSIS" Cgroup="CORE" Cvendor="ARM" Cversion="4.3.0" condition="CMSIS Core">
        <package name="CMSIS" schemaVersion="1.3" url="http://www.keil.com/pack/" vendor="ARM" version="4.5.0"/>
        <targetInfos>
          <targetInfo name="stm32_001"/>
        </targetInfos>
      </component>
    </components>
    <files/>
  </RTE>

</Project>
```


#### MDK-ARM_Bootloader/bootloader.uvprojx  (436 行)

> Bootloader Keil 工程文件

```xml
<?xml version="1.0" encoding="UTF-8" standalone="no" ?>
<Project xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="project_projx.xsd">

  <SchemaVersion>2.1</SchemaVersion>

  <Header>### uVision Project, (C) Keil Software</Header>

  <Targets>
    <Target>
      <TargetName>stm32_001</TargetName>
      <ToolsetNumber>0x4</ToolsetNumber>
      <ToolsetName>ARM-ADS</ToolsetName>
      <pCCUsed>5060750::V5.06 update 6 (build 750)::ARMCC</pCCUsed>
      <uAC6>0</uAC6>
      <TargetOption>
        <TargetCommonOption>
          <Device>STM32F103C8</Device>
          <Vendor>STMicroelectronics</Vendor>
          <PackID>Keil.STM32F1xx_DFP.1.1.0</PackID>
          <PackURL>http://www.keil.com/pack/</PackURL>
          <Cpu>IRAM(0x20000000-0x20004FFF) IROM(0x8000000-0x800FFFF)  CLOCK(8000000) CPUTYPE("Cortex-M3") TZ</Cpu>
          <FlashUtilSpec></FlashUtilSpec>
          <StartupFile></StartupFile>
          <FlashDriverDll></FlashDriverDll>
          <DeviceId>0</DeviceId>
          <RegisterFile></RegisterFile>
          <MemoryEnv></MemoryEnv>
          <Cmp></Cmp>
          <Asm></Asm>
          <Linker></Linker>
          <OHString></OHString>
          <InfinionOptionDll></InfinionOptionDll>
          <SLE66CMisc></SLE66CMisc>
          <SLE66AMisc></SLE66AMisc>
          <SLE66LinkerMisc></SLE66LinkerMisc>
          <SFDFile>$$Device:STM32F103C8$SVD\STM32F103xx.svd</SFDFile>
          <bCustSvd>0</bCustSvd>
          <UseEnv>0</UseEnv>
          <BinPath></BinPath>
          <IncludePath></IncludePath>
          <LibPath></LibPath>
          <RegisterFilePath></RegisterFilePath>
          <DBRegisterFilePath></DBRegisterFilePath>
          <TargetStatus>
            <Error>0</Error>
            <ExitCodeStop>0</ExitCodeStop>
            <ButtonStop>0</ButtonStop>
            <NotGenerated>0</NotGenerated>
            <InvalidFlash>1</InvalidFlash>
          </TargetStatus>
          <OutputDirectory>stm32_001\</OutputDirectory>
          <OutputName>bootloader</OutputName>
          <CreateExecutable>1</CreateExecutable>
          <CreateLib>0</CreateLib>
          <CreateHexFile>1</CreateHexFile>
          <DebugInformation>1</DebugInformation>
          <BrowseInformation>1</BrowseInformation>
          <ListingPath></ListingPath>
          <HexFormatSelection>1</HexFormatSelection>
          <Merge32K>0</Merge32K>
          <CreateBatchFile>0</CreateBatchFile>
          <BeforeCompile>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopU1X>0</nStopU1X>
            <nStopU2X>0</nStopU2X>
          </BeforeCompile>
          <BeforeMake>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopB1X>0</nStopB1X>
            <nStopB2X>0</nStopB2X>
          </BeforeMake>
          <AfterMake>
            <RunUserProg1>0</RunUserProg1>
            <RunUserProg2>0</RunUserProg2>
            <UserProg1Name></UserProg1Name>
            <UserProg2Name></UserProg2Name>
            <UserProg1Dos16Mode>0</UserProg1Dos16Mode>
            <UserProg2Dos16Mode>0</UserProg2Dos16Mode>
            <nStopA1X>0</nStopA1X>
            <nStopA2X>0</nStopA2X>
          </AfterMake>
          <SelectedForBatchBuild>1</SelectedForBatchBuild>
          <SVCSIdString></SVCSIdString>
        </TargetCommonOption>
        <CommonProperty>
          <UseCPPCompiler>0</UseCPPCompiler>
          <RVCTCodeConst>0</RVCTCodeConst>
          <RVCTZI>0</RVCTZI>
          <RVCTOtherData>0</RVCTOtherData>
          <ModuleSelection>0</ModuleSelection>
          <IncludeInBuild>1</IncludeInBuild>
          <AlwaysBuild>0</AlwaysBuild>
          <GenerateAssemblyFile>0</GenerateAssemblyFile>
          <AssembleAssemblyFile>0</AssembleAssemblyFile>
          <PublicsOnly>0</PublicsOnly>
          <StopOnExitCode>3</StopOnExitCode>
          <CustomArgument></CustomArgument>
          <IncludeLibraryModules></IncludeLibraryModules>
          <ComprImg>0</ComprImg>
        </CommonProperty>
        <DllOption>
          <SimDllName>SARMCM3.DLL</SimDllName>
          <SimDllArguments>-REMAP</SimDllArguments>
          <SimDlgDll>DCM.DLL</SimDlgDll>
          <SimDlgDllArguments>-pCM3</SimDlgDllArguments>
          <TargetDllName>SARMCM3.DLL</TargetDllName>
          <TargetDllArguments></TargetDllArguments>
          <TargetDlgDll>TCM.DLL</TargetDlgDll>
          <TargetDlgDllArguments>-pCM3</TargetDlgDllArguments>
        </DllOption>
        <DebugOption>
          <OPTHX>
            <HexSelection>1</HexSelection>
            <HexRangeLowAddress>0</HexRangeLowAddress>
            <HexRangeHighAddress>0</HexRangeHighAddress>
            <HexOffset>0</HexOffset>
            <Oh166RecLen>16</Oh166RecLen>
          </OPTHX>
        </DebugOption>
        <Utilities>
          <Flash1>
            <UseTargetDll>1</UseTargetDll>
            <UseExternalTool>0</UseExternalTool>
            <RunIndependent>0</RunIndependent>
            <UpdateFlashBeforeDebugging>1</UpdateFlashBeforeDebugging>
            <Capability>1</Capability>
            <DriverSelection>4101</DriverSelection>
          </Flash1>
          <bUseTDR>1</bUseTDR>
          <Flash2>BIN\UL2CM3.DLL</Flash2>
          <Flash3></Flash3>
          <Flash4></Flash4>
          <pFcarmOut></pFcarmOut>
          <pFcarmGrp></pFcarmGrp>
          <pFcArmRoot></pFcArmRoot>
          <FcArmLst>0</FcArmLst>
        </Utilities>
        <TargetArmAds>
          <ArmAdsMisc>
            <GenerateListings>0</GenerateListings>
            <asHll>1</asHll>
            <asAsm>1</asAsm>
            <asMacX>1</asMacX>
            <asSyms>1</asSyms>
            <asFals>1</asFals>
            <asDbgD>1</asDbgD>
            <asForm>1</asForm>
            <ldLst>0</ldLst>
            <ldmm>1</ldmm>
            <ldXref>1</ldXref>
            <BigEnd>0</BigEnd>
            <AdsALst>1</AdsALst>
            <AdsACrf>1</AdsACrf>
            <AdsANop>0</AdsANop>
            <AdsANot>0</AdsANot>
            <AdsLLst>1</AdsLLst>
            <AdsLmap>1</AdsLmap>
            <AdsLcgr>1</AdsLcgr>
            <AdsLsym>1</AdsLsym>
            <AdsLszi>1</AdsLszi>
            <AdsLtoi>1</AdsLtoi>
            <AdsLsun>1</AdsLsun>
            <AdsLven>1</AdsLven>
            <AdsLsxf>1</AdsLsxf>
            <RvctClst>0</RvctClst>
            <GenPPlst>0</GenPPlst>
            <AdsCpuType>"Cortex-M3"</AdsCpuType>
            <RvctDeviceName></RvctDeviceName>
            <mOS>0</mOS>
            <uocRom>0</uocRom>
            <uocRam>0</uocRam>
            <hadIROM>1</hadIROM>
            <hadIRAM>1</hadIRAM>
            <hadXRAM>0</hadXRAM>
            <uocXRam>0</uocXRam>
            <RvdsVP>0</RvdsVP>
            <hadIRAM2>0</hadIRAM2>
            <hadIROM2>0</hadIROM2>
            <StupSel>8</StupSel>
            <useUlib>1</useUlib>
            <EndSel>0</EndSel>
            <uLtcg>0</uLtcg>
            <nSecure>0</nSecure>
            <RoSelD>3</RoSelD>
            <RwSelD>4</RwSelD>
            <CodeSel>0</CodeSel>
            <OptFeed>0</OptFeed>
            <NoZi1>0</NoZi1>
            <NoZi2>0</NoZi2>
            <NoZi3>0</NoZi3>
            <NoZi4>0</NoZi4>
            <NoZi5>0</NoZi5>
            <Ro1Chk>0</Ro1Chk>
            <Ro2Chk>0</Ro2Chk>
            <Ro3Chk>0</Ro3Chk>
            <Ir1Chk>1</Ir1Chk>
            <Ir2Chk>0</Ir2Chk>
            <Ra1Chk>0</Ra1Chk>
            <Ra2Chk>0</Ra2Chk>
            <Ra3Chk>0</Ra3Chk>
            <Im1Chk>1</Im1Chk>
            <Im2Chk>0</Im2Chk>
            <OnChipMemories>
              <Ocm1>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm1>
              <Ocm2>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm2>
              <Ocm3>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm3>
              <Ocm4>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm4>
              <Ocm5>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm5>
              <Ocm6>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </Ocm6>
              <IRAM>
                <Type>0</Type>
                <StartAddress>0x20000000</StartAddress>
                <Size>0x5000</Size>
              </IRAM>
              <IROM>
                <Type>1</Type>
                <StartAddress>0x8000000</StartAddress>
                <Size>0x10000</Size>
              </IROM>
              <XRAM>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </XRAM>
              <OCR_RVCT1>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT1>
              <OCR_RVCT2>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT2>
              <OCR_RVCT3>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT3>
              <OCR_RVCT4>
                <Type>1</Type>
                <StartAddress>0x8000000</StartAddress>
                <Size>0x10000</Size>
              </OCR_RVCT4>
              <OCR_RVCT5>
                <Type>1</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT5>
              <OCR_RVCT6>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT6>
              <OCR_RVCT7>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT7>
              <OCR_RVCT8>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT8>
              <OCR_RVCT9>
                <Type>0</Type>
                <StartAddress>0x20000000</StartAddress>
                <Size>0x5000</Size>
              </OCR_RVCT9>
              <OCR_RVCT10>
                <Type>0</Type>
                <StartAddress>0x0</StartAddress>
                <Size>0x0</Size>
              </OCR_RVCT10>
            </OnChipMemories>
            <RvctStartVector></RvctStartVector>
          </ArmAdsMisc>
          <Cads>
            <interw>1</interw>
            <Optim>4</Optim>
            <oTime>0</oTime>
            <SplitLS>0</SplitLS>
            <OneElfS>1</OneElfS>
            <Strict>0</Strict>
            <EnumInt>0</EnumInt>
            <PlainCh>0</PlainCh>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <wLevel>2</wLevel>
            <uThumb>0</uThumb>
            <uSurpInc>0</uSurpInc>
            <uC99>1</uC99>
            <uGnu>0</uGnu>
            <useXO>0</useXO>
            <v6Lang>5</v6Lang>
            <v6LangP>3</v6LangP>
            <vShortEn>1</vShortEn>
            <vShortWch>1</vShortWch>
            <v6Lto>0</v6Lto>
            <v6WtE>0</v6WtE>
            <v6Rtti>0</v6Rtti>
            <VariousControls>
              <MiscControls></MiscControls>
              <Define>STM32F103xB</Define>
              <Undefine></Undefine>
              <IncludePath>../Bootloader/Src;../Drivers/CMSIS/Device/ST/STM32F1xx/Include;../Drivers/CMSIS/Include</IncludePath>
            </VariousControls>
          </Cads>
          <Aads>
            <interw>1</interw>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <thumb>0</thumb>
            <SplitLS>0</SplitLS>
            <SwStkChk>0</SwStkChk>
            <NoWarn>0</NoWarn>
            <uSurpInc>0</uSurpInc>
            <useXO>0</useXO>
            <uClangAs>0</uClangAs>
            <VariousControls>
              <MiscControls></MiscControls>
              <Define></Define>
              <Undefine></Undefine>
              <IncludePath>../Drivers/CMSIS/Device/ST/STM32F1xx/Include;../Drivers/CMSIS/Include</IncludePath>
            </VariousControls>
          </Aads>
          <LDads>
            <umfTarg>1</umfTarg>
            <Ropi>0</Ropi>
            <Rwpi>0</Rwpi>
            <noStLib>0</noStLib>
            <RepFail>1</RepFail>
            <useFile>0</useFile>
            <TextAddressRange></TextAddressRange>
            <DataAddressRange></DataAddressRange>
            <pXoBase></pXoBase>
            <ScatterFile></ScatterFile>
            <IncludeLibs></IncludeLibs>
            <IncludeLibsPath></IncludeLibsPath>
            <Misc></Misc>
            <LinkerInputFile></LinkerInputFile>
            <DisabledWarnings></DisabledWarnings>
          </LDads>
        </TargetArmAds>
      </TargetOption>
      <Groups>
        <Group>
          <GroupName>Application/MDK-ARM</GroupName>
          <Files>
            <File>
              <FileName>startup_stm32f103xb.s</FileName>
              <FileType>2</FileType>
              <FilePath>startup_stm32f103xb.s</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>Bootloader/Src</GroupName>
          <Files>
            <File>
              <FileName>boot_main.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Bootloader\Src\boot_main.c</FilePath>
            </File>
            <File>
              <FileName>system_stm32f1xx.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Bootloader\Src\system_stm32f1xx.c</FilePath>
            </File>
            <File>
              <FileName>boot_spi.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Bootloader\Src\boot_spi.c</FilePath>
            </File>
            <File>
              <FileName>boot_ota.c</FileName>
              <FileType>1</FileType>
              <FilePath>..\Bootloader\Src\boot_ota.c</FilePath>
            </File>
          </Files>
        </Group>
        <Group>
          <GroupName>::CMSIS</GroupName>
        </Group>
      </Groups>
    </Target>
  </Targets>

  <RTE>
    <apis/>
    <components>
      <component Cclass="CMSIS" Cgroup="CORE" Cvendor="ARM" Cversion="4.3.0" condition="CMSIS Core">
        <package name="CMSIS" schemaVersion="1.3" url="http://www.keil.com/pack/" vendor="ARM" version="4.5.0"/>
        <targetInfos>
          <targetInfo name="stm32_001"/>
        </targetInfos>
      </component>
    </components>
    <files/>
  </RTE>

</Project>
```


### 07 · PC 端下发工具


#### tools/ota_send.py  (317 行)

> PC 端 MQTT 下发脚本：分窗 8 帧 + check/ack + ota_need 位图补发

```py
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LabTrace OTA 固件下发脚本（面试演示用）。

把编译出的 bin 分帧，通过 MQTT 推到设备的 command 主题。
协议（JSON，与 Core/Src/app_ota.c 对应）：
  start: {"type":"ota","cmd":"start","size":N,"crc":C,"ver":V}
  data : {"type":"ota","cmd":"data","seq":I,"data":"<base64>"}   每片 96 字节
  end  : {"type":"ota","cmd":"end"}

可靠性（数据流期间设备只收不发，不执行任何 AT 命令）：
  设备按 seq*96 的固定偏移写 W25Q64，允许乱序/重复，用位图记录哪些帧已收到。
  脚本按 --gap 节拍连发全部 data 后发 end：
    - 设备收齐：回读整包算 CRC -> status 主题回 "ota_done" 或 "ota_err_*"；
    - 没收齐：回 "ota_need_<hex>"（位=1 表示该 seq 缺失），脚本只补发缺口帧，
      再发 end，直到收齐或重试次数用尽。
  无需窗口 ack，也不会出现 AT 发布与 MQTT 推送抢串口的问题。

  分窗确认（--window，默认 8 帧，0 = 退回纯连发）：
    2026-12-22 22:02 那轮实测：脚本按 6.7 帧/s 连发 450 帧，设备端 USART2 只进来
    约 120 帧的量（drop/ore 全 0），位图显示收到 0~91 和 422~449、中间 330 帧整段
    缺失，随后 ESP 的 MQTT 会话还断了。说明线上没有流控时，发得比 ESP/broker 消化
    得快就会中间成段丢。所以现在每发一窗就发一条 {"cmd":"check"}，设备回
    ota_ack_<已收帧数>（= 固件 otaRecvCount，唯一帧累计），脚本核对到齐再发下一窗；
    对不上就原窗重发（位图去重，重复帧无害）。end 之后的 ota_need 位图仍作最终兜底。

  !! 节拍上限：公共 broker 34.243.217.54 (broker.emqx.io) 对单发布客户端有
     ~10 条/秒 的限流，超出的 QoS1 消息直接被丢弃（本机 PC 端订阅实测：
     gap=0.05s 发 450 帧只到 191 帧，且呈"连续 10 帧一组"的丢法；
     gap=0.15s 发 450 帧到 449 帧）。所以 --gap/--retry-gap 默认 0.15s，
     不要为了快把它调小；偶尔漏的 1~2 帧由 ota_need 补发兜住。

依赖：pip install paho-mqtt
用法：
  python ota_send.py --bin ../MDK-ARM/stm32_001/stm32_001.bin --host 34.243.217.54
"""
import argparse
import base64
import json
import threading
import time
import zlib

import paho.mqtt.client as mqtt

TOPIC = "shengtu/program3/device/stm32_001/command"
STATUS_TOPIC = "shengtu/program3/device/stm32_001/status"   # 设备回执
QOS = 1
CHUNK = 96          # 每片原始字节数，与 app_ota.c 的 OTA_PKG_RAW_SIZE 一致
MAX_FW = 56 * 1024  # 新固件区上限，与 ota_common.h 的 OTA_FW_MAX_SIZE 一致
SETTLE = 0.5        # 收到 start 确认后等设备切回异步接收再发首帧
START_TIMEOUT = 20.0   # 等 start 擦除完成的确认（14 个扇区，最坏 6 s 左右）
RESULT_TIMEOUT = 10.0  # 等 end 后的回执（缺帧清单或 CRC 结果）
MAX_ROUNDS = 20        # 缺帧补发最大轮数
MAX_END_RETRY = 5      # end 无响应时重发次数


def build_frames(fw: bytes, version: int = 1):
    if len(fw) > MAX_FW:
        raise ValueError(f"firmware too big: {len(fw)} > {MAX_FW}")
    crc = zlib.crc32(fw) & 0xFFFFFFFF
    yield {"type": "ota", "cmd": "start", "size": len(fw), "crc": crc, "ver": version}
    seq = 0
    for off in range(0, len(fw), CHUNK):
        chunk = fw[off:off + CHUNK]
        yield {
            "type": "ota",
            "cmd": "data",
            "seq": seq,
            "data": base64.b64encode(chunk).decode("ascii"),
        }
        seq += 1
    yield {"type": "ota", "cmd": "end"}


def parse_need(text: str, data_count: int):
    """解析 ota_need_<hex>：返回缺失帧序号列表。"""
    hexstr = text[len("ota_need_"):]
    missing = []
    for byte_idx in range(0, len(hexstr) // 2):
        try:
            value = int(hexstr[byte_idx * 2:byte_idx * 2 + 2], 16)
        except ValueError:
            break
        for bit in range(8):
            if value & (1 << bit):
                seq = byte_idx * 8 + bit
                if seq < data_count:
                    missing.append(seq)
    return missing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True, help="path to firmware .bin")
    ap.add_argument("--host", default="34.243.217.54", help="MQTT broker IP")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--ver", type=int, default=1)
    ap.add_argument("--gap", type=float, default=0.15,
                    help="seconds between frames (public broker caps ~10 msg/s; keep >=0.12)")
    ap.add_argument("--retry-gap", type=float, default=0.15,
                    help="seconds between retransmitted frames")
    ap.add_argument("--start-timeout", type=float, default=START_TIMEOUT)
    ap.add_argument("--result-timeout", type=float, default=RESULT_TIMEOUT)
    ap.add_argument("--window", type=int, default=8,
                    help="frames per window before asking device to confirm (0 = stream all)")
    ap.add_argument("--win-timeout", type=float, default=4.0,
                    help="seconds to wait for one ota_ack_<n> after a check frame")
    ap.add_argument("--win-checks", type=int, default=6,
                    help="check attempts per window before resending that window")
    ap.add_argument("--win-resends", type=int, default=2,
                    help="max whole-window resends when confirmation does not arrive")
    args = ap.parse_args()

    with open(args.bin, "rb") as f:
        fw = f.read()
    frames = list(build_frames(fw, args.ver))
    data_count = len(frames) - 2
    print(f"firmware {len(fw)} bytes, CRC32=0x{zlib.crc32(fw) & 0xFFFFFFFF:08X}, "
          f"frames={len(frames)} ({data_count} data), "
          f"gap={args.gap}s, retry_gap={args.retry_gap}s", flush=True)

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
    except AttributeError:
        client = mqtt.Client()                                    # paho-mqtt 1.x

    ack_lock = threading.Lock()
    ack_event = threading.Event()
    ack_value = None
    result_lock = threading.Lock()
    result_event = threading.Event()
    result_text = None

    def on_connect(client, userdata, flags, reason_code, properties=None):
        rc = getattr(reason_code, 'value', reason_code)
        print(f"[MQTT] connected to {args.host}:{args.port}, rc={rc}", flush=True)
        if rc != 0:
            raise SystemExit(f"MQTT connect rejected, rc={rc}")

    def on_disconnect(client, userdata, flags, reason_code, properties=None):
        rc = getattr(reason_code, 'value', reason_code)
        print(f"[MQTT] disconnected, rc={rc}", flush=True)

    def on_message(client, userdata, msg):
        nonlocal ack_value, result_text
        text = msg.payload.decode("ascii", "ignore").strip()
        if text.startswith("ota_ack_"):
            try:
                value = int(text[len("ota_ack_"):])
            except ValueError:
                return
            print(f"[DEV] {text}", flush=True)
            with ack_lock:
                ack_value = value
            ack_event.set()
        elif text.startswith("ota_need_"):
            with result_lock:
                result_text = text
            result_event.set()
        elif text.startswith("ota_done") or text.startswith("ota_err_"):
            print(f"[DEV] {text}", flush=True)
            with result_lock:
                result_text = text
            result_event.set()

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    print(f"[MQTT] connecting to {args.host}:{args.port} ...", flush=True)
    try:
        client.connect(args.host, args.port, 60)
    except Exception as exc:
        raise SystemExit(f"MQTT connect FAILED: {exc}")
    client.loop_start()
    for _ in range(30):
        if client.is_connected():
            break
        time.sleep(0.1)
    if not client.is_connected():
        raise SystemExit("MQTT connect timeout (broker unreachable or wrong host/port)")
    client.subscribe(STATUS_TOPIC, qos=1)

    def publish(obj):
        client.publish(TOPIC, json.dumps(obj, separators=(",", ":")), qos=QOS)

    def send_data(seq, gap):
        publish(frames[seq + 1])
        time.sleep(gap)

    def wait_result(timeout):
        if not result_event.wait(timeout):
            return None
        with result_lock:
            text = result_text
        result_event.clear()
        return text

    # start 后设备要擦 W25Q64，擦完才回 ota_ack_0；在此之前发 data 必丢
    publish(frames[0])
    print("start sent, waiting device erase + ack ...", flush=True)
    if not ack_event.wait(args.start_timeout):
        raise SystemExit("no ack after start: device not receiving "
                         "(check --host matches device log, and [OTA] start OK)")
    ack_event.clear()
    print("[START] device erased, streaming data ...", flush=True)

    time.sleep(SETTLE)       # 等设备发完确认、切回异步接收，避免首帧被 AT 流程清掉

    def wait_ack(target, timeout):
        """等设备回 ota_ack_<n> 且 n >= target；返回看到的最大 n（一个都没收到则 None）。"""
        end = time.time() + timeout
        while True:
            with ack_lock:
                value = ack_value
            if value is not None and value >= target:
                return value
            left = end - time.time()
            if left <= 0:
                return value
            ack_event.wait(min(0.2, left))
            ack_event.clear()

    def send_window(start, stop):
        for seq in range(start, stop):
            send_data(seq, args.gap)

    if args.window <= 0:
        # 旧行为：一口气连发全部 data 帧（没有流控，公共 broker / ESP 消化不过来时会成段丢）
        for seq in range(data_count):
            send_data(seq, args.gap)
            if (seq + 1) % 50 == 0 or seq + 1 == data_count:
                print(f"[SEND] {seq + 1}/{data_count} frames sent", flush=True)
    else:
        start = 0
        while start < data_count:
            stop = min(start + args.window, data_count)
            target = stop          # 这一窗之前的所有帧都唯一收到时，设备 otaRecvCount 应等于 stop
            send_window(start, stop)
            resends = 0
            ok = False
            while not ok:
                got = None
                for attempt in range(args.win_checks):
                    ack_event.clear()
                    publish({"type": "ota", "cmd": "check"})
                    got = wait_ack(target, args.win_timeout)
                    if got is not None and got >= target:
                        ok = True
                        break
                    print(f"[WIN] {start}..{stop - 1}: device confirmed "
                          f"{got if got is not None else 0}/{target}, "
                          f"check {attempt + 1}/{args.win_checks}", flush=True)
                    time.sleep(0.3)
                if ok:
                    break
                resends += 1
                if resends > args.win_resends:
                    print(f"[WIN] WARN: device stuck at {got}/{target} for window "
                          f"{start}..{stop - 1}, moving on "
                          f"(final end + ota_need bitmap will repair it)", flush=True)
                    break
                print(f"[WIN] resend window {start}..{stop - 1} "
                      f"({resends}/{args.win_resends})", flush=True)
                send_window(start, stop)
            if ok:
                print(f"[WIN] {stop}/{data_count} confirmed", flush=True)
            start = stop

    publish(frames[-1])
    print("[END] sent, waiting device result ...", flush=True)

    end_retries = 0
    rounds = 0
    while True:
        result = wait_result(args.result_timeout)
        if result is None:
            end_retries += 1
            if end_retries > MAX_END_RETRY:
                raise SystemExit("[END] timeout: no response from device "
                                 "(device may still be receiving, check serial log)")
            print(f"[END] no response, resend end ({end_retries}/{MAX_END_RETRY})",
                  flush=True)
            publish(frames[-1])
            continue

        if result == "ota_done":
            print("done. device verified CRC and is rebooting into the new firmware.",
                  flush=True)
            break

        if result.startswith("ota_need_"):
            missing = parse_need(result, data_count)
            rounds += 1
            print(f"[NEED] round {rounds}: {len(missing)} missing frames, resending ...",
                  flush=True)
            if rounds > MAX_ROUNDS:
                raise SystemExit("too many retransmission rounds, abort")
            if missing:
                print(f"[NEED] first 20 missing: {missing[:20]}", flush=True)
                for seq in missing:
                    send_data(seq, args.retry_gap)
            publish(frames[-1])
            print("[END] resent, waiting device result ...", flush=True)
            continue

        if result.startswith("ota_err_"):
            raise SystemExit(f"OTA FAILED on device: {result}")

    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
```


## 三、OTA 演进备份与分析记录

以下是每次改代码前的备份目录及其 `分析.md`，记录了版本、改动、原因、预期与验证结果。


### OTA_备份_20261222_2256_脚本回退到慢版前 · 分析.md
```text
# 备份说明 20261222_2256：脚本回退到 22:09 所用的慢版（分窗 check 6 次 / 重发 2 次）

## 背景
- 22:50 固件已回退到 Quick 版（22:09 实跑成功的固件，见 `OTA_备份_20261222_2250_回退到Quick版前`）。
- 22:51 用当时仓库里的 `tools/ota_send.py`（2225 版：窗 16、立即整窗重发、`win-resends 4`）实跑失败：
  - `ota_ack_0` 成功，`check: rx 16/450` 正常；
  - `ota_ack_16` phase2 等 `+MQTTPUB:OK` 被 `+MQTTSUBRECV` 数据流打断 → `EXPECTED TEXT NOT FOUND`；
  - 脚本立刻重发整窗（16 帧 × 0.15 s ≈ 2.4 s 连续数据），设备释放 `+MQTTSUBRECV` 不停，ack 永远发不出去 →
    之后全部 `busy p...`；脚本 4 次重发后 WARN 前进，整轮无法推进。
- 结论：**22:09 能跑通 4~6 分钟，是"固件 Quick 版 + 慢脚本"的组合**。
  Quick 版发布 ack 前会清缓冲（必然与数据流冲突），需要"脚本停发等确认"给它留出安静的串口窗口；
  2225 版的"立即重发整窗"把这段安静窗口吃掉了，所以不兼容。

## 回退操作
- 当前脚本（2225 版）已备份在本目录 `tools/ota_send.py`。
- 从 `OTA_备份_20261222_2225_分窗重发加速/tools/ota_send.py` 拷回（该备份即 22:09 实跑时的脚本）：
  - `--window` 默认 8、`--win-timeout` 4.0、`--win-checks` 6、`--win-resends` 2；
  - 日志特征：`check 1/6 ... check 6/6`、`resend window 8..15 (1/2)` —— 与 22:09 成功日志一致。
- `python -m py_compile tools/ota_send.py` 通过；与 2225 备份 `diff -q` 一致。
- 固件不再改动（已是 22:09 Quick 版，三个 C 文件与 `OTA_备份_20261222_2230_串口竞争解耦` 一致）。
- 未改动：`app_ota.c`、bootloader。

## 现在的状态（完整还原到 22:09 实跑成功组合）
- 固件：Quick 发布（`ESP_SendCommandQuick` + `AT+MQTTPUBRAW` 两阶段 QoS0，ACK 前清缓冲）。
- 脚本：`tools/ota_send.py` 慢版（窗 8、check 最多 6 次、整窗重发最多 2 次、分窗缺口不计 baseline，最后 `end` + `ota_need` 兜底）。

## 验证结果
- 待用户实跑确认（预期 ~4~6 分钟完成并 `ota_done`）。
```


### OTA_备份_20261222_2250_回退到Quick版前 · 分析.md
```text
# 备份说明 20261222_2250：回退到 Quick 版（4~6 分钟可跑通）

## 为什么回退
- 22:09 实跑（Quick 版，`ESP_SendCommandQuick` 每条 AT 前清空缓冲，靠位图 + 分窗重发兜丢帧）
  完整升级成功，耗时约 4~6 分钟，属于"慢但正确"。
- 之后 `2230/2240/2248` 为解串口竞争引入的 `ESP_SendCommandKeepRx` + `Ota_PumpRx`：
  - 22:35：phase2 等 `+MQTTPUB:OK` 超时，之后 `busy p...`；
  - 22:41：头部应答残留不消费 + pump 只消费 `subStart==0` → 缓冲被文本堵满，
    `rxlen=1023 drop=890` → 窗口错位误匹配旧 `>` → ESP 状态机永久 busy。
- 结论：解耦方案未调通，按用户要求先回到已验证可用的 Quick 版，保证可用性。

## 回退操作
- 回退前当前版本（2248 改后）已原样备份在本目录：
  `BSP/Src/bsp_esp8266.c`、`BSP/Inc/bsp_esp8266.h`、`Core/Src/app_esp8266.c`。
- 从 `OTA_备份_20261222_2230_串口竞争解耦/` 拷回上述三个文件（即 22:09 实跑版本的源码）。
- `diff -q` 校验三个文件与 2230 备份完全一致；确认工作区已无 `KeepRx` / `Ota_PumpRx` 引用。
- 未改动：`Core/Src/app_ota.c`、`tools/ota_send.py`、bootloader 全部文件。

## 现在的状态
- 固件 = 22:09 实跑成功的那版（Quick 发布，`AT+MQTTPUBRAW` QoS0，`Ota_OnCheck` 置 `otaAckPending`）。
- 脚本 = 仓库当前 `tools/ota_send.py`（2225 版：窗 16、重发整窗、缺口基线，与 Quick 版协议兼容，无需改动）。
- 编解码/校验/写 W25Q/bootloader 搬移均未受影响。

## 验证结果
- 22:51 用户实跑（Quick 固件 + 2225 脚本窗口16/立即重发）：`ota_ack_0` 成功、`check: rx 16/450` 正常，
  但 `ota_ack_16` 被 `+MQTTSUBRECV` 数据流打断（`EXPECTED TEXT NOT FOUND`），随后 `busy p...`；
  原因是 2225 脚本立即重发整窗、串口持续有数据，Quick 版没有安静窗口可发 ack。
- 处理：脚本同时回退到 22:09 实跑的慢版（窗 8 / check 6 次 / 重发 2 次），见
  `OTA_备份_20261222_2256_脚本回退到慢版前/分析.md`。
```


### OTA_备份_20261222_2248_keepRx消费应答与pump丢文本 · 分析.md
```text
# 备份说明 20261222_2248：keepRx 消费应答 + pump 丢弃头部文本

## 版本基线
基于 `OTA_备份_20261222_2240_竞争解耦诊断与pump收紧` 之后的版本（即 22:41 实跑的那版固件）。
被改文件：`BSP/Src/bsp_esp8266.c`、`Core/Src/app_esp8266.c`（原稿在本备份目录对应路径下）。

## 现象（22:41 实跑日志）
- `ota_ack_0` 发布成功；`check: rx 16/450` 正常，说明数据接收没问题。
- `ota_ack_16` 时：第一阶段（等 `>`）返回成功，日志打了 `[ESP TX] ota_ack_16`；
  第二阶段等 `+MQTTPUB:OK` 3 s 超时，`[ESP RX WIN] ..OK....>+MQTTSUBRECV:0,...`。
- 随后 `[OTA DIAG] rxlen=1023 total=14119 drop=890` —— 接收缓冲 1024 B 被塞满并丢了 890 字节。
- 之后所有 `AT+MQTTPUBRAW` 都被回 `..busy p.....`，AT 命令再也发不进去，整轮卡死。
- 脚本侧表现为 `[WIN] 0..15: device 0/16, resend window ...`，共 4 次后 WARN 前进。

## 根因（不是发送太快，也不是脚本参数问题）
1. **keep-rx 匹配到应答后不消费缓冲**：`ESP_SendCommandKeepRx` 找到 `>` / `+MQTTPUB:OK` 后直接 return 1，
   应答文本（`\r\nOK\r\n\r\n>`、`+MQTTPUB:OK\r\n`）留在缓冲头部。
2. **`Ota_PumpRx` 遇到头部文本就 return**：上一步的收紧版规定 `subStart != 0` 直接返回，
   于是缓冲头部那几行文本永远不被消费；待发布的这段时间里 `+MQTTSUBRECV` 数据帧源源不断堆在后面，
   直到 `espRxLength == 1024`，ISR 开始丢字节（`drop=890`）。
3. **缓冲满后 total 与 len 不再对应**：`ESP_NewBytesPoint` 用 `total-len` 反推缓冲头位置会错位，
   窗口把旧的 `\r\nOK\r\n\r\n>` 当成新到字节，phase1 误匹配到了旧 `>`，payload 在 ESP 还没进入
   等负载状态时就被灌进去；真正的 `+MQTTPUB:OK` 又可能已在 drop 中被丢掉。
   ESP 侧则一直认为上一条 `AT+MQTTPUBRAW` 没结束 → 之后所有命令回 `busy p...`，**永久卡死**。
4. 对照 22:09 那版（4~6 分钟跑完的）：用的是 `ESP_SendCommandQuick`，每条 AT 前清空缓冲，
   时序永远是对的，只是会丢数据帧（靠位图重发兜住）。所以"慢"和"卡死"是两件事：
   慢是串口竞争导致重发，卡死是这次 keep-rx 不消费缓冲导致溢出。

## 改动
1. `BSP/Src/bsp_esp8266.c` `ESP_SendCommandKeepRx`：
   - 命中 expected 时，先调一次 `pump()` 把头部能消费的数据帧消化掉（防止"帧在前、应答在后"时连帧一起删）；
   - 重新定位并计算匹配结束位置，`ESP_ConsumeRxBytes(匹配串结束偏移)`，把应答和它前面的文本一起从缓冲移除。
   - 结果：每次发布结束后缓冲头部不再遗留 `>` / `+MQTTPUB:OK`，下一条命令不会误匹配旧应答。
2. `Core/Src/app_esp8266.c` `Ota_PumpRx`：
   - `subStart != 0` 不再 return，而是 `ESP_ConsumeRxBytes(subStart)` 丢掉帧前的非 SUBRECV 文本，然后 `continue`。
   - 这些文本都是 AT 应答残留/回显；调用方在调 pump 前已确认本次等待的 expected 没出现在窗口里
     （整串到了就命中返回，半条没有 `\r\n` 结尾不会构成"帧前文本"），所以丢弃不影响等待结果。
   - 结果：等待 ack 期间缓冲头部不再被文本堵住，`+MQTTSUBRECV` 帧能正常被 pump 处理，不会再满 1024 / drop。

未改动：脚本、`app_ota.c`、连接/重连/订阅/遥测、QoS 设置、阶段超时。

## 预期现象
- `[OTA DIAG]` 的 `drop` 保持 0，`rxlen` 不会长期停到 1023；
- `[ESP RX WIN]` 超时/占用窗口里不再出现 `..OK....>` 这类过期应答被误命中；
- `ack FAIL, retry` 明显减少，`busy p...` 不再持续出现；
- 每窗正常 `confirmed` 前进，最终 `ota_done`。

## 验证结果
- 本机未编译（按约定编译、烧录由用户执行）。
- 未实跑：用户 22:46 决定放弃解耦方案，回退到 22:09 的 Quick 版（见 `OTA_备份_20261222_2250_回退到Quick版前/分析.md`）。
  本版改动已被回退覆盖，仅作记录保留。
```


### OTA_备份_20261222_2240_竞争解耦诊断与pump收紧 · 分析.md
```text
# 竞争解耦第二轮：pump 收紧 + 失败窗口诊断（第一轮 22:35 实跑失败的跟进）

- 版本：OTA_备份_20261222_2240_竞争解耦诊断与pump收紧
- 时间：2026-12-22 22:40
- 改动文件：`BSP/Src/bsp_esp8266.c`、`BSP/Inc/bsp_esp8266.h`、`Core/Src/app_esp8266.c`
- 上一版：`OTA_备份_20261222_2230_串口竞争解耦`

## 22:35 实跑结果（上一版验证：失败）

- `ota_ack_0` 发布成功（KeepRx 两阶段都走通，`[OTA] ack sent`）。
- 收到 16 帧、`check: rx 16/450` 后，发布 `ota_ack_16`：
  - phase1（等 `>`）成功，脚本打印了 `[ESP TX] ota_ack_16`（进入 phase2）；
  - phase2 等 `"+MQTTPUB:OK"` 超时 3 s → `EXPECTED TEXT NOT FOUND` → `ack FAIL`；
  - 之后 ESP 对后续 `AT+MQTTPUBRAW` 只回 `BUSY/ERROR`（busy p... / ERROR），一直没恢复；
    脚本侧窗口 0..15 始终 `device 0/16`，走到 16..31 也确认不到。
- 说明：KeepRx 的“不停接收、不清缓冲”方向可达（ack_0 与 check:rx16 都正常），
  但 phase2 的应答识别/状态恢复有问题，且失败后没有把 ESP 的 AT 状态拉回来。

## 本轮修什么

1. `Ota_PumpRx` 只处理**从缓冲头部开始**的完整 `+MQTTSUBRECV` 帧（`subStart == 0`）：
   避免 pump 把前面夹杂的 AT 应答文本（如 `+MQTTPUB:OK`）连同后面的帧一起
   `ESP_ConsumeRxBytes(subEnd)` 吃掉。
2. `ESP_SendCommandKeepRx` 增加失败诊断：超时或 BUSY/ERROR 时，把“本次发送之后新到
   的字节”（最多 80 字节，非打印字符显示为 '.'）打印成 `[ESP RX WIN] ...`，
   下次实跑就能直接看到 ESP 到底回了什么、是空、是 `busy p` 还是别的。
3. BUSY/ERROR 判定打印具体命中项（`busy p` 还是 `ERROR`）。
4. 其余协议流程不变（QoS0、`>` + `+MQTTPUB:OK` 两阶段、不清缓冲）。

## 预期现象

- 若仍是 phase2 超时，串口会多出 `[ESP RX WIN] ...`，据此判断：
  - 窗口为空 → ESP 没吐任何字节（进入数据等待/被卡住）；
  - 窗口是 `busy p...`/`ERROR` → ESP 还在处理上一条；
  - 窗口是 `+MQTTPUB:OK`（但没匹配上）→ 匹配/窗口计算还有问题。
- 窗口正常时 ack 发布应一次成功。

## 验证结果

- 用户 22:41 实跑（连 broker.emqx.io，慢脚本）：
  - `ota_ack_0` 一次成功；`check: rx 16/450` 正常；
  - `ota_ack_16` phase1 成功（打印了 `[ESP TX] ota_ack_16`），phase2 等 `+MQTTPUB:OK` 超时，
    `[ESP RX WIN] ..OK....>+MQTTSUBRECV:0,...` —— 窗口里是上一条应答的 `OK\r\n\r\n>` 残留；
  - 随后 `[OTA DIAG] rxlen=1023 total=14119 drop=890`：缓冲被头部残留文本堵住，满 1024 B 丢字节；
  - 之后所有 `AT+MQTTPUBRAW` 回 `..busy p.....`，ESP 状态机卡死，脚本一路 `device 0/16`。
- 结论：本版的"命中应答不消费 + pump 只消费 subStart==0"组合有缺陷，文本堵头 → 缓冲溢出 →
  total/len 错位误匹配旧应答 → ESP busy 永久卡住。由 `OTA_备份_20261222_2248_keepRx消费应答与pump丢文本` 修复。
- 注：22:09 那版（Quick 清缓冲）4~6 分钟能跑完，说明"慢"是串口竞争、"卡死"是本版引入的溢出问题，两者独立。
```


### OTA_备份_20261222_2230_串口竞争解耦 · 分析.md
```text
# 串口竞争解耦（OTA 状态上报不再清缓冲/停接收，等待期间照常消化异步帧）

- 版本：OTA_备份_20261222_2230_串口竞争解耦
- 时间：2026-12-22 22:30
- 改动文件：
  - `BSP/Inc/bsp_esp8266.h`（新增 `ESP_SendCommandKeepRx` 声明）
  - `BSP/Src/bsp_esp8266.c`（实现 `ESP_SendCommandKeepRx` + `ESP_EnsureReceiveRunning`）
  - `Core/Src/app_esp8266.c`（新增 `Ota_PumpRx` / `Ota_PublishStatus`，重写 `Ota_PublishAck`、`ESP_OtaPublishResult`）
- 未改动：连接/重连/订阅流程、遥测发布 `MQTT_PublishRecord`、普通 `ESP_SendCommand`/`ESP_SendCommandQuick`、`app_ota.c`、bootloader、脚本。

## 问题（22:27 实跑日志）

OTA 全流程已通（450/450、`ota_done`、新固件启动），但很慢，串口里大量：
`EXPECTED TEXT NOT FOUND` / `NO RESPONSE` / `busy p...` / `[OTA] ack FAIL, retry`，
以及窗口反复确认不足重发（设备早已收齐，如 `check: rx 63/450` 连打 6 次）。

根因是 OTA 的 ack 发布与 `+MQTTSUBRECV` 数据流共用 USART2，三个具体机制：

1. `Ota_PublishAck`/`ESP_OtaPublishResult` 用 `ESP_SendCommandQuick`：
   每条 AT 前 `ESP_ResetAndStartReceive()` 会 AbortReceive + `memset(1024)`，
   发布结束后又 `ESP_StartAsyncReceive()` 再清一次 —— 发布期间到达的数据帧被直接清掉，
   表现为丢帧、重复重发。
2. 等待应答用整段缓冲做子串匹配 `"OK"`：`+MQTTSUBRECV` 的 base64 负载里也可能出现
   `OK`，会提前误判发布完成，下一条 AT 就吃 `busy p...`；
   反过来缓冲里只有 SUBRECV 没有应答时误判 `EXPECTED TEXT NOT FOUND`。
3. 等待期间不处理到达的帧，缓冲要么被清（丢），要么堆满（溢出丢字节）。

## 改法

1. `ESP_SendCommandKeepRx(command, expected, timeoutMs, pump)`：
   - 只在接收中断没跑时补开，**永不清缓冲、不 AbortReceive**；
   - 记录发送前 `espRxTotalBytes`，只在“本次发送之后新到的字节”里找 expected；
   - 每 10 ms 先查应答、再调一次上层 `pump()`（先查后 pump，避免把先到的 `OK\r\n>` 连同数据帧一起消费掉），让上层把已到达的完整 `+MQTTSUBRECV` 帧当场消化掉；
   - 收到 `\r\nbusy p` 或 `\r\nERROR\r\n` 立即返回失败（省掉干等超时）；
   - 成功/失败都不清缓冲，剩余文本行交给主循环按普通事件行消费。
2. `Ota_PublishStatus(payload, 命令超时, 发布超时)`：
   - 第一阶段 `AT+MQTTPUBRAW=...,len,0,0` 等 `>`；第二阶段发负载等 `+MQTTPUB:OK`
     （精确串，不再用 `"OK"` 子串）；QoS 仍为 0。
   - `pump` 用 `Ota_PumpRx`：解析完整 SUBRECV 帧 → 仅处理 OTA 的 data/check/start
     （`App_Ota_HandleFrame`，与主循环同一任务，无并发）；遇到 `end` 或非 OTA 帧
     就停下留给主循环，避免发布中重入 `Ota_OnEnd` 二次发布。
3. `Ota_PublishAck` / `ESP_OtaPublishResult` 改为调用 `Ota_PublishStatus`，
   不再调用 `ESP_StartAsyncReceive()`（接收全程不中断）。

内存：不新增任何静态缓冲（APP 当前 RW+ZI≈19.0KB / 20KB，不能加 1KB 缓冲）。

## 预期现象

- `busy p...` / `EXPECTED TEXT NOT FOUND` / `NO RESPONSE` 基本消失，或最多偶发一次很快重试；
- 发布 ack 期间到达的数据帧不再被清掉，日志里窗口“缺 1 帧反复重发”应明显减少；
- `[OTA DIAG]` 的 `rxlen` 不再每次因发布被清零丢数据，`drop/ore` 仍应为 0；
- 整体传输时间明显缩短，仍能走到 `ota_done` 并能启动新固件。

## 风险

- `Ota_PumpRx` 每帧 W25Q 写入在 AT 等待循环内执行，会拉长本轮轮询，但 1024B 缓冲足以吸收；
- 消费 SUBRECV 帧时若前面紧挨着 `+MQTTDISCONNECTED` 行会被一并跳过（极罕见），
  断线仍会在后续重连流程恢复；
- 若 ESP 在忙时对 `AT+MQTTPUBRAW` 回 `ERROR`，等待阶段会立即失败，由主循环 1.5 s 后重发。

## 验证结果

- 22:35 用户实跑：**部分失败**。`ota_ack_0` 发布成功、`check: rx 16/450` 正常、连接/订阅/遥测正常；
  但 `ota_ack_16` phase2 等 `+MQTTPUB:OK` 超时（`EXPECTED TEXT NOT FOUND`），
  之后 ESP 对后续 `AT+MQTTPUBRAW` 持续回 `BUSY/ERROR`（busy p/ERROR），一直未恢复，
  脚本窗口确认停在 `device 0/16`。跟进版：`OTA_备份_20261222_2240_竞争解耦诊断与pump收紧`。
```


### OTA_备份_20261222_2225_分窗重发加速 · 分析.md
```text
# 20261222_2225 分窗重发加速（脚本侧，固件不动）

## 1. 版本/时间
- 改前：`tools/ota_send.py` md5 `59a3aac5de8447b69a6de393e554b59c`（2210 版，window=8 / win-timeout=4 / win-checks=6 / win-resends=2）
- 改后：仅 `tools/ota_send.py`，**固件不用重新编译烧录**（APP 仍用 2210 那版：CRC32 `0xFD45710B` 的 43128 固件）
- 改动文件：`tools/ota_send.py`
- 未动：固件、协议字段、`check`/`ota_ack_`/`ota_need_` 语义、`end` 流程

## 2. 改了什么
1. `--win-checks` 取消：原来"确认不到就 6 次 check × 4 s 干等"的路径删掉。
   新逻辑：发 check 等到 ack，若 ack 明确不足（如 `15/16`）→ **立刻整窗重发**，
   重复帧由固件位图去重（`Ota_OnData` 里 `mapByte & mapBit` 直接 `return 1`），不写 Flash。
2. 默认值：`--window` 8 → **16**（整窗往返次数 57 → 29），`--win-timeout` 4.0 → **3.0 s**，
   `--win-resends` 2 → **4**（单窗最多整窗重发 4 次，之后打印 WARN 前进，交给 `end` 的 `ota_need` 兜底）。
3. 日志合并成一行：`[WIN] 8..15: device 15/16, resend window (1/4)`，能直接看出"缺几帧、第几次重发"。

## 3. 为什么改（22:09~22:17 日志证据）
- 分窗本身有效：`[OTA] check: rx 8/450 → 16/450 → … → 272/450`，脚本 `[WIN] N/450 confirmed` 一路推进，
  再没出现“整段 330 帧丢”。
- 但速度慢，日志里两个浪费点：
  ```
  [WIN] 8..15: device confirmed 15/16, check 3/6
  [WIN] 8..15: device confirmed 15/16, check 4/6
  [WIN] 8..15: device confirmed 15/16, check 5/6
  [WIN] 8..15: device confirmed 15/16, check 6/6
  [WIN] resend window 8..15 (1/2)          ← 设备早就说"我只有 15 帧"了，还等 16 秒
  ```
  每个缺帧窗白等 ≈ 6×4 s + 5×0.3 s ≈ 25.5 s；56 个窗里一半以上都踩过这个路径。
- 另一个可省的是窗数：8 帧/窗 → 57 次往返（每次包含：check 上行、设备静默 300 ms 门限、
  `ota_ack` 发布、回程），往返开销占比超过一半。16 帧/窗时发送 2.4 s、往返 ~0.5 s，比例合理。
- 顺带解释日志里的 `EXPECTED TEXT NOT FOUND` / `ERROR` / `busy p...` → `[OTA] ack FAIL, retry`：
  check 帧（QoS1）和设备发 AT 抢串口（发送前会清 1024B 接收缓冲）造成，重试后能成；
  减少 check 次数（本改动）本身就会大幅减少这类碰撞，所以**不动固件**。

## 4. 预期现象
- 脚本：`[WIN] 16/450 confirmed` 一路到 `[WIN] 450/450 confirmed`，偶发
  `[WIN] 96..111: device 104/112, resend window (1/4)` 后立即恢复。
- 全程时间估算：29 窗 × (16×0.15 + 0.5) s ≈ 85 s，加偶尔重发（每次 +2.4 s 发送）约 **100~130 s**，
  原来 8 帧/窗 + 25 s 空等要 4~6 分钟。
- 串口：`[OTA] check: rx N/450` 的行数从 ~120 行降到 ~30 行，`ack FAIL, retry` 相应减少。
- 若还嫌慢：`--window 24 --gap 0.12`（24×0.12=2.9 s/窗，约 19 次往返）；
  再快就得改协议（96 B 片 → 256/512 B 片，帧数 450 → 85，需改固件），另行评估。

## 5. 验证结果
（待用户跑一次后补写）
```


### OTA_备份_20261222_2222_分窗缺口基线 · 分析.md
```text
# 分窗缺口基线修正（tools/ota_send.py）

- 版本：OTA_备份_20261222_2222_分窗缺口基线
- 时间：2026-12-22 22:22
- 改动文件：`tools/ota_send.py`（仅脚本，未动固件、未动连接/重连/订阅/遥测）

## 改了什么

分窗确认循环里引入 `baseline`（已放弃窗口的累计缺口）：

1. 每窗判定条件由 `got >= target` 改为 `got >= target - baseline`。
2. 当某窗重发 `--win-resends` 次仍不足、要打 WARN 强行前进时，把本窗缺口累加：
   `baseline += max(0, target - (got or 0))`，之后该窗不再要求补齐。
3. 正常补齐的窗口 `baseline` 不变；打印日志改为显示“距目标的缺口 / 计入 baseline 后的缺口”，
   避免把正常缺帧误读成卡死。

## 为什么

旧逻辑中某窗缺帧放弃后，后续窗口的 `target` 仍按全局 `stop`（0 起累计）判断，
而固件 `otaRecvCount` 因前面缺帧永远达不到 `target`，会导致：
每一窗都白等一次 3s 超时 + 重发 4 次 + WARN 前进，直到 end 的 `ota_need` 兜底，
表现为中后段异常慢。修正后放弃的缺口计入 baseline，后续窗口只要求新增部分到齐。

注：这不妨碍 end 的 `ota_need_<hex>` 兜底——放弃窗缺失的帧仍由最终 bitmap 补发、
整包 CRC32 校验保证正确性。

## 预期现象

- 若某窗最终放弃，日志仍打印 `[WIN] WARN ... moving on`，但后续窗口应正常出现
  `[WIN] xxx/450 confirmed`，不再连续 4 次重发 + WARN。
- 正常无放弃时，行为与改前完全一致（`baseline=0`）。

## 验证结果

- `python -m py_compile tools/ota_send.py` 通过；与备份 diff 仅涉及上述 `baseline/need` 判定与日志文字，未触碰其余流程。
- 用户实机运行：待验证（观察出现 WARN 后下一窗是否正常 `confirmed` 并带 `deferred gap N`）。
```


### OTA_备份_20261222_2210_分段确认check窗口 · 分析.md
```text
# 20261222_2210 分段确认：check 帧触发 ota_ack_<已收帧数> + 脚本分窗发送

## 1. 版本/时间
- 改前：APP = 43128 字节 / CRC32 `0xFD45710B` + QoS0 状态发布版（`OTA_备份_20261222_2205_状态发布改QoS0`）
  - `Core/Src/app_ota.c` md5 `acedf5ed5569a3eac3a0b14d088936a2`
  - `tools/ota_send.py` md5 `4868e5f038ea87e3aaef095c8f9a670f`
- 改后：待用户 Keil 编译 APP 工程并烧录（bootloader 不动，固件 CRC 会变，`--bin` 用新 bin 即可）
- 改动文件：`Core/Src/app_ota.c`（`Ota_OnCheck` 一处 +1 行）、`tools/ota_send.py`（新增分窗确认 + 4 个参数）
- 未动：接收中断/缓冲、`Ota_OnData` 写 Flash、位图/`ota_need`/`ota_done`、连接/重连/订阅、遥测、bootloader

## 2. 改了什么（协议变更：由"纯连发 + 末尾位图补发"升级为"分窗确认 + 末尾位图兜底"）
1. 固件 `Core/Src/app_ota.c` `Ota_OnCheck()`：
   - 原：收到 `{"cmd":"check"}` 只打印 `[OTA] check: rx N/M`；
   - 现：打印后加 `otaAckPending = 1U;`，由 ESP 任务在串口静默后发 `ota_ack_<otaRecvCount>`
     （复用已有的 `Ota_PublishAck`，QoS0、约 10 B、串口静默 300 ms 且距上次 ack ≥1.5 s 才发）。
   - 语义：`ota_ack_<n>` 的 n = **截至此刻唯一收到的帧数**（`otaRecvCount`，重复帧不计）。
2. 脚本 `tools/ota_send.py`：
   - 新参数：`--window`（默认 8 帧，0 = 退回旧的一口气连发）、`--win-timeout`（默认 4 s，等一次 ack）、
     `--win-checks`（默认 6，每窗最多发几次 check）、`--win-resends`（默认 2，整窗重发次数）；
   - 发送流程：每发完一窗 → 发 `{"type":"ota","cmd":"check"}` → 等 `ota_ack_<n>` 且 n ≥ 窗尾帧号
     → 确认通过再发下一窗；确认不到就隔 0.3 s 再 check，仍不到就**整窗重发**（位图去重，重复帧无害）；
   - 打印：`[WIN] 16/450 confirmed`；失败路径 `[WIN] a..b: device confirmed x/target`、
     `[WIN] resend window ...`、`[WIN] WARN: device stuck at ...`；
   - `end` → `ota_done` / `ota_err_*` / `ota_need_<hex>` 逻辑完全保留，作为最终兜底。

## 3. 为什么改（22:01~22:03 那轮日志证据）
- 控制面已通：`ota_ack_0` 稳定、`[OTA] ack sent`；收 `end` 后打印
  `[OTA] missing 330/450 frames drop 0 ore 0`，并发出 `ota_need_<hex>`，脚本收到 `[NEED] round 1`。
- STM32 侧无辜：`[OTA DIAG]` `st=22 cr1=202C sr=00C0`、`drop=0 ore=0`、`rxlen` 采样多为 0，
  `total` 全程只涨 21978 B ≈ 92 帧（每帧 239 B：65 B `+MQTTSUBRECV` 头 + 173/175 B JSON）。
- 位图解码（`ota_need_` 后 114 hex，bit=1 缺失，LSB 优先）：
  **收到 `0~91` 与 `422~449`（共 120 帧），缺 `92~421`（330 帧连续整段）**。
- 即：脚本 6.7 帧/s 灌进去 450 帧，设备端只消化了约 1.3 帧/s，中间的帧在 ESP/broker 缓冲里成段被丢；
  传输中途还出现 `[ESP TASK] MQTT DISCONNECTED`（22:03:12 重连），`end` 是重连后才收到的。
- 结论：协议里只有"结尾位图"这一种反馈，发送端在流中完全不知道对方吃了多少，只能事后补；
  要根治必须在流中闭环——这就是本次的 `check` → `ota_ack_<n>` 分窗确认。

## 4. 预期现象（烧录后跑）
- 脚本：
  ```
  [DEV] ota_ack_0
  [START] device erased, streaming data ...
  [DEV] ota_ack_8          ← 第 1 窗（0..7）确认
  [WIN] 8/450 confirmed
  ...
  [DEV] ota_ack_450
  [WIN] 450/450 confirmed
  [END] sent, waiting device result ...
  ```
  随后应直接 `ota_done`（不再出现 `[NEED]`）。
- 串口：
  ```
  [OTA] check: rx 8/450
  [ESP TX] AT+MQTTPUBRAW=0,".../status",8,0,0      ← 载荷 ota_ack_8
  [ESP RX] +MQTTPUB:OK
  ...
  [OTA] ready, rebooting... / ota_done
  ```
- 若某窗确认不到：出现 `[WIN] ... device confirmed x/target` 与 `[WIN] resend window`，
  说明该窗速率仍超过 ESP 消化能力，此时把 `--window` 调小（如 4）或 `--gap` 调大（如 0.3）。
- 若仍在中途 `MQTT DISCONNECTED`：说明与负载无关（分窗后流量已极低），要查 ESP-AT 版本 / keepalive / 公共 broker。

## 5. 验证结果（2026-12-22 22:09~22:17 实机日志）
- **分窗确认生效，进度稳定推进**：脚本 `[WIN] 8/450 confirmed → 16/450 → 24/450 → … → 272/450`；
  串口 `[OTA] check: rx 8/450` → `ota_ack_8` → 每窗递增，与脚本对得上；
  `ota_ack_0..98` 之间还出现了 `rx 34/38/40` 这类"跨窗补齐"（上一窗在途帧晚到），脚本正确地把
  目标当成窗尾并重发未到齐的窗，说明闭环逻辑自洽。
- **个别窗确实会缺 1~2 帧**（如 `8..15 → 15/16`、`32..39 → 38/40`、`96..103 → 98/104`、
  `168..175 → 171/176`），整窗重发一次即补齐（`[WIN] resend window … → 下一窗 confirmed`）。
  发送速率与原来一样（gap 0.15），只是不再一口气灌 450 帧，所以中间丢帧从"整段 330 帧"降到"零星 1~2 帧"。
- **副作用（不影响结果，但拖慢速度）**：check 帧是 QoS1、脚本每 4 s 补发一次 check，而设备的
  `Ota_PublishAck` 在发 AT 前会清空接收缓冲，于是 check 的 `+MQTTSUBRECV` 常与 AT 的
  `OK / >` 撞在一起，日志里出现大量 `[ESP RX] EXPECTED TEXT NOT FOUND` / `ERROR` / `busy p...`
  → `[OTA] ack FAIL, retry`，设备会再发一次 `ota_ack`（脚本侧看到重复 `[DEV] ota_ack_xx`），
  最终仍能成功，只是每一次碰撞白耗 1.5 s 以上。
- **慢的主因不是碰撞，而是脚本自己**：`--win-checks 6` × `--win-timeout 4 s` 意味着**一个窗确认不到就干等 ~26 s**
  才重发；日志里 `8..15` 这窗等了 check 3..6 才发 `resend window`，明显浪费。
  下一版已改为"收到不足的 ack 立刻整窗重发"（见 `OTA_备份_20261222_2225_分窗重发加速/`）。
```


### OTA_备份_20261222_2205_状态发布改QoS0 · 分析.md
```text
# 20261222_2205 状态类发布（ota_ack / ota_need / ota_done）改 QoS0

## 1. 版本/时间
- 改前：APP 43128 + 诊断计数版（`OTA_备份_20261222_2157_OTA接收诊断计数`），`app_esp8266.c` md5 `ffef381f9f46fb090f63a96e0aaf99de`
- 改后：待用户 Keil 重新编译 APP 工程并烧录
- 改动文件：`Core/Src/app_esp8266.c`（只改 `Ota_PublishAck` 与 `ESP_OtaPublishResult` 两个函数）
- 未动：连接/重连/订阅逻辑、遥测发布（telemetry 仍 QoS1）、脚本、bootloader

## 2. 改了什么
- `Ota_PublishAck()`（发 `ota_ack_<n>`）：
  - `AT+MQTTPUBRAW=...,%d,1,0` → `...,%d,0,0`（QoS1 → QoS0）；
  - 负载后等 `+MQTTPUB:OK` 的超时 800 ms → 3000 ms（与 `ESP_OtaPublishResult` 一致）。
- `ESP_OtaPublishResult()`（发 `ota_need_...` / `ota_done` / `ota_err_...`）：
  - `AT+MQTTPUBRAW=...,%d,1,0` → `...,%d,0,0`。
- 其余一律未改（包括 telemetry 那条 QoS1 发布，属于"已验证正确"的遥测逻辑，先不动）。

## 3. 为什么改（22:00 那轮日志证据）
1. ack 发布本身失败：
   ```
   AT+MQTTPUBRAW=0,".../status",9,1,0  → OK / >
   ota_ack_0                            → NO RESPONSE（800 ms 内没有任何回应）
   之后每条 AT 命令                     → busy p...   （ESP 还卡在上一次 PUBRAW 发布）
   ~10 s 后                             → +MQTTDISCONNECTED, START RECONNECT
   ```
   ESP-AT FAQ：`busy p...` = 上一条命令还没做完。说明 ESP 的 MQTT 引擎卡在 QoS1 发布
   （等 broker 的 PUBACK）里出不来，最后整条连接被断开。
2. 之前一次 ack 侥幸成功（21:53，回 `+MQTTPUB:OK`）后也没有任何数据进来：
   约 150 s 后同样 `+MQTTDISCONNECTED`——连 keepalive 都没发出去，符合"QoS1 发布之后
   ESP 的 MQTT 引擎进入坏状态"。
3. `[OTA DIAG]` 排除 STM32 侧：
   ```
   [OTA DIAG] rxlen=0 total=441 drop=0 ore=0 st=22 cr1=202C sr=00C0
   [OTA DIAG] rxlen=0 total=467 drop=0 ore=0 st=22 cr1=202C sr=00C0
   ```
   - `st=22`：HAL RxState = BUSY_RX；`cr1=202C`：UE/RXNEIE/TE/RE 全开；`sr=00C0`：只有 TXE+TC，RXNE=0、无 ORE；
   - `total` 只涨 26 字节 = 两条 `\r\nbusy p...\r\n` 的长度（13×2），即这 5 s 内 USART2
     没有从 ESP 收到任何一个订阅消息字节。
   结论：STM32 接收中断正常工作，是 ESP 在 QoS1 发布后既不转发订阅消息、也不再上报断线，
   直到 broker 踢掉它 → 重连 → 下一个 start 又循环一次。

## 4. 预期现象（烧录后跑一次脚本）
- 正常：`ota_ack_0` 后应立刻看到 `+MQTTPUB:OK`（QoS0 不等 PUBACK，通常 <100 ms），
  `[OTA] ack sent`；随后 `[OTA DIAG]` 里 `total` 每 5 s 涨约 1500~1700（每帧约 250B × 6.7 帧/s），
  `rxlen` 偶见 200~900；最终出现 `[OTA] missing ...` 或 `ota_done`。
- 若 ack QoS0 仍出现 `busy p...` / `NO RESPONSE` / 连接断开：问题不只在 QoS，下一步要
  查 ESP-AT 固件版本（串口发 `AT+GMR`）和订阅 QoS（`AT+MQTTSUB ... ,1` 改 0 需要你同意后再动）。
- 若 ack 正常但 `total` 仍不动：ESP 收得到/发得出 AT 响应，但不转发 `+MQTTSUBRECV`，
  则需要把订阅 QoS 降 0 或把发布端（脚本）QoS 降 0 再试。

## 5. 验证结果（2026-12-22 22:01~22:03 实机日志）
- **QoS0 生效，ack/need 链路全部打通**：
  - `ota_ack_0`：`AT+MQTTPUBRAW=...status",9,0,0` → `OK / >` → `ota_ack_0` → `+MQTTPUB:OK` → `[OTA] ack sent`；
    不再出现 `busy p...` / `NO RESPONSE`。
  - 收到 `{"cmd":"end"}` 后打印 `[OTA] missing 330/450 frames drop 0 ore 0`，
    并成功发出 `ota_need_<114 hex>`（123 B，QoS0，`+MQTTPUB:OK`）；
    脚本侧收到并进入 `[NEED] round 1: 330 missing`。控制面（ack / need / done）端到端通了。
- **STM32 侧彻底排除**：`[OTA DIAG]` 中 `st=22 cr1=202C sr=00C0`，`drop=0 ore=0` 全程不变，
  `rxlen` 采样多为 0（来多少吃多少），`total` 从 467 涨到 22445（约 21978 B ≈ 92 帧 ×239 B）。
- **新结论：瓶颈是"发得比两边消化得快"，线上没有流控**：
  - 脚本按 6.7 帧/s 连发 450 帧（≈68 s）；设备端 USART2 实际只进来 ~120 帧的量；
  - 位图解码（bit=1 缺失，LSB 优先）：缺 `92~421` 连续 330 帧，收到 `0~91` 与 `422~449`，共 120 帧；
  - 折算实际收到速率仅约 1.3 帧/s（6.7 帧/s 的五分之一），典型的中间缓冲溢出整段丢；
  - 传输中途再次 `[ESP TASK] MQTT DISCONNECTED, START RECONNECT`（22:03:12 重连），
    `end` 是重连后才收到的；恢复订阅后设备位图仍在（`otaActive` 未清），故能接着收尾帧。
- **下一步**：分窗确认（见 `OTA_备份_20261222_2210_分段确认check窗口/分析.md`）。
```


### OTA_备份_20261222_2200_片内Flash改半字编程 · 分析.md
```text
# 20261222_2200 片内 Flash 改半字编程（+ 空白 APP 保护备份）

## 1. 版本/时间
- 改前：bootloader 21:51 编译版（含 6 处搬移定位打印），`boot_ota.c` md5 `386e7313e250aaf62a1a6077771e91ec`
- 改后：待用户 Keil 重新编译 `MDK-ARM_Bootloader` 并烧录 `stm32_001/bootloader.hex`
- APP 工程未改动（仍为 43128 / 0xFD45710B）

## 2. 改了什么（`Bootloader/Src/boot_ota.c`）
- **逻辑修复**：`Flash_ProgramWord()` 原来直接 `*(volatile uint32_t*)addr = data;`，一次 32 位写片内 Flash。
  STM32F1 的 FPEC 只支持 16 位半字编程（RM0008 3.3.3；HAL 里 `HAL_FLASH_Program(WORD)` 也是拆两次半字写）。
  改为新增 `Flash_ProgramHalfWord()`，`Flash_ProgramWord()` 调它两次（低半字 addr、高半字 addr+2）。
  返回值语义不变（0=失败，1=成功）。
- **保护性逻辑**：READY 流程里，备份前先看片内 APP 首字（MSP）是否落在 0x20000000~0x20005000；
  若片内已空白（0xFFFFFFFF），跳过 `Fw_BackupChipToW25Q()`，打印
  `[OTA] chip APP blank, keep existing backup`，保住备份区里那份旧固件。

## 3. 为什么改（日志证据）
上一轮（21:51 版）串口：
```
[OTA] copy to chip...
[OTA] erase APP area
53 个 '.'            → 53 页擦除全部成功并读回校验 0xFF
[OTA] APP erased
[OTA] first chunk read ok   → 第一块 128B 已从 W25Q64 读出
（之后永远没有输出：无 '.'、无 program FAIL、无 copy loop done）
```
- 擦除完成说明片内 Flash 解锁、编程/擦除时序、写保护都没问题，SPI 读 W25Q 也通；
- 停的位置正好是进入内层写循环后第一次 `Flash_ProgramWord(0x08002800, word)`；
- 如果只是写失败，代码会返回 0 并打印 `[OTA] program FAIL`，再被 boot_main 打 `[BOOT] OTA process failed, halt`，但两者都没有；
- 所以是**卡死在第一次整字写片内**：32 位写触发 Flash 接口总线错误 → HardFault → 启动文件的 `HardFault_Handler` 是 `B .` 死循环；
- bootloader 里没有使能 IWDG（IWDG 被系统复位后是停的，`Boot_FeedDog()` 实际是空操作），
  所以 HardFault 不会自己复位，表现为"上电只打到这一行、永不重来"。

## 4. 预期现象（烧录后上电）
正常应看到（约 3~5 秒内全部走完）：
```
[BOOT] bootloader start, jump to APP @0x08002800
[OTA] verify new firmware...
[OTA] CRC ok, backup old...
[OTA] chip APP blank, keep existing backup   ← 因为上次已把片内 APP 擦空，本次跳过备份
[OTA] copy to chip...
[OTA] erase APP area
53 个 '.'
[OTA] APP erased
[OTA] first chunk read ok
不足 11 个 '.'（每 4KB 一个点）
[OTA] copy loop done
[OTA] flashed, testing boot
```
随后跳 APP，出现 APP 自己的启动日志（`[SYS] Traceability terminal START` 等），
APP 里 `App_Ota_ConfirmBoot()` 把标志写成 CONFIRMED，之后上电只打 `[OTA] no pending, jump APP`。

异常分支：
- `[OTA] program FAIL` / `[OTA] copy FAIL` / `[OTA] chip CRC mismatch` → 半字写仍有问题；
- `[OTA] backup FAIL, abort` → 备份区写 W25Q 失败；
- 又停在某行无输出 → HardFault 仍在，需要进一步定位（下一步可在 HardFault_Handler 里打一行）。

## 5. 验证结果
**成功（2026-12-22 21:55 烧录）**：串口依次出现
`chip APP blank, keep existing backup` → 53 个 `.` → `APP erased` → `first chunk read ok` → 10 个 `.` →
`copy loop done` → `flashed, testing boot` → 跳 APP → `[OTA] boot confirmed` → `[SYS] Traceability terminal START`
→ `W25Q64 JEDEC ID: EF 40 17` → ESP 连上 MQTT 并 `WAITING FOR COMMAND`。
标志页已从 READY → TESTING → CONFIRMED，之后上电应直接走 `[OTA] no pending, jump APP`。
```


### OTA_备份_20261222_2157_OTA接收诊断计数 · 分析.md
```text
# 20261222_2157 OTA 接收诊断计数（纯诊断，不改任何逻辑）

## 1. 版本/时间
- 改前：APP 43128 / 0xFD45710B（bootloader 为 21:55 修复版，已确认烧录成功并可启动 APP）
- 改后：待用户 Keil 重新编译 APP 工程（`MDK-ARM`）并烧录
- 改动文件：`BSP/Src/bsp_esp8266.c`、`BSP/Inc/bsp_esp8266.h`、`Core/Src/app_esp8266.c`

## 2. 改了什么（全部是只读计数 + 打印）
- `bsp_esp8266.c`
  - 新增 `static volatile uint32_t espRxTotalBytes;`，在 `HAL_UART_RxCpltCallback()` 最开头 `++espRxTotalBytes;`
    （每进 USART2 一个字节就 +1，包括之后被丢掉的）。
  - 新增 4 个只读 getter：`ESP_GetRxTotalBytes()`、`ESP_GetUsartCr1()`、`ESP_GetUsartSr()`、`ESP_GetHalRxState()`。
- `bsp_esp8266.h`：声明上述 4 个 getter。
- `app_esp8266.c`：任务里加两个局部变量 `otaDiagTick` / `otaDiagCount`；主循环末尾（section 4）
  在 `App_Ota_IsActive() != 0` 时每 5 s 打一行（每次 OTA 最多 16 行，OTA 结束/未激活时计数清零）：
  ```
  [OTA DIAG] rxlen=<当前缓冲字节> total=<累计字节> drop=<缓冲满丢字节> ore=<ORE次数> st=<HAL RxState> cr1=<USART2 CR1> sr=<USART2 SR>
  ```
- 不改任何分支条件、接收时序、协议、重连、发布逻辑。

## 3. 为什么加（日志证据）
- 三次运行现象一致：start 收到 → `ota_ack_0` 发出 → 之后 `[OTA] ...`、`[ESP MQTT RX]`、`[ESP RX] overflow`、
  `+MQTTDISCONNECTED` 全都没有；只有 HWM。
- MQTTX 截图证明 broker 的 command 主题确实有 seq 448/449 的 data 帧（21:54:43）；
  脚本也收到了 `[DEV] ota_ack_0` 并发了 450 帧。
- 但 data 帧按设计不打印，`end` 帧无论成败都会打印三行之一（missing / CRC mismatch / ready），一行都没出现，
  所以"end 没被解析到"是确定的；缺的只是"USART2 到底进没进字节"这一层证据。

## 4. 预期现象（烧录后跑一次 `python tools/ota_send.py --bin ...`）
- **正常在收**：每行 `total` 递增约 1500~1700（6.7 帧/s × 250B × 5s），`drop=0 ore=0`，`cr1` 的 bit5(0x20)=1，`st=21`(BUSY_RX)；
  最终 `[OTA] missing ...` 或 `ota_done`。
- **total 原地不动**：USART2 一个字节都没进 → ESP 在 ack 发布之后就不再往串口吐 `+MQTTSUBRECV`
  （ESP-AT 状态 / 订阅 / 连接问题），与 STM32 无关。
- **total 递增但 rxlen 一直很大 / drop 增长**：字节到了但解析层没消费（解析或主循环卡住）。
- **cr1 的 0x20 位为 0 或 st != 21**：接收中断没开起来（`ESP_StartAsyncReceive` 之后状态异常）。

## 5. 验证结果
**已烧录并生效（22:00 那轮日志）**：出现 `[OTA DIAG] rxlen=0 total=441 drop=0 ore=0 st=22 cr1=202C sr=00C0`。
- `st=22` BUSY_RX、`cr1=202C`（UE/RXNEIE/TE/RE 全开）、`sr=00C0`（RXNE=0 无 ORE）→ STM32 接收中断正常；
- `total` 每 5 s 只涨 26 字节（两条 `busy p...` 回应），OTA 期间没有收到任何 `+MQTTSUBRECV` → 字节根本没从 ESP 出来。
- 同轮日志还暴露：ack 的 QoS1 发布卡死（`NO RESPONSE` → `busy p...` → `+MQTTDISCONNECTED`）。
下一步见 `OTA_备份_20261222_2205_状态发布改QoS0/分析.md`。
```


### OTA_备份_20261222_2150_搬移定位打印 · 分析.md
```text
# 备份说明：bootloader 搬移阶段定位打印

- 备份时间：2026-12-22 21:50
- 备份对象（改前原样）：`Backloader/Src/boot_ota.c`（MD5 `752fbcdcd99cdd43693b217f66be4dbf`）
- 对应 bootloader 构建：`MDK-ARM_Bootloader/stm32_001/bootloader.hex`（2026-12-22 20:39，3.25 KB，构建前源码与 axf 一致）

## 1. 改了什么（纯打印诊断，不动逻辑）

文件：`Bootloader/Src/boot_ota.c` → `Fw_CopyW25QToChip()`
（同时被 READY 搬移与 rollback 复用，所以回滚路径也带上了这些点）

| 位置 | 新增输出 | 作用 |
|---|---|---|
| 片内擦除循环前 | `[OTA] erase APP area` | 确认已进入擦片内阶段 |
| 每擦完 1 页后 | `.`（一个点） | 共 53 个点；卡住时数点数 = 卡在第几页 |
| 擦除循环结束 | `\r\n[OTA] APP erased` | 确认 53 页全部擦完 |
| 第 0 个 chunk 读回后 | `[OTA] first chunk read ok` | 区分“W25Q64 读失败”与“片内写卡住” |
| 每写满 4KB | `.`（一个点） | 43KB 约 11 个点；判断写入进度 |
| 写循环结束 | `\r\n[OTA] copy loop done` | 确认搬移结束（之后应接 `[OTA] flashed, testing boot`） |

只用了 `Boot_Print` 固定字符串，没有引入 `snprintf`，bootloader 体积不会因链接库变大；没有改任何分支条件、地址、喂狗位置和时序。

## 2. 为什么改（日志证据）

- 串口现象：上电只打印四行
  ```
  [BOOT] bootloader start, jump to APP @0x08002800
  [OTA] verify new firmware...
  [OTA] CRC ok, backup old...
  [OTA] copy to chip...
  ```
  之后既没有 `[OTA] flashed, testing boot` / `[SYS] ...`，也没有任何 `FAIL` / `mismatch` 打印。
- 结论：卡在 `Fw_CopyW25QToChip()` 内部，或之后的 `Fw_Crc32` / `Flag_WriteState`。
- 已排除：
  - 标志页/镜像问题：`verify new firmware...` 与 `CRC ok` 已通过（W25Q64 新固件区 43KB 读取与 CRC 正确）；
  - 大小/越界：`OTA_APP_SIZE = 0xD400`，0x08002800 + 0xD400 = 0x0800FC00，正好止于标志页，擦除不会碰标志页；
  - bootloader 体积：map 显示总 ROM 3.25 KB，远小于 10 KB 分区（不会擦到自己）；
  - 代码跑飞后看门狗复位：IWDG 约 4 s（Prescaler 64 / Reload 2500），若真卡死应周期性重印这四行（待用户观察确认）；
  - 备份阶段：若备份失败会打印 `backup FAIL`，未出现，说明备份已完成；
  - 已知会打印的错误路径：`erase APP page FAIL`、`read W25Q FAIL`、`program FAIL`、`chip CRC mismatch` 均未出现。

## 3. 预期现象（怎么读结果）

- 正常应看到：`erase APP area` → 53 个点 → `APP erased` → `first chunk read ok` → 约 11 个点 → `copy loop done` → `flashed, testing boot` → `[SYS] ...`。
- 若停在 `erase APP area` 后没有点：卡在第一次 `Flash_ErasePage`（片内擦除）；
- 点少于 53 个就停：卡在第 N+1 页擦除；
- 53 点 + `APP erased`，但没有 `first chunk read ok`：卡在 `BootSpi_Read`；
- 有 `first chunk read ok` 但点很少就停：卡在片内字编程 `Flash_ProgramWord`；
- 有 `copy loop done` 但仍无 `flashed`：问题在 `Fw_Crc32(片内)` 或 `Flag_WriteState`；
- 四行（或新输出的开头）周期性重复：说明是看门狗复位循环，不是死等。

## 4. 验证结果（待补）

- [ ] 用户编译 bootloader 并烧录
- [ ] 上电观察输出，记录卡点
- [ ] 结论与下一步修复
```


## 四、第三方库说明（未内嵌源码）


- `Drivers/STM32F1xx_HAL_Driver/`：ST 官方 HAL 驱动
- `Drivers/CMSIS/`：ARM CMSIS Core / Device（工程仅使用 Core + Device + Include；Lib/DSP/NN 未使用）
- `Middlewares/Third_Party/FreeRTOS/`：FreeRTOS 内核与 CMSIS-RTOS V2 适配层
这些官方库随完整项目 zip 一并提供，本手册聚焦项目自有代码。
