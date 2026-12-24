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
