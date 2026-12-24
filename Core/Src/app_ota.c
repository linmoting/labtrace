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
