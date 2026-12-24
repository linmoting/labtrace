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
