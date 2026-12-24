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
