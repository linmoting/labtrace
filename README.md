# labtrace

面向断网、掉电频发的实验室试剂/物料场景，以「数据不丢、系统不死」为主线，基于 STM32F103 + FreeRTOS 终端与 Qt 服务端/客户端构建的物料追溯系统。终端完成 RFID 身份识别、称重、温湿度监测、门禁控制与远程 OTA，经 ESP8266 + MQTT 上云，形成端—云—上位机全链路闭环。

- **STM32 终端**：FreeRTOS 多任务、离线缓存与补发、心跳自愈、Bootloader + MQTT OTA
- **Qt 服务端**：MQTT 设备接入、数据校验与 SQLite 幂等入库、TCP 中转
- **Qt 客户端**：实时监控与远程交互

## 硬件平台

| 外设 | 连接总线 | 功能 |
|------|----------|------|
| STM32F103C8T6 | 主控 | 业务逻辑运行，FreeRTOS 多任务调度 |
| RC522 射频模块 | SPI1 | 试剂/人员 RFID 身份识别 |
| W25Q64 外部 Flash | SPI2 | 离线业务记录缓存、OTA 新固件与旧固件备份 |
| ESP8266 | USART2 | WiFi 连接、SNTP 校时、MQTT 上云与 OTA 命令订阅 |
| HX711 称重传感器 | GPIO | 试剂在位 / 称重检测 |
| HC-SR04 超声波 | GPIO | 瓶在位确认（中位值滤波） |
| DHT11 温湿度 | GPIO | 实验室环境监测（×10 定点解析） |

## 核心技术实现

### 1. FreeRTOS 多任务调度与心跳自愈
- 6 个任务按三级优先级运行（Health 40 / ESP8266、Trace 32 / Sensor、Rfid、Storage 24），消息队列传业务数据快照、互斥量管 SPI、二值信号量按需触发采集，替代全局变量耦合。
- 健康表存**句柄变量地址**而非句柄值，编译期写死、运行时自动同步，省去初始化函数与任务创建顺序耦合；失联阈值 3s 小于 IWDG 4s 复位窗口，留足处置时间。

### 2. 高可靠离线缓存
- W25Q64 划分 32 槽位 × 128B，魔术字 + CRC32 + 全局 seq + 回读四重校验；先写数据区、最后写状态标记，中途掉电最多留一条无效记录。
- 严格遵循「先本地落盘 → MQTT 上报成功 → 才标记 sent」时序；写失败回收序号避免空洞，满仓仍有 pending 记录时拒绝覆盖，全部 sent 才擦整扇区重来。
- 网络恢复后开机扫描 pending 槽位按 seq 顺序补发，断网数据不丢。

### 3. 通信可靠性
- 串口分帧：USART2 接收中断仅存字节，300ms 静默超时判帧结束，解决 AT 响应粘包半包；按 `espRxLength` 搜索而非 `strstr`。
- ESP8266 `AT+CIPSNTPTIME?` 做 SNTP 校时 + `HAL_GetTick()` 单调守时（无硬件 RTC，基准存 RAM，重启后联网重校）。
- MQTT 断线 5s 重连，断线期间业务正常运行；遥测 QoS1，OTA 状态 QoS0；长耗时操作按 500ms 分片续报防误判失联。

### 4. Bootloader + MQTT OTA（防变砖设计）
- 片内分区：Bootloader `0x08000000`（10KB）、APP `0x08002800`（53KB）、标志页 `0x0800FC00`；W25Q64 新固件区 `0x00020000`、旧固件备份区 `0x0002E000`，各 56KB / 14 扇区。
- APP 侧按 `seq × 96B` 定址写新固件区，允许乱序与重复，位图去重；`end` 时回读全量 CRC32，通过后写 `READY` 标志并复位。
- Bootloader 四态状态机 `IDLE / READY / TESTING / CONFIRMED`：先校新包 CRC32，再把片内旧 APP 整区备份到 W25Q64，备份成功后才擦写片内；搬移后置 `TESTING` + `bootCount=3`，三次启动未被 APP 确认即从备份区自动回滚。
- 防呆：备份前读片内 APP 头字 MSP（合法区间 `0x20000000~0x20005000`），片内已擦空则跳过备份，避免覆盖备份区里唯一的旧固件。
- PC 下发脚本 `tools/ota_send.py` 采用 8 帧分窗 + 静默查 ack + 失败整窗重发，避让 AT 应答与 `+MQTTSUBRECV` 下行对 USART2 的竞争；450 帧整包真机跑通。

### 5. 采集抗干扰与流程状态机
- HC-SR04 中位值滤波、HX711 稳定窗口 + 死区、DHT11 ×10 定点解析；称重越界判为接线/供电故障而非真实重量。
- 8 步状态机覆盖领用/归还全流程，称重 7s 超时回退刷试剂卡、瓶不在位回退放瓶/归位，避免卡死在中间态。

## 目录结构

| 目录 | 说明 |
|------|------|
| `Bootloader/` | 纯寄存器 Bootloader（不链 HAL/RTOS）：OTA 状态机、W25Q 读写、CRC32、跳转 |
| `Core/` | APP 入口、FreeRTOS 任务、业务模块（OTA/ESP/Storage/Trace/Sensor/Health） |
| `BSP/` | ESP8266、W25Q64、RC522、HX711、DHT11、HC-SR04、舵机等驱动封装 |
| `MDK-ARM/` | APP Keil 工程（`.uvprojx`、`.sct`） |
| `MDK-ARM_Bootloader/` | Bootloader Keil 工程 |
| `tools/ota_send.py` | PC 侧 MQTT OTA 下发脚本 |
| `Doc/` | 代码架构与源码手册、面试核心问答 |
| `QtServer/` | Qt 服务端与客户端 |

## 编译与烧录

- Keil MDK 5.38 + STM32F1 DFP 器件包
- 先烧录 `MDK-ARM_Bootloader/stm32_001/bootloader.hex`（`0x08000000`），再烧录 APP（`0x08002800`）
- 编译前在 `Core/Inc/app_config.h` 填入自己的 `ESP_WIFI_SSID`、`ESP_WIFI_PASSWORD` 及 MQTT Broker 地址（已脱敏为占位符）

## Qt 服务端实现

- 基于 QtMqtt 实现多设备接入，订阅设备遥测主题，JSON 字段校验后入库
- SQLite 建表加 `device_id+seq` 联合唯一索引，参数绑定 + `INSERT OR IGNORE` 实现幂等写入，解决 MQTT 重发、Flash 补发的重复数据问题
- 封装 TCP 中转层，监听 6666 端口，JSON + 换行符分帧解决粘包半包，推送实时数据到 Qt 客户端
- 内嵌轻量 Web 监控页，浏览器直接访问即可查看实时数据

## 说明

- 代码中的 WiFi 名称与密码已脱敏，不含个人敏感信息；MQTT 使用公共测试 Broker / 自建 EMQX 地址，无硬编码密钥。
- 完整复盘（含每步改动备份与 `分析.md`）见本地仓库，未随公开仓库上传。
