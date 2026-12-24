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
