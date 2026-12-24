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
