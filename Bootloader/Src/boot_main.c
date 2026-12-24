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
