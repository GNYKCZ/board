#include "board.h"
#include "gateway_config.h"
#include "stm32f10x.h"
#include "timebase.h"
#include "usart2_p1.h"
#include "usart1_debug.h"
#include "spi2_p2.h"
#include "hardware_links.h"
#include "records.h"

int GatewayBoard_Init(void)
{
    RCC_ClocksTypeDef clocks;
    SystemCoreClockUpdate();
    RCC_GetClocksFreq(&clocks);
    if (clocks.HCLK_Frequency != 72000000U || clocks.PCLK1_Frequency != 36000000U ||
        clocks.PCLK2_Frequency != 72000000U || RCC_GetSYSCLKSource() != 0x08U ||
        RCC_GetFlagStatus(RCC_FLAG_HSERDY) == RESET) { return -1; }
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    RCC->AHBENR |= RCC_AHBENR_FLITFEN;
    SCB->SCR &= ~(SCB_SCR_SLEEPDEEP_Msk | SCB_SCR_SLEEPONEXIT_Msk);
    RuntimeClock_Init();
    /* Keep diagnostics available if a later business peripheral check fails. */
    if (Timebase_Init() != 0 || USART1Debug_Init() != 0 ||
        GatewayUart2_Init() != 0 || SPI2P2_Init() != 0) { return -1; }
    if ((RCC->APB1ENR & (RCC_APB1Periph_TIM3 | RCC_APB1Periph_I2C1 |
                         RCC_APB1Periph_USART3)) != 0U) { return -1; }
#if !GW_ENABLE_USART1_DEBUG
    if ((RCC->APB2ENR & RCC_APB2Periph_USART1) != 0U) { return -1; }
#endif
    /* BKP DR1..DR3 belong to startup v2. They survive NRST/watchdog while
     * the backup domain is powered; no Flash erase on each boot. */
    {
        uint32_t boot_id;
        RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
        PWR->CR |= PWR_CR_DBP;
        boot_id=BKP->DR1==0x4757U ? ((BKP->DR3&0xffffU)<<16)|(BKP->DR2&0xffffU) : 0U;
        if (boot_id==0xffffffffU) { PWR->CR &= ~PWR_CR_DBP; return -1; }
        ++boot_id;
        BKP->DR2=boot_id&0xffffU; BKP->DR3=boot_id>>16; BKP->DR1=0x4757U;
        __DSB(); PWR->CR &= ~PWR_CR_DBP;
        GatewayLinks_SetBootEpoch(boot_id);
    }
    return 0;
}
