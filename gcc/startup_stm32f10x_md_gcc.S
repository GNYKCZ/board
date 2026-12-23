        .syntax unified
        .cpu cortex-m3
        .fpu softvfp
        .thumb

        .global g_pfnVectors
        .global Default_Handler

        .word _sidata
        .word _sdata
        .word _edata
        .word _sbss
        .word _ebss

        .section .text.Reset_Handler
        .weak Reset_Handler
        .type Reset_Handler, %function
Reset_Handler:
        ldr   r0, =_estack
        mov   sp, r0

        ldr   r0, =_sdata
        ldr   r1, =_edata
        ldr   r2, =_sidata
        b     .Lcopy_check
.Lcopy_loop:
        ldr   r3, [r2], #4
        str   r3, [r0], #4
.Lcopy_check:
        cmp   r0, r1
        bcc   .Lcopy_loop

        ldr   r0, =_sbss
        ldr   r1, =_ebss
        movs  r2, #0
        b     .Lzero_check
.Lzero_loop:
        str   r2, [r0], #4
.Lzero_check:
        cmp   r0, r1
        bcc   .Lzero_loop

        bl    SystemInit
        bl    main
.Lhang:
        b     .Lhang
        .size Reset_Handler, . - Reset_Handler

        .section .text.Default_Handler, "ax", %progbits
Default_Handler:
.Linf:
        b     .Linf
        .size Default_Handler, . - Default_Handler

        .section .isr_vector, "a", %progbits
        .type g_pfnVectors, %object
g_pfnVectors:
        .word _estack
        .word Reset_Handler
        .word NMI_Handler
        .word HardFault_Handler
        .word MemManage_Handler
        .word BusFault_Handler
        .word UsageFault_Handler
        .word 0
        .word 0
        .word 0
        .word 0
        .word SVC_Handler
        .word DebugMon_Handler
        .word 0
        .word PendSV_Handler
        .word SysTick_Handler
        /* External Interrupts (STM32F10x Medium Density) */
        .word WWDG_IRQHandler
        .word PVD_IRQHandler
        .word TAMPER_IRQHandler
        .word RTC_IRQHandler
        .word FLASH_IRQHandler
        .word RCC_IRQHandler
        .word EXTI0_IRQHandler
        .word EXTI1_IRQHandler
        .word EXTI2_IRQHandler
        .word EXTI3_IRQHandler
        .word EXTI4_IRQHandler
        .word DMA1_Channel1_IRQHandler
        .word DMA1_Channel2_IRQHandler
        .word DMA1_Channel3_IRQHandler
        .word DMA1_Channel4_IRQHandler
        .word DMA1_Channel5_IRQHandler
        .word DMA1_Channel6_IRQHandler
        .word DMA1_Channel7_IRQHandler
        .word ADC1_2_IRQHandler
        .word USB_HP_CAN1_TX_IRQHandler
        .word USB_LP_CAN1_RX0_IRQHandler
        .word CAN1_RX1_IRQHandler
        .word CAN1_SCE_IRQHandler
        .word EXTI9_5_IRQHandler
        .word TIM1_BRK_IRQHandler
        .word TIM1_UP_IRQHandler
        .word TIM1_TRG_COM_IRQHandler
        .word TIM1_CC_IRQHandler
        .word TIM2_IRQHandler
        .word TIM3_IRQHandler
        .word TIM4_IRQHandler
        .word I2C1_EV_IRQHandler
        .word I2C1_ER_IRQHandler
        .word I2C2_EV_IRQHandler
        .word I2C2_ER_IRQHandler
        .word SPI1_IRQHandler
        .word SPI2_IRQHandler
        .word USART1_IRQHandler
        .word USART2_IRQHandler
        .word USART3_IRQHandler
        .word EXTI15_10_IRQHandler
        .word RTCAlarm_IRQHandler
        .word USBWakeUp_IRQHandler
        .size g_pfnVectors, . - g_pfnVectors

        .macro WEAK_ALIAS name
        .weak \name
        .thumb_set \name, Default_Handler
        .endm

        WEAK_ALIAS NMI_Handler
        WEAK_ALIAS HardFault_Handler
        WEAK_ALIAS MemManage_Handler
        WEAK_ALIAS BusFault_Handler
        WEAK_ALIAS UsageFault_Handler
        WEAK_ALIAS SVC_Handler
        WEAK_ALIAS DebugMon_Handler
        WEAK_ALIAS PendSV_Handler
        WEAK_ALIAS SysTick_Handler
        WEAK_ALIAS WWDG_IRQHandler
        WEAK_ALIAS PVD_IRQHandler
        WEAK_ALIAS TAMPER_IRQHandler
        WEAK_ALIAS RTC_IRQHandler
        WEAK_ALIAS FLASH_IRQHandler
        WEAK_ALIAS RCC_IRQHandler
        WEAK_ALIAS EXTI0_IRQHandler
        WEAK_ALIAS EXTI1_IRQHandler
        WEAK_ALIAS EXTI2_IRQHandler
        WEAK_ALIAS EXTI3_IRQHandler
        WEAK_ALIAS EXTI4_IRQHandler
        WEAK_ALIAS DMA1_Channel1_IRQHandler
        WEAK_ALIAS DMA1_Channel2_IRQHandler
        WEAK_ALIAS DMA1_Channel3_IRQHandler
        WEAK_ALIAS DMA1_Channel4_IRQHandler
        WEAK_ALIAS DMA1_Channel5_IRQHandler
        WEAK_ALIAS DMA1_Channel6_IRQHandler
        WEAK_ALIAS DMA1_Channel7_IRQHandler
        WEAK_ALIAS ADC1_2_IRQHandler
        WEAK_ALIAS USB_HP_CAN1_TX_IRQHandler
        WEAK_ALIAS USB_LP_CAN1_RX0_IRQHandler
        WEAK_ALIAS CAN1_RX1_IRQHandler
        WEAK_ALIAS CAN1_SCE_IRQHandler
        WEAK_ALIAS EXTI9_5_IRQHandler
        WEAK_ALIAS TIM1_BRK_IRQHandler
        WEAK_ALIAS TIM1_UP_IRQHandler
        WEAK_ALIAS TIM1_TRG_COM_IRQHandler
        WEAK_ALIAS TIM1_CC_IRQHandler
        WEAK_ALIAS TIM2_IRQHandler
        WEAK_ALIAS TIM3_IRQHandler
        WEAK_ALIAS TIM4_IRQHandler
        WEAK_ALIAS I2C1_EV_IRQHandler
        WEAK_ALIAS I2C1_ER_IRQHandler
        WEAK_ALIAS I2C2_EV_IRQHandler
        WEAK_ALIAS I2C2_ER_IRQHandler
        WEAK_ALIAS SPI1_IRQHandler
        WEAK_ALIAS SPI2_IRQHandler
        WEAK_ALIAS USART1_IRQHandler
        WEAK_ALIAS USART2_IRQHandler
        WEAK_ALIAS USART3_IRQHandler
        WEAK_ALIAS EXTI15_10_IRQHandler
        WEAK_ALIAS RTCAlarm_IRQHandler
        WEAK_ALIAS USBWakeUp_IRQHandler
