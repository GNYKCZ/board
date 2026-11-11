/* Last modified: 2026-11-08 12:21:33 UTC+8. */
#ifndef MR_MOCK_STM32
#define MR_MOCK_STM32
#include <stdint.h>
typedef int IRQn_Type;
enum { TIM2_IRQn, EXTI9_5_IRQn, TIM1_UP_IRQn, TIM3_IRQn,
 DMA1_Channel1_IRQn, DMA1_Channel2_IRQn, DMA1_Channel3_IRQn, EXTI15_10_IRQn };
typedef struct {
 volatile uint32_t DR1,DR2,DR3,CR,CR1,CR2,CFGR,ACR,AHBENR,APB1ENR,APB2ENR;
 volatile uint32_t CRL,CRH,BRR,BSRR,IDR,MAPR,EXTICR[4],IMR,RTSR,FTSR,PR;
 volatile uint32_t PSC,ARR,CCR1,CCR2,CCR3,CCR4,CNT,DIER,SR,CCER,CCMR1,CCMR2,SMCR,EGR,RCR;
 volatile uint32_t SMPR2,SQR1,SQR3,DR,CCR,CPAR,CMAR,CNDTR,ISR,IFCR,BRR_UNUSED;
} MockPeripheral;
extern MockPeripheral mock_regs[16];
#define RCC (&mock_regs[0])
#define FLASH (&mock_regs[1])
#define GPIOA (&mock_regs[2])
#define GPIOB (&mock_regs[3])
#define AFIO (&mock_regs[4])
#define EXTI (&mock_regs[5])
#define TIM1 (&mock_regs[6])
#define TIM2 (&mock_regs[7])
#define TIM3 (&mock_regs[8])
#define TIM4 (&mock_regs[9])
#define ADC1 (&mock_regs[10])
#define ADC2 (&mock_regs[15])
#define SPI1 (&mock_regs[11])
#define DMA1 (&mock_regs[12])
#define USART1 (&mock_regs[13])
#define PWR (&mock_regs[14])
extern MockPeripheral mock_bkp;
#define BKP (&mock_bkp)
extern MockPeripheral channels[3];
#define DMA1_Channel1 (&channels[0])
#define DMA1_Channel2 (&channels[1])
#define DMA1_Channel3 (&channels[2])
#define __NOP() ((void)0)
static unsigned primask;
static unsigned __get_PRIMASK(void) { return primask; }
static void __disable_irq(void) { primask=1; }
static void __set_PRIMASK(unsigned v) { primask=v; }
static void NVIC_ClearPendingIRQ(int n) { (void)n; }
static void NVIC_SetPriority(int n,unsigned p) { (void)n;(void)p; }
static void NVIC_EnableIRQ(int n) { (void)n; }
static void NVIC_SetPriorityGrouping(unsigned n) { (void)n; }
#endif
