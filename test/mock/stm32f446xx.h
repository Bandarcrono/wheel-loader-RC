/* Host-only register facade for ultrasonic.c tests. Never used by firmware. */
#ifndef MOCK_STM32_H
#define MOCK_STM32_H
#include <stdint.h>
typedef struct { volatile uint32_t MODER, OTYPER, PUPDR, IDR, BSRR; } GPIO_TypeDef;
typedef struct { volatile uint32_t AHB1ENR, APB2ENR; } RCC_Type;
typedef struct { volatile uint32_t PR, RTSR, FTSR, IMR; } EXTI_Type;
typedef struct { volatile uint32_t EXTICR[4]; } SYSCFG_Type;
typedef struct { volatile uint32_t CTRL, CYCCNT; } DWT_Type;
typedef struct { volatile uint32_t DEMCR; } Debug_Type;
extern GPIO_TypeDef mock_b, mock_c;
extern RCC_Type mock_rcc;
extern EXTI_Type mock_exti;
extern SYSCFG_Type mock_syscfg;
extern DWT_Type mock_dwt;
extern Debug_Type mock_debug;
extern uint32_t mock_irq, mock_dwt_step;
static inline DWT_Type *read_dwt(void) { mock_dwt.CYCCNT += mock_dwt_step; return &mock_dwt; }
#define GPIOB (&mock_b)
#define GPIOC (&mock_c)
#define RCC (&mock_rcc)
#define EXTI (&mock_exti)
#define SYSCFG (&mock_syscfg)
#define DWT read_dwt()
#define CoreDebug (&mock_debug)
#define RCC_AHB1ENR_GPIOBEN (1u << 1)
#define RCC_AHB1ENR_GPIOCEN (1u << 2)
#define RCC_APB2ENR_SYSCFGEN (1u << 14)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
#define DWT_CTRL_CYCCNTENA_Msk 1u
#define EXTI9_5_IRQn 23u
static inline void NVIC_EnableIRQ(uint32_t x) { mock_irq = x; }
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t x) { (void)x; }
#endif
