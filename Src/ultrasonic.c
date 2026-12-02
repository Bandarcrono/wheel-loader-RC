/* 3x HC-SR04, no resistors (Echo pins are 5 V-tolerant, no pull-up).
   FRONT Trig PB10 (D6) / Echo PB4 (D5)   LEFT Trig PB5 (D4) / Echo PB3 (D3)   RIGHT Trig PB0 (A3) / Echo PC7 (D9)
   Every 60 ms one sensor is fired (round robin, so they never hear each other). The echo pulse is timed with
   EXTI interrupts on both edges and the CPU cycle counter, so nothing waits. ultra_cm() gives the last reading. */
#include <stdio.h>
#include "stm32f446xx.h"
#include "robot.h"

#define NO_ECHO 999.0f                          /* nothing seen (or sensor missing) */

static float    dist[3] = { NO_ECHO, NO_ECHO, NO_ECHO };
static volatile uint32_t rise[3];
static volatile uint8_t  done[3];

static void edge(int s, GPIO_TypeDef *g, int pin)
{
    EXTI->PR = 1u << pin;
    uint32_t now = DWT->CYCCNT;
    if (g->IDR & (1u << pin)) rise[s] = now;    /* echo starts */
    else {                                      /* echo ends: 58 us per cm */
        dist[s] = (float)(now - rise[s]) / (F_CPU / 1000000) / 58.0f;
        done[s] = 1;
    }
}
void EXTI4_IRQHandler(void)   { edge(US_FRONT, GPIOB, 4); }
void EXTI3_IRQHandler(void)   { edge(US_LEFT,  GPIOB, 3); }
void EXTI9_5_IRQHandler(void) { edge(US_RIGHT, GPIOC, 7); }

void ultra_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Trig outputs PB10, PB5, PB0. PB3/PB4 start as JTAG pins: make them plain inputs, no pull-up */
    GPIOB->MODER &= ~((3u << 20) | (3u << 10) | (3u << 0) | (3u << 6) | (3u << 8));
    GPIOB->MODER |=   (1u << 20) | (1u << 10) | (1u << 0);
    GPIOB->PUPDR &= ~((3u << 6) | (3u << 8));
    GPIOC->MODER &= ~(3u << 14);                /* PC7 input */
    GPIOC->PUPDR &= ~(3u << 14);

    /* EXTI: line 3 = PB3, line 4 = PB4, line 7 = PC7, both edges */
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~(0xFu << 12)) | (1u << 12);   /* PB */
    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~((0xFu << 0) | (0xFu << 12))) | (1u << 0) | (2u << 12);   /* PB4, PC7 */
    uint32_t m = (1u << 3) | (1u << 4) | (1u << 7);
    EXTI->RTSR |= m; EXTI->FTSR |= m; EXTI->PR = m; EXTI->IMR |= m;
    NVIC_EnableIRQ(EXTI3_IRQn); NVIC_EnableIRQ(EXTI4_IRQn); NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* call every TS (10 ms) */
void ultra_step(void)
{
    static const uint8_t trig[3] = { 10, 5, 0 };   /* PB10, PB5, PB0 */
    static int s = 0, t = 0;
    if (++t < 6) return;                        /* 60 ms per sensor */
    t = 0;
    if (!done[s]) dist[s] = NO_ECHO;            /* last shot got no echo */
    s = (s + 1) % 3;
    done[s] = 0;
    GPIOB->BSRR = 1u << trig[s];                /* 10 us pulse */
    uint32_t t0 = DWT->CYCCNT;
    while (DWT->CYCCNT - t0 < 10 * (F_CPU / 1000000)) {}
    GPIOB->BSRR = 1u << (trig[s] + 16);
}

float ultra_cm(int which) { return dist[which]; }

void ultra_print(void)
{
    printf("# us front=%.0f left=%.0f right=%.0f cm (999 = no echo)\r\n", dist[US_FRONT], dist[US_LEFT], dist[US_RIGHT]);
}
