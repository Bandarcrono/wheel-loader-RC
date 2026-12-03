/* One FRONT HC-SR04: Trig A3/PB0, Echo D9/PC7.
 * A new pulse every 60 ms; both Echo edges are captured by EXTI7.
 * 999 means no usable echo (including a missing sensor), NOT proven clearance.
 * Left/right are intentionally inactive; their legacy API values remain 999.
 */
#include <stdio.h>
#include "stm32f446xx.h"
#include "robot.h"
#if USE_ULTRASONIC                              /* switched off in config.h: nothing below is built */

#define NO_ECHO 999.0f
#define ECHO_MASK (1u << 7)

static volatile float front_cm = NO_ECHO;
static volatile uint32_t rise_cycle;
static volatile uint8_t pending, rising_seen;
static volatile uint8_t close_n;               /* front readings in a row at or under OBST_STOP_CM */
static uint32_t shot_ms, last_trigger_ms;

void EXTI9_5_IRQHandler(void)
{
    if (!(EXTI->PR & ECHO_MASK)) return;
    EXTI->PR = ECHO_MASK;
    if (!pending) return;
    if (GPIOC->IDR & ECHO_MASK) {
        rise_cycle = DWT->CYCCNT;
        rising_seen = 1;
    } else if (rising_seen) {
        uint32_t cycles = DWT->CYCCNT - rise_cycle;
        float cm = (float)cycles / (F_CPU / 1000000u) / 58.0f;
        front_cm = cm > 0 && cm <= 400.0f ? cm : NO_ECHO;
        close_n = front_cm <= OBST_STOP_CM ? (uint8_t)(close_n < 255 ? close_n + 1 : 255) : 0;
        pending = rising_seen = 0;
    }
}

void ultra_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    GPIOB->BSRR = 1u << 16;                     /* Trig PB0 initially low */
    GPIOB->MODER = (GPIOB->MODER & ~3u) | 1u;   /* PB0 output */
    GPIOB->OTYPER &= ~1u;
    GPIOB->PUPDR &= ~3u;
    GPIOC->MODER &= ~(3u << 14);               /* PC7 input, no pull resistor */
    GPIOC->PUPDR &= ~(3u << 14);

    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~(0xFu << 12)) | (2u << 12);
    EXTI->RTSR |= ECHO_MASK;
    EXTI->FTSR |= ECHO_MASK;
    EXTI->PR = ECHO_MASK;
    EXTI->IMR |= ECHO_MASK;
    NVIC_EnableIRQ(EXTI9_5_IRQn);

    front_cm = NO_ECHO;
    pending = rising_seen = close_n = 0;
    last_trigger_ms = ms - ULTRA_PERIOD_MS;     /* first control tick triggers */
}

void ultra_step(void)
{
    uint32_t now = ms;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (pending && (uint32_t)(now - shot_ms) >= ULTRA_TIMEOUT_MS) {
        pending = rising_seen = close_n = 0;    /* no echo: not close */
        front_cm = NO_ECHO;
    }
    __set_PRIMASK(mask);
    if ((uint32_t)(now - last_trigger_ms) < ULTRA_PERIOD_MS) return;

    last_trigger_ms = shot_ms = now;
    mask = __get_PRIMASK();
    __disable_irq();
    EXTI->PR = ECHO_MASK;
    rising_seen = 0;
    pending = 1;
    __set_PRIMASK(mask);

    GPIOB->BSRR = 1u;
    uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < 10u * (F_CPU / 1000000u)) {}
    GPIOB->BSRR = 1u << 16;
}

float ultra_cm(int which) { return which == US_FRONT ? front_cm : NO_ECHO; }
int   ultra_close(void) { return close_n >= ULTRA_CONFIRM; }

void ultra_print(void)
{
    printf("# us front=%.1f cm (Trig=A3 Echo=D9; 999=no usable echo; sides disabled)\r\n", front_cm);
}
#endif
