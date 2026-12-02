/* Steering servo MG996R: TIM4_CH1 on PB6 (D10), 50 Hz. Timer tick = 1 us, so CCR1 = pulse in us. */
#include "stm32f446xx.h"
#include "robot.h"

void servo_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    GPIOB->MODER  |= 2u << 12;                  /* PB6 alternate function */
    GPIOB->AFR[0] |= 2u << 24;                  /* AF2 = TIM4 */

    TIM4->PSC   = F_CPU / 1000000 - 1;          /* 16 MHz / 16 = 1 MHz -> 1 us per tick */
    TIM4->ARR   = 20000 - 1;                    /* 20 ms = 50 Hz */
    TIM4->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM4->CCER  = TIM_CCER_CC1E;
    TIM4->CCR1  = SERVO_CENTER_US;              /* wheels straight at power-on */
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void servo_us(float us)
{
    if (us < SERVO_MIN_US) us = SERVO_MIN_US;   /* never push the linkage into its end stop */
    if (us > SERVO_MAX_US) us = SERVO_MAX_US;
    TIM4->CCR1 = (uint32_t)us;
}

void servo_steer(float rad)
{
    float deg = rad * 180 / PI;                 /* + = left = higher pulse; the gears are not symmetric, so one scale per side */
    servo_us(SERVO_CENTER_US + deg * (deg > 0 ? SERVO_US_PER_DEG_L : SERVO_US_PER_DEG_R));
}
