/* Motors: TIM1 PWM 20 kHz. LEFT IN1/IN2 = PA8/PA9 (CH1/CH2), RIGHT IN1/IN2 = PA10/PA11 (CH3/CH4). */
#include "stm32f446xx.h"
#include "robot.h"

#define PWM_ARR 799                             /* 16 MHz / 800 = 20 kHz */

void motor_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    GPIOA->MODER  |= (2u << 16) | (2u << 18) | (2u << 20) | (2u << 22);   /* PA8..PA11 alternate function */
    GPIOA->AFR[1] |= (1u << 0) | (1u << 4) | (1u << 8) | (1u << 12);      /* AF1 = TIM1 */

    TIM1->ARR   = PWM_ARR;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE | (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->BDTR  = TIM_BDTR_MOE;                 /* advanced timer: enable outputs */
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* Forward: PWM on IN1, IN2 = 0. Reverse: the opposite. 0: both low = coast. */
void motor_set(int side, float duty)
{
    duty *= (side == LEFT) ? L_SIGN : R_SIGN;
    uint32_t ccr = (uint32_t)((duty < 0 ? -duty : duty) * PWM_ARR / 100.0f);
    uint32_t in1 = duty > 0 ? ccr : 0, in2 = duty < 0 ? ccr : 0;
    if (side == LEFT) { TIM1->CCR1 = in1; TIM1->CCR2 = in2; }
    else              { TIM1->CCR3 = in1; TIM1->CCR4 = in2; }
}
