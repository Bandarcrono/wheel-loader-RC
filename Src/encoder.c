/* Encoders in hardware x4 mode. LEFT A/B = PA6/PA7 (TIM3, 16-bit), RIGHT A/B = PA0/PA1 (TIM2, 32-bit). */
#include "stm32f446xx.h"
#include "robot.h"

static void encoder_mode(TIM_TypeDef *t)
{
    t->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (1u << TIM_CCMR1_CC2S_Pos)
             | (6u << TIM_CCMR1_IC1F_Pos) | (6u << TIM_CCMR1_IC2F_Pos);   /* inputs + noise filter */
    t->SMCR  = 3u << TIM_SMCR_SMS_Pos;          /* count both edges of A and B */
    t->ARR   = 0xFFFFFFFF;                      /* TIM3 keeps only the low 16 bits */
    t->CR1   = TIM_CR1_CEN;
}

void encoder_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;

    GPIOA->MODER  |= (2u << 0) | (2u << 2) | (2u << 12) | (2u << 14);     /* PA0, PA1, PA6, PA7 alternate function */
    GPIOA->AFR[0] |= (1u << 0) | (1u << 4) | (2u << 24) | (2u << 28);     /* AF1 = TIM2, AF2 = TIM3 */
    GPIOA->PUPDR  |= (1u << 0) | (1u << 2) | (1u << 12) | (1u << 14);     /* pull-ups (encoders on 3V3) */

    encoder_mode(TIM2);
    encoder_mode(TIM3);
}

int32_t encoder_delta(int side)
{
    static uint16_t last_l;
    static uint32_t last_r;
    if (side == LEFT) {
        uint16_t now = (uint16_t)TIM3->CNT;
        int16_t d = (int16_t)(now - last_l);    /* signed difference handles wraparound */
        last_l = now;
        return L_SIGN * d;
    }
    uint32_t now = TIM2->CNT;
    int32_t d = (int32_t)(now - last_r);
    last_r = now;
    return R_SIGN * d;
}
