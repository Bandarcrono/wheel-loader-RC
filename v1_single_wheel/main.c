/**
 * Wheel-speed (RPM) PID loop - LEFT wheel only - NUCLEO-F446RE, bare-metal CMSIS.
 *
 * Pins (from wiring_connections.md):
 *   PA8  D7  TIM1_CH1 -> DRV8871 LEFT IN1   (PWM 20 kHz)
 *   PA9  D8  TIM1_CH2 -> DRV8871 LEFT IN2   (PWM 20 kHz)
 *   PA6  D12 TIM3_CH1 <- left encoder A     (encoder mode x4)
 *   PA7  D11 TIM3_CH2 <- left encoder B
 *   PA2/PA3  USART2   <-> ST-LINK virtual COM port, 115200 8N1
 *   Right driver (PA10/PA11) is not configured: DRV8871 IN pins have internal
 *   pull-downs, so the right motor stays in coast.
 *
 * Serial commands (end with Enter):
 *   r <rpm>   set reference and run the PID      e.g.  r 60
 *   u <duty>  open-loop duty -100..100 % (test)   e.g.  u 30
 *   s         stop: motor off, PID state reset
 *   p <Kp> / i <Ki> / d <Kd>   change gains live
 * Telemetry (every 100 ms, CSV):  t_ms,ref_rpm,rpm,err_rpm,u_pct
 */
#include <stdio.h>
#include <stdlib.h>
#include "stm32f446xx.h"

#define F_CPU        16000000UL   /* default HSI clock, no PLL */
#define TS           0.01f        /* sampling period [s] = 10 ms */
#define PWM_ARR      799          /* 16 MHz / 800 = 20 kHz */

#define ENC_PPR      11.0f        /* encoder pulses per motor rev, per channel */
#define GEAR_RATIO   34.0f        /* gearbox ratio (e.g. 1:34) */
#define COUNTS_PER_REV (4.0f * ENC_PPR * GEAR_RATIO)  /* x4 decoding, at the wheel shaft */

#define U_MAX        100.0f       /* controller output limit [% duty] */

static float Kp = 0.5f;
static float Ki = 5.0f;
static float Kd = 0.0f;

/* ===================== 2. Controller state ===================== */
static volatile uint32_t ms;          /* time since reset [ms] */
static volatile uint8_t  tick;        /* set every TS by SysTick */
static volatile char     line[32];    /* serial command buffer */
static volatile uint8_t  line_len, line_ready;

static float ref_rpm, rpm, err, u;    /* Variables for RPM ,*/
static float integ, prev_err;         /* PID memory */
static uint8_t mode;                  /* 0 = stopped, 1 = PID, 2 = open loop */
static uint16_t last_cnt;

/* Runs from the startup code before main: hard-float build needs the FPU on */
void SystemInit(void)
{
    SCB->CPACR |= (0xFu << 20);       /* CP10 + CP11 full access */
}

/* ===================== 3. Initialization ===================== */
static void init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_USART2EN;

    /* PA2,PA3 = AF7 (USART2); PA6,PA7 = AF2 (TIM3); PA8,PA9 = AF1 (TIM1) */
    GPIOA->MODER |= (2u << 4) | (2u << 6) | (2u << 12) | (2u << 14) | (2u << 16) | (2u << 18);
    GPIOA->AFR[0] |= (7u << 8) | (7u << 12) | (2u << 24) | (2u << 28);
    GPIOA->AFR[1] |= (1u << 0) | (1u << 4);
    GPIOA->PUPDR  |= (1u << 12) | (1u << 14);   /* pull-ups on encoder A/B (encoder on 3V3) */

    /* TIM1: PWM mode 1 on CH1/CH2, 20 kHz, duty 0 */
    TIM1->PSC  = 0;
    TIM1->ARR  = PWM_ARR;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE
                | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;                  /* advanced timer: enable outputs */
    TIM1->EGR  = TIM_EGR_UG;
    TIM1->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* TIM3: encoder mode 3 (count on both edges of A and B = x4), input filter */
    TIM3->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (1u << TIM_CCMR1_CC2S_Pos)
                | (6u << TIM_CCMR1_IC1F_Pos) | (6u << TIM_CCMR1_IC2F_Pos);
    TIM3->SMCR = 3u << TIM_SMCR_SMS_Pos;
    TIM3->ARR  = 0xFFFF;
    TIM3->CR1  = TIM_CR1_CEN;

    /* USART2: 115200 baud at 16 MHz, RX interrupt */
    USART2->BRR = 139;                          /* 16e6 / 115200 = 138.9 */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART2_IRQn);

    /* SysTick: interrupt every TS */
    SysTick_Config((uint32_t)(F_CPU * TS));
}

/* ===================== 4. Interrupts ===================== */
void SysTick_Handler(void)
{
    ms += (uint32_t)(TS * 1000);
    tick = 1;
}

void USART2_IRQHandler(void)
{
    char c = (char)USART2->DR;                  /* reading DR clears RXNE */
    if (line_ready) return;                     /* previous command not parsed yet */
    if (c == '\r' || c == '\n') {
        if (line_len) { line[line_len] = 0; line_ready = 1; }
    } else if (line_len < sizeof(line) - 1) {
        line[line_len++] = c;
    }
}

/* printf() -> USART2 (syscall.c calls this) */
int __io_putchar(int ch)
{
    while (!(USART2->SR & USART_SR_TXE)) {}
    USART2->DR = (uint8_t)ch;
    return ch;
}

/* ===================== 5. Actuator command ===================== */
/* u in % (-100..100). Forward: PWM on IN1, IN2 = 0. Reverse: the opposite. */
static void motor_set(float duty)
{
    uint32_t ccr = (uint32_t)((duty < 0 ? -duty : duty) * PWM_ARR / 100.0f);
    TIM1->CCR1 = duty > 0 ? ccr : 0;
    TIM1->CCR2 = duty < 0 ? ccr : 0;
}

/* ===================== 6. Stop / reset ===================== */
static void stop(void)
{
    motor_set(0);                               /* IN1 = IN2 = 0: coast, safe state */
    mode = 0;
    ref_rpm = 0; u = 0;
    integ = 0; prev_err = 0;                    /* clear accumulated PID state */
}

/* ===================== 7. Feedback: encoder -> RPM ===================== */
static float read_rpm(void)
{
    uint16_t now = (uint16_t)TIM3->CNT;
    int16_t delta = (int16_t)(now - last_cnt);  /* signed difference handles wraparound */
    last_cnt = now;
    return delta / COUNTS_PER_REV * 60.0f / TS;
}

/* ===================== 8. PID with saturation + anti-windup ===================== */
static float pid(float e)
{
    integ += Ki * e * TS;                       /* I term: integral uses TS */
    float deriv = (e - prev_err) / TS;          /* D term: derivative uses TS */
    prev_err = e;

    float out = Kp * e + integ + Kd * deriv;

    /* Output limit + anti-windup (clamping): if saturated, undo this step's integration */
    if (out > U_MAX)  { out = U_MAX;  integ -= Ki * e * TS; }
    if (out < -U_MAX) { out = -U_MAX; integ -= Ki * e * TS; }
    return out;
}

/* ===================== 9. Reference input: serial commands ===================== */
static void handle_command(void)
{
    char cmd = line[0];
    float val = strtof((const char *)line + 1, NULL);
    switch (cmd) {
    case 'r': ref_rpm = val; mode = 1; break;
    case 'u': stop(); mode = 2; u = val > U_MAX ? U_MAX : (val < -U_MAX ? -U_MAX : val); break;
    case 's': stop(); break;
    case 'p': Kp = val; break;
    case 'i': Ki = val; break;
    case 'd': Kd = val; break;
    default: printf("? commands: r <rpm>, u <duty>, s, p/i/d <gain>\r\n");
    }
    printf("# ref=%.1f Kp=%.3f Ki=%.3f Kd=%.4f mode=%d\r\n", ref_rpm, Kp, Ki, Kd, mode);
    line_len = 0;
    line_ready = 0;
}

int main(void)
{
    init();
    stop();
    printf("\r\n# RPM PID left wheel. t_ms,ref_rpm,rpm,err_rpm,u_pct\r\n");

    uint8_t n = 0;
    for (;;) {
        if (line_ready) handle_command();
        if (!tick) continue;
        tick = 0;

        /* everything below runs once every TS */
        rpm = read_rpm();
        err = ref_rpm - rpm;
        if (mode == 1) u = pid(err);
        motor_set(u);                           /* mode 0: u = 0, mode 2: fixed duty */

        if (++n >= 10) {                        /* telemetry every 10 samples = 100 ms */
            n = 0;
            printf("%lu,%.1f,%.1f,%.1f,%.1f\r\n", ms, ref_rpm, rpm, err, u);
        }
    }
}
