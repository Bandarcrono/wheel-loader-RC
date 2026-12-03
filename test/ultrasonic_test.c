#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "stm32f446xx.h"
#include "robot.h"
GPIO_TypeDef mock_b, mock_c;
RCC_Type mock_rcc;
EXTI_Type mock_exti;
SYSCFG_Type mock_syscfg;
DWT_Type mock_dwt;
Debug_Type mock_debug;
uint32_t mock_irq, mock_dwt_step = 160;
volatile uint32_t ms;
void EXTI9_5_IRQHandler(void);

static void edge(int high, uint32_t cycles)
{
    mock_dwt_step = 0;
    mock_dwt.CYCCNT = cycles;
    mock_exti.PR = 1u << 7;
    mock_c.IDR = high ? 1u << 7 : 0;
    EXTI9_5_IRQHandler();
}
static void control_tick(uint32_t now)
{
    ms = now; mock_dwt_step = 160; ultra_step(); mock_dwt_step = 0;
}
int main(void)
{
    ultra_init();
    assert((mock_b.MODER & 3) == 1);              /* A3/PB0 output */
    assert((mock_b.MODER & ~(uint32_t)3) == 0);   /* other Trig pins untouched */
    assert(((mock_syscfg.EXTICR[1] >> 12) & 15) == 2); /* EXTI7 <- PC7/D9 */
    assert(mock_exti.IMR == (1u << 7));
    assert(mock_irq == EXTI9_5_IRQn);
    control_tick(10);
    edge(0, 1000); assert(ultra_cm(US_FRONT) == 999); /* unmatched falling edge */
    edge(1, 2000); edge(0, 2000 + 70 * 58 * 16);
    assert(fabsf(ultra_cm(US_FRONT) - 70) < .001f);
    assert(!ultra_close());                       /* one close reading is not enough */
    assert(ultra_cm(US_LEFT) == 999 && ultra_cm(US_RIGHT) == 999);
    /* Next shot at 70 ms, not the old three-sensor 180 ms period. */
    control_tick(60); edge(1, 80000); edge(0, 80000 + 20 * 58 * 16);
    assert(fabsf(ultra_cm(US_FRONT) - 70) < .001f);
    assert(!ultra_close());                       /* that echo came before the next shot: ignored, still one */
    control_tick(70); edge(1, 100000); edge(0, 100000 + 20 * 58 * 16);
    assert(fabsf(ultra_cm(US_FRONT) - 20) < .001f);
    assert(ultra_close());                        /* second shot also close: two in a row */
    control_tick(130); control_tick(150); assert(ultra_cm(US_FRONT) == 20);
    control_tick(160); assert(ultra_cm(US_FRONT) == 999); /* no echo clears stale range */
    assert(!ultra_close());                       /* and resets the count */
    edge(0, 200000); assert(ultra_cm(US_FRONT) == 999); /* late echo ignored */
    control_tick(190);
    uint32_t start = 0xfffff000u;
    edge(1, start); edge(0, start + 70u * 58u * 16u);
    assert(fabsf(ultra_cm(US_FRONT) - 70) < .001f); /* CPU cycle rollover */
    puts("PASS ultrasonic: A3/D9, front mapping, 60 ms, timeout, edge order, rollover");
}
