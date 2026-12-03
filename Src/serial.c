/* USART2 (PA2/PA3 = ST-LINK virtual COM, 115200 8N1): printf output and text commands.
   UART5 (PD2 RX <- HC-12 TXD, PC12 TX -> HC-12 RXD, 9600 8N1): the same commands by radio, and a copy of all printf output.
   Radio TX goes through a buffer sent by interrupt, so printf never waits for the slow radio. */
#include <stdio.h>
#include <string.h>
#include "stm32f446xx.h"
#include "robot.h"

static volatile char    line[32];
static volatile uint8_t line_len, line_ready;
static volatile uint32_t last_rx;               /* time of the last byte received [ms], for the drive safety stop */
static uint8_t driving;                         /* 1: car moving by f/b/l/r/c, stops if the link goes quiet */
static float man_v, man_w, man_steer;           /* manual speed [m/s], turn rate [rad/s], wheel angle [rad] */
#define TX_N 512                                /* radio TX buffer [bytes], power of 2 */
static volatile char     tx_buf[TX_N];
static volatile uint16_t tx_head, tx_tail;      /* head: printf writes, tail: interrupt sends */
static uint32_t tel_ms = RADIO_TEL_MS, tel_last;/* radio telemetry period [ms] ("tel"), last one sent */

void serial_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    GPIOA->MODER  |= (2u << 4) | (2u << 6);     /* PA2, PA3 alternate function */
    GPIOA->AFR[0] |= (7u << 8) | (7u << 12);    /* AF7 = USART2 */
    USART2->BRR = 139;                          /* 16e6 / 115200 */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART2_IRQn);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_UART5EN;
    GPIOD->MODER  |= (2u << 4);                 /* PD2 alternate function */
    GPIOD->AFR[0] |= (8u << 8);                 /* AF8 = UART5_RX */
    GPIOC->MODER  |= (2u << 24);                /* PC12 alternate function */
    GPIOC->AFR[1] |= (8u << 16);                /* AF8 = UART5_TX */
    UART5->BRR = 1667;                          /* 16e6 / 9600 (HC-12 default) */
    UART5->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(UART5_IRQn);
}

/* one received byte from either port: build the command line */
static void rx(USART_TypeDef *u)
{
    (void)u->SR;                                /* SR then DR: clears RXNE and a possible overrun */
    char c = (char)u->DR;
    last_rx = ms;
    if (line_ready) return;                     /* previous command not handled yet */
    if (c == '\r' || c == '\n') {
        if (line_len) { line[line_len] = 0; line_ready = 1; }
    } else if (line_len < sizeof(line) - 1) {
        line[line_len++] = c;
    }
}

void USART2_IRQHandler(void) { rx(USART2); }
void UART5_IRQHandler(void)
{
    if (UART5->SR & (USART_SR_RXNE | USART_SR_ORE)) rx(UART5);
    if ((UART5->CR1 & USART_CR1_TXEIE) && (UART5->SR & USART_SR_TXE)) {
        if (tx_tail != tx_head) UART5->DR = tx_buf[tx_tail++ & (TX_N - 1)];
        else UART5->CR1 &= ~USART_CR1_TXEIE;   /* buffer empty: stop sending */
    }
}

/* printf() -> USART2 (waits, 115200 is fast) and the radio buffer (never waits).
   9600 baud = ~960 characters/s; telemetry uses ~500. If the buffer is nearly full, whole lines are
   skipped on the radio (never half lines); USB still gets everything. */
int __io_putchar(int ch)
{
    static uint8_t new_line = 1, skip;
    while (!(USART2->SR & USART_SR_TXE)) {}
    USART2->DR = (uint8_t)ch;

    uint16_t used = tx_head - tx_tail;
    if (new_line) {                             /* decide once per line: send it all or none of it */
        skip = TX_N - used < 128;
        /* telemetry lines (start with a digit) only every tel_ms: the HC-12 is half duplex, it can't
           hear commands while it transmits, so the radio needs quiet gaps. "#" replies always go */
        if (ch >= '0' && ch <= '9') {
            if (!tel_ms || ms - tel_last < tel_ms) skip = 1;
            else if (!skip) tel_last = ms;
        }
    }
    new_line = ch == '\n';
    if (!skip && used < TX_N) {
        tx_buf[tx_head & (TX_N - 1)] = (char)ch;
        tx_head++;
        UART5->CR1 |= USART_CR1_TXEIE;          /* the interrupt sends it */
    }
    return ch;
}

static void run(const char *l)
{
    char cmd[8] = "";
    float a = 0, b = 0;
    int n = sscanf(l, "%7s %f %f", cmd, &a, &b);    /* n = 1: no number given */
    float pct = n > 1 ? (a < 0 ? 0 : (a > 100 ? 100 : a)) * MAX_V / 100 : cruise_v;   /* f/b speed, default = "speed" */
    float deg = n > 1 ? a : MAX_STEER_DEG;                                              /* l/r angle, default = full */

    driving = 0;
    if      (!strcmp(cmd, "f"))    { man_v =  pct;            driving = 1; }   /* RC drive: forward */
    else if (!strcmp(cmd, "b"))    { man_v = -pct;            driving = 1; }   /* backward */
    else if (!strcmp(cmd, "l"))    { man_steer =  deg * PI / 180; driving = 1; }   /* wheels left */
    else if (!strcmp(cmd, "r"))    { man_steer = -deg * PI / 180; driving = 1; }   /* wheels right */
    else if (!strcmp(cmd, "c"))    { man_steer = 0;           driving = 1; }   /* wheels straight */
    if (driving) { nav_drive(man_v, man_steer); return; }  /* no status line: keeps the reply short when driving */

    if      (!strcmp(cmd, "go"))   { nav_stop(); nav_go(a); }
    else if (!strcmp(cmd, "turn")) { nav_stop(); nav_turn(a); }
    else if (!strcmp(cmd, "goto")) { nav_stop(); nav_goto(a, b); }
    else if (!strcmp(cmd, "zero")) { nav_stop(); odom_zero(); }
    else if (!strcmp(cmd, "auto")) { nav_stop(); nav_auto(); }
    else if (!strcmp(cmd, "v"))    { man_v = a; nav_manual(man_v, man_w); }
    else if (!strcmp(cmd, "w"))    { man_w = a * PI / 180; nav_manual(man_v, man_w); }
    else if (!strcmp(cmd, "u"))    nav_open(a);
    /* no number: only show the value (the status line below), like p/i/d */
    else if (!strcmp(cmd, "speed")) { if (n > 1) cruise_v = (a < 5 ? 5 : (a > 100 ? 100 : a)) * MAX_V / 100; }   /* go/goto speed [% of top speed] */
    else if (!strcmp(cmd, "look")) { if (n > 1) lookahead = a < 0.1f ? 0.1f : a; }     /* line following aim distance [m] */
    else if (!strcmp(cmd, "trim")) { if (n > 1 && a >= -10 && a <= 10) odom_trim = a * PI / 180; }   /* drift to the left to cancel [deg] */
    else if (!strcmp(cmd, "kt"))   { if (n > 1 && a > 0) k_turn = a; }   /* steering gain; 0 or less would stop the car steering */
    else if (!strcmp(cmd, "sv"))   { nav_stop(); servo_us(a); }            /* test: raw pulse [us] */
    else if (!strcmp(cmd, "st"))   { nav_stop(); servo_steer(a * PI / 180); }   /* test: steering angle [deg] */
#if USE_BNO055
    else if (!strcmp(cmd, "imu"))  bno055_print();
#endif
#if USE_ULTRASONIC
    else if (!strcmp(cmd, "us"))   { ultra_print(); return; }
#endif
    else if (!strcmp(cmd, "tel"))  { if (n > 1) tel_ms = a < 0 ? 0 : (uint32_t)a; }    /* radio telemetry every <ms>, 0 = off */
    else if (!strcmp(cmd, "s"))    { man_v = man_w = man_steer = 0; nav_stop(); }
    else if (!strcmp(cmd, "p"))    { if (n > 1) Kp = a; }    /* no number: only show the gains */
    else if (!strcmp(cmd, "i"))    { if (n > 1) Ki = a; }
    else if (!strcmp(cmd, "d"))    { if (n > 1) Kd = a; }
    else printf("? f/b [%%], l/r [deg], c, go <m>, turn <deg>, goto <x> <y>, zero, auto, v <m/s>, w <deg/s>, u <duty>, speed <0-100>, look <m>, kt <gain>, trim <deg>, sv <us>, st <deg>, imu, us, tel <ms>, s, p/i/d <gain>\r\n");

    printf("# state=%d speed=%.0f%% look=%.2f kt=%.2f Kp=%.3f Ki=%.3f Kd=%.4f tel=%lu trim=%.1f\r\n", state, cruise_v * 100 / MAX_V, lookahead, k_turn, Kp, Ki, Kd, tel_ms, odom_trim * 180 / PI);
}

/* Commands: see the table in README.md. A move typed while stopped waits START_DELAY_S first. */
void serial_poll(void)
{
    static char pending[32];                    /* move waiting to start */
    static uint32_t start_at;

    if (pending[0] && (int32_t)(ms - start_at) >= 0) { run(pending); pending[0] = 0; }
    if (DRIVE_TIMEOUT_MS > 0 && driving && (int32_t)(ms - last_rx) > DRIVE_TIMEOUT_MS) {
        driving = 0;                            /* radio lost or key released: stop */
        man_v = 0;
        if (state == MANUAL) { nav_stop(); printf("# no command for %d ms: stop\r\n", DRIVE_TIMEOUT_MS); }
    }
    if (!line_ready) return;

    char cmd[8] = "";
    sscanf((const char *)line, "%7s", cmd);
    int move = !strcmp(cmd, "go") || !strcmp(cmd, "turn") || !strcmp(cmd, "goto") || !strcmp(cmd, "auto")
            || !strcmp(cmd, "v") || !strcmp(cmd, "w") || !strcmp(cmd, "u");

    if (START_DELAY_S > 0 && move && state == IDLE) {
        strcpy(pending, (const char *)line);
        start_at = ms + START_DELAY_S * 1000;
        printf("# \"%s\" starts in %d s (s = cancel)\r\n", pending, START_DELAY_S);
    } else {
        pending[0] = 0;                         /* any other command, e.g. "s", cancels a waiting move */
        run((const char *)line);
    }
    line_len = 0;
    line_ready = 0;
}
