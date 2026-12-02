# Wheel-speed PID loop (RPM) – first version

One feedback loop: **speed of the LEFT wheel in RPM**, read by its encoder and driven by the left DRV8871.
Code: [`main.c`](main.c) (one file, bare-metal CMSIS registers, no HAL, because the project was created as an *empty* STM32CubeIDE-for-VS-Code project with no HAL in it).

![Block diagram](../block_diagram.png)

## 1. Control loop definition

| Element | Team definition |
|---|---|
| Controlled variable and units | Left wheel angular speed, **RPM** (at the gearbox output shaft) |
| Reference and how the user will set it | `ref_rpm`, typed over the ST-LINK virtual COM port (USART2, 115200 8N1): `r 60` = 60 RPM. `r -60` reverses. |
| Measured output and units | `rpm`, RPM of the left wheel, computed every Ts |
| Sensor and measurement conversion | GM25-370 Hall quadrature encoder, A/B on PA6/PA7 → TIM3 in encoder mode ×4. `rpm = Δcounts / (4 · PPR · gear) · 60 / Ts` = `Δcounts / 1496 · 6000` (PPR 11, gear 1:34 assumed) |
| Actuator and motor driver | GM25-370 12 V DC gear motor, driven by DRV8871 (LEFT) from the 11.1 V 3S battery. IN1 = PA8 (TIM1_CH1), IN2 = PA9 (TIM1_CH2), PWM 20 kHz |
| STM32 board/model | NUCLEO-F446RE (STM32F446RET6), 16 MHz HSI clock |
| Controller output and allowed range | `u` = PWM duty in **% from −100 to +100** (sign = direction). Clamped to ±100 %; integral clamped (anti-windup) when saturated |
| Proposed sampling period, Ts | **10 ms** (100 Hz), SysTick interrupt. Telemetry every 100 ms |

**Differential drive:** the first loop controls the **left wheel** only. The right motor's driver inputs (PA10/PA11) are not configured; DRV8871 inputs have internal pull-downs, so the right motor coasts. To extend: copy the same loop for the right side with TIM1_CH3/CH4 (PA10/PA11, AF1) and TIM2 encoder (PA0/PA1, AF1, 32-bit counter, so use `int32_t` for the difference), a second set of PID state variables, and a second reference. Later the path follower turns (v, ω) of the robot into two wheel references: `rpm_L = (v − ω·b/2)/(π·D)·60`, `rpm_R = (v + ω·b/2)/(π·D)·60`.

## 2. Hardware connections used by this program

| Signal | STM32 pin | Nucleo header | Peripheral | Goes to |
|---|---|---|---|---|
| PWM forward | PA8 | D7 | TIM1_CH1 (AF1) | DRV8871 LEFT IN1 |
| PWM reverse | PA9 | D8 | TIM1_CH2 (AF1) | DRV8871 LEFT IN2 |
| Encoder A | PA6 | D12 | TIM3_CH1 (AF2) | Left encoder A (C1) |
| Encoder B | PA7 | D11 | TIM3_CH2 (AF2) | Left encoder B (C2) |
| Encoder power | 3V3 / GND | CN6-4 / CN6-6 | – | Left encoder VCC / GND |
| Serial TX/RX | PA2 / PA3 | (on-board) | USART2 (AF7) | ST-LINK virtual COM → PC |

Full wiring (power, fuse, buck → E5V, bulk capacitors): see `wiring_connections.md` from the wiring thread. Internal pull-ups are enabled on PA6/PA7, which is correct only because the encoder is powered from **3.3 V**.

### Assumed motor values – check them

```c
#define ENC_PPR      11.0f   /* encoder pulses per motor rev, per channel */
#define GEAR_RATIO   34.0f   /* gearbox ratio (e.g. 1:34) */
```
The GM25-370 is sold in many gear ratios (1:4.4 … 1:499) and with 11 or 12 PPR encoders. Read the label or the seller's page. If unsure, mark the wheel, turn it exactly 1 turn by hand and read `TIM3->CNT` in the debugger: that number is `4·PPR·gear`.

## 3. How the code works (section by section)

**1. Parameters** – everything you may need to change is a `#define` or a gain at the top. Gains are **provisional**: start with P only.
```c
#define TS           0.01f        /* sampling period [s] = 10 ms */
static float Kp = 0.5f;   static float Ki = 0.0f;   static float Kd = 0.0f;
```

**FPU on** – the project builds with hard-float, so the FPU must be on before any `float` is used. The startup file calls `SystemInit()` before `main`, so it goes there:
```c
void SystemInit(void) { SCB->CPACR |= (0xFu << 20); }
```

**3. Initialization (`init`)** – turns on clocks, puts the pins in alternate-function mode, and sets up the three peripherals:
- TIM1: `ARR = 799` with no prescaler → 16 MHz / 800 = **20 kHz** PWM. `BDTR = MOE` is required because TIM1 is an advanced timer, or the pins stay off.
- TIM3: `SMCR SMS = 3` = encoder mode counting on both edges of A and B (×4) in hardware. `IC1F/IC2F = 6` filters noise.
- USART2: `BRR = 139` → 115200 baud at 16 MHz, with the receive interrupt on.
- SysTick: `SysTick_Config(F_CPU * TS)` = interrupt every 10 ms.

**4. Interrupts** – SysTick only raises a flag and counts time; the control math runs in `main`. The UART interrupt stores characters until Enter:
```c
void SysTick_Handler(void) { ms += (uint32_t)(TS * 1000); tick = 1; }
```

**5. Actuator command (`motor_set`)** – turns `u` (%) into the DRV8871 signal. Positive = PWM on IN1, IN2 low (forward). Negative = the opposite. Both 0 = coast.
```c
uint32_t ccr = (uint32_t)((duty < 0 ? -duty : duty) * PWM_ARR / 100.0f);
TIM1->CCR1 = duty > 0 ? ccr : 0;
TIM1->CCR2 = duty < 0 ? ccr : 0;
```

**6. Stop / reset (`stop`)** – safe state and clear memory, so the next start does not "kick" with an old integral:
```c
motor_set(0); mode = 0; ref_rpm = 0; u = 0; integ = 0; prev_err = 0;
```

**7. Feedback (`read_rpm`)** – counts since the last sample, converted to RPM. Casting the difference to `int16_t` makes the 16-bit counter wraparound (65535 → 0) give the right signed value:
```c
int16_t delta = (int16_t)(now - last_cnt);
return delta / COUNTS_PER_REV * 60.0f / TS;
```

**8. PID (`pid`)** – Ts appears in the integral (rectangle rule) and in the derivative (backward difference). The output is clamped to ±100 %; if it saturates, this step's integration is undone (**clamping anti-windup**), so the integral cannot grow while the motor is already at full power:
```c
integ += Ki * e * TS;
float deriv = (e - prev_err) / TS;
float out = Kp * e + integ + Kd * deriv;
if (out > U_MAX)  { out = U_MAX;  integ -= Ki * e * TS; }
if (out < -U_MAX) { out = -U_MAX; integ -= Ki * e * TS; }
```

**9. Reference input (`handle_command`)** – one letter + number:

| Command | Effect |
|---|---|
| `r 60` | reference 60 RPM, PID on |
| `u 30` | open loop 30 % duty, PID off (for checking the signal path) |
| `s` | stop and reset |
| `p 0.8` / `i 5` / `d 0.01` | change Kp / Ki / Kd live |

**10. Main loop – periodic execution, error, telemetry** – runs once per tick (every Ts):
```c
rpm = read_rpm();
err = ref_rpm - rpm;               /* error */
if (mode == 1) u = pid(err);
motor_set(u);
printf("%lu,%.1f,%.1f,%.1f,%.1f\r\n", ms, ref_rpm, rpm, err, u);   /* every 10th tick */
```
Telemetry is CSV `t_ms,ref_rpm,rpm,err_rpm,u_pct`, so a serial terminal log can be pasted straight into Excel/Python for plots.

## 4. Test evidence

| Test | Result |
|---|---|
| Compile, same flags as the project (Cortex-M4, hard-float, `-Wall -Wextra -Wpedantic -O0`), arm-none-eabi-gcc 13.2, linked with the project's startup file, syscalls and linker script | **0 errors, 0 warnings.** FLASH 39 356 B (7.5 %), RAM 4 152 B (3.2 %). `SysTick_Handler`, `USART2_IRQHandler`, `SystemInit` link over the startup's weak defaults. |
| Host simulation of the exact `pid()` function against a motor model (130 RPM at 100 %, τ = 100 ms, 1496 counts/rev quantization) | P only (Kp 0.5): settles at 24 RPM for ref 60 → steady-state error, as expected without I. PI (Kp 0.5, Ki 5): settles at 60.2 RPM in < 1 s. Ref 300 RPM (above motor max): output stays at 100 %, integral stays at 9 % (does not wind up). |
| On the real board | **Not done yet** – see the bring-up steps below. |

Compiled in Claude's Linux container with the same GCC family, not in your STM32CubeIDE for VS Code. Press **Build** once on your PC to confirm (GNU Tools for STM32 14.3).

### Bring-up steps (do in this order, wheel off the ground)
1. Build and flash. Open a serial terminal on the ST-LINK COM port at 115200. You should see `# RPM PID left wheel...` and CSV lines with `rpm = 0`.
2. Turn the wheel by hand: `rpm` must change sign with direction.
3. `u 20`: wheel turns slowly and **`rpm` must be positive**. If it is negative, swap encoder A/B wires (or motor M+/M−). If PID runs with the wrong sign the motor runs away to 100 %.
4. `u 100`: note the max RPM (no-load).
5. `s`, then `r 60` with Ki = Kd = 0: steady-state error is expected. Then `i 2` … `i 10` to remove it, add a small `d` only if it overshoots. Save the CSV logs as evidence.

## 5. Pending integration tasks
- Confirm gear ratio and PPR of your motor, update the two `#define`s.
- Run the bring-up steps on the real board and tune Kp/Ki/Kd (all gains are provisional).
- Right wheel loop (TIM2 + TIM1_CH3/CH4), same code duplicated.
- Speed resolution is ~4 RPM per count at Ts = 10 ms. If the reading is too jumpy at low speed, use Ts = 20 ms or filter the measurement.
- Derivative is on the error, so a reference step gives a D "kick"; switch to derivative on measurement if Kd is used.
- Battery voltage (PA4/A2) check and low-battery stop, timeout stop if no command is received.
- Later threads: BNO055 heading, GPS, path following feeding the two wheel references.
