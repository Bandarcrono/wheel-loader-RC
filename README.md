# RC tractor – wheel PID + navigation state machine

Car-type steering: an MG996R servo turns the **whole front axle** around its centre through a gear pair (small gear on the servo, big toothed sector on the axle). The two encoder motors drive the **rear** wheels. Heading comes from the **BNO055** (falls back to the encoders if it is missing).
The first single-wheel version (assignment 1, with its table, block diagram and explanation) is kept in [`v1_single_wheel/`](v1_single_wheel/README.md).

## What happens every 10 ms

```
encoders ─┐                                         ┌─> steering angle = atan(wheelbase·w / v) ──> servo (TIM4)
BNO055 ───┴─> odometry ──> state machine ──> (v, w) ┤
             x, y, heading,  IDLE / MANUAL / GO /     └─> rear rpm = (v ∓ w·track/2)·60/(π·D) ──> 2 × PID ──> PWM ──> DRV8871
             distance        TURN / GOTO / WAIT
```

## Files

| File | Job |
|---|---|
| `Inc/config.h` | **Every setting**: sensor switches, motor/encoder values, wheel size, gains, speeds |
| `Inc/robot.h` | Function list of all modules + the slots for the future sensors |
| `Src/main.c` | The 10 ms loop (5 numbered steps) and telemetry |
| `Src/motor.c` | TIM1 PWM → both DRV8871 |
| `Src/encoder.c` | TIM3 (left) and TIM2 (right) encoder counts |
| `Src/pid.c` | PID with output limit and anti-windup, one memory per wheel |
| `Src/odom.c` | RPM, distance, heading, x/y from the counts |
| `Src/nav.c` | State machine + the route table for `auto` |
| `Src/serial.c` | Text commands from USART2 (USB) and UART5 (HC-12 radio), `printf` to both (radio by interrupt, never waits) |
| `Src/servo.c` | TIM4 50 Hz pulse → MG996R, clamped to the safe limits |
| `Src/bno055.c` | I2C1 → BNO055 heading (IMU mode), with timeouts |
| `test/sim.c` | PC test of pid + odom + nav with a simulated motor |

## Commands (USB: 115200, ST-LINK COM port. Radio: 9600 through the HC-12. Lowercase + Enter)

**Start delay:** a move (`go`, `turn`, `goto`, `auto`, `v`, `w`, `u`) typed while the car is stopped starts **2 s later**, so you can put the car down and step back. The terminal says `# "go 3" starts in 2 s`. Any other command, like `s`, cancels it. Moves typed while already driving act at once. Change or switch off (0) with `START_DELAY_S` in `config.h`. `auto` sets (0, 0) where the car is when it starts.

| Command | Effect | State |
|---|---|---|
| `f 40` | RC drive forward at 40 % of top speed, now (no start delay). `f` alone = the `speed` setting. Keeps the steering | MANUAL (2) |
| `b 40` | RC drive backward at 40 % (`b` alone = the `speed` setting) | MANUAL (2) |
| `l 20` | RC: front wheels 20° left, also while stopped (`l` alone = full lock, 20°). Keeps the speed | MANUAL (2) |
| `r 20` | RC: front wheels 20° right (`r` alone = full lock) | MANUAL (2) |
| `c` | RC: front wheels straight | MANUAL (2) |
| `go 100` | drive 100 m straight, then stop (`go -2` = reverse 2 m) | GO (3) |
| `turn 90` | turn 90° left on a curve, driving slowly forward (`turn -90` = right, range ±180) | TURN (4) |
| `v 0.3` | manual: forward speed 0.3 m/s | MANUAL (2) |
| `w 20` | manual: turn rate 20 °/s (keeps the `v` you set). With `v 0` the wheels only steer, the car does not move | MANUAL (2) |
| `goto 3 2` | drive to the point x = 3 m, y = 2 m along the straight line from where the car is now (if it is far to the side: slow, with full steering) | GOTO (7) |
| `zero` | this spot becomes (0, 0) and this direction becomes heading 0. Send it at the start mark | IDLE (0) |
| `auto` | drive the route points in order, 10 s stop at each waypoint | GOTO (7) / WAIT (5) |
| `u 20` | open loop 20 % duty on both motors (bring-up test) | OPEN (1) |
| `look 0.3` | line following: aim 0.3 m ahead on the line (min 0.1, reset value `LOOKAHEAD_M`) | – |
| `trim 2` | the car drifts 2° to the left of where it thinks it goes: turn the whole map 2° to the right to cancel it (`trim -2` if it drifts right, range ±10, reset value `HEADING_TRIM_DEG`). `trim` alone shows it. Used by `go`, `goto` and `auto` | – |
| `kt 3` | steering gain: turn rate = kt × angle to the aim point (also used by `go` and `turn`, reset value `K_TURN`). Must be above 0. `kt` alone only shows it; same for `look`, `speed` and `tel` | – |
| `sv 1500` | test: servo pulse in µs (clamped to `SERVO_MIN_US`..`SERVO_MAX_US`), motors stop | IDLE (0) |
| `st 20` | test: steer the front wheels 20° left (`st -20` = right), motors stop | IDLE (0) |
| `imu` | print BNO055 chip ID, heading and calibration | – |
| `tel 500` | HC-12 telemetry every 500 ms (`tel 0` = off on the radio, USB keeps every 100 ms). Reset value `RADIO_TEL_MS` | – |
| `s` | stop: motors coast, PID memory cleared (the servo stays where it is) | IDLE (0) |
| `p` / `i` / `d` + number | change Kp / Ki / Kd live; the reply line shows `Kp= Ki= Kd=`. `p` alone only shows them | – |

Telemetry every 100 ms: `t_ms,state,x_m,y_m,heading_deg,refL,rpmL,refR,rpmR,uL,uR,steer_deg`.

### Driving by hand through the HC-12

1. PC side: the second HC-12 on the USB-TTL adapter (wiring: `wiring/hc12_radio_wiring.svg`). Open its COM port in a terminal (PuTTY, Tera Term, VS Code Serial Monitor) at **9600 8N1**, with Enter sending CR or CR+LF. Every command in the table works by radio too, and everything the car prints (replies, `#` lines, the 100 ms telemetry) comes back on this port as well as on USB. The HC-12 is **half duplex**: while the car's module transmits it can't hear your commands, so the radio only gets one telemetry line every 500 ms (USB still every 100 ms), which leaves quiet gaps for your commands. `tel 1000` = slower, `tel 0` = no telemetry on the radio (replies still come). If a command gets no `#` reply, send it again. If the radio falls behind, whole lines are skipped on the radio only.
2. Type `f 30` Enter: the car drives forward at 30 %. `l` Enter steers full left, `c` Enter straight, `r 10` Enter 10° right, `b 30` Enter backward, `s` Enter stop.
3. **Safety stop:** after an `f`/`b`/`l`/`r`/`c` the car stops if **nothing arrives for 1 s** (radio out of range, PC closed). To keep driving, keep sending: **hold the Enter key** (the key repeat sends empty lines, which count) or send the next command. Release Enter and the car stops within 1 s. Change the time with `DRIVE_TIMEOUT_MS` in `config.h` (0 = never stop by itself).
4. Any other command (`go`, `goto`, `auto`, `v`, `w`, `s`...) leaves RC mode; `v`/`w` keep working as before, with no safety stop.

## The state machine (`nav.c`)

```c
case GO: {
    float rem = target - odom_dist;                                   // metres left
    if (fabsf(rem) < DIST_TOL_M) { done(); break; }                   // arrived
    v_cmd = clampf(K_DIST * rem, CRUISE_V);                           // slows down near the target
    w_cmd = clampf(K_TURN * wrap(hold_th - odom_th), TURN_W);         // keeps the line straight
}
```
- `go`, `turn` and `goto` only set a target and a state. `nav_step()` then steers until the target is reached and calls `done()`.
- `done()` goes to IDLE for a single command. In `auto` it waits 10 s if the point is a waypoint, then starts the next point.

**Drive to a point (`GOTO`) with line following** – the car follows the straight line from the previous route point (or, for `goto`, from where it was when you typed it) to the next point. Every 10 ms it finds where it is along that line, adds `lookahead` metres and steers at that **aim point** on the line (this is called *pure pursuit*). If something pushes it 30 cm to the side, it steers back onto the line instead of cutting a new diagonal to the point:
```c
float t = ((odom_x - seg_x) * lx + (odom_y - seg_y) * ly) / len + lookahead;   // aim point, metres along the line
if (pass && t >= len) { step++; start_step(); break; }   // route point with stop = 0: take the next line, no slowing
if (t < len) { ax = seg_x + lx * t / len; ay = seg_y + ly * t / len; }      // else aim at the point itself
float e = wrap(atan2f(ay - odom_y, ax - odom_x) - odom_th);                // angle between our nose and the aim point
w_cmd = clampf(k_turn * e, TURN_W);
```
At a route point with `stop = 0` the car switches to the next line as soon as the aim point reaches the end of the current one, so it rounds the corner at full speed (it cuts about `lookahead` off the corner) instead of slowing down at every point. That is what makes many close points drive as one smooth curve. Points with `stop = 1` and the last point are still driven to exactly, slowing down at the end.

**Car steering (end of `nav_step`)** – the state machine still thinks in speed `v` and turn rate `w`. A car turns with `w = v·tan(steer)/wheelbase`, where `steer` is the front axle angle and `wheelbase` is the distance from the axle's pivot (centre of the big gear) to the rear wheels. So:
```c
steer_cmd = clampf(atan2f(WHEELBASE_M * w_cmd, fabsf(v_cmd)), lim) * (v_cmd < 0 ? -1 : 1);   // front wheel angle, limited
w_drive   = v_cmd * tanf(steer_cmd) / WHEELBASE_M;    // what the car really turns -> outer rear wheel a bit faster
```
A car can't turn sharper than its turning circle (about 0.55 m radius with 20° and a 0.2 m wheelbase). If it passes a point by less than that, `goto` counts it as reached instead of circling forever.

**Coordinates** – (0, 0) is where you sent `zero`. **x** is the way the robot pointed at that moment, **y** is to its left. Always start a run from the same mark, pointing the same way.

**The route** is a table of points at the top of `nav.c`. It now holds the **Campanario loop**: about 138 m, clockwise, A → I → H → G → C → B → J (I → H is 37.7 m and leaves I 1° to the left of a square corner; G → C is one straight line; the last line is B → J, 10.5 m long and 5° below the line B → A, so the car stops 3.0 m before the start mark and 0.9 m below it), no stops on the way. Start at A pointing at I: **the first leg is 38.5 m straight**. The distances are estimates from a screenshot, so measure the real corners and correct them. The PC test drives the loop in about 8 minutes at the reset speed and ends 2 cm from J. For a short test on the floor use `goto`, or write a small table like this one:
```c
//  x   y  stop  stop = 1: waypoint (10 s stop).  stop = 0: just a corner to pass
{ 2, 0, 1 },
{ 2, 2, 1 },
{ 0, 2, 1 },
{ 0, 0, 0 },      /* back to the start */
```
Give each waypoint a straight approach of at least ~1 m (add a corner point before it if needed), so the car arrives on the point and not beside it.

**A curved route** is just many points with `stop = 0` close together, about every 0.2–0.3 m. A circle arc of radius R around the centre (cx, cy) has its points at `x = cx + R·cos(a)`, `y = cy + R·sin(a)` for angles a in steps of 15°. Example, 1 m straight, then a quarter circle of radius 1 m to the right, then 2 m straight (this is the route the curve test below used):
```c
{ 1.000,  0.000, 0 },     /* straight */
{ 1.259, -0.034, 0 },     /* quarter circle, centre (1, -1), R = 1, every 15 deg */
{ 1.500, -0.134, 0 },
{ 1.707, -0.293, 0 },
{ 1.866, -0.500, 0 },
{ 1.966, -0.741, 0 },
{ 2.000, -1.000, 0 },
{ 2.000, -3.000, 0 },     /* straight, end */
```
The car can't drive a curve tighter than its turning circle: radius ≈ wheelbase / tan(20°) = 0.185 / 0.364 ≈ **0.51 m**. Keep route curves at **R ≥ 0.7 m** so there is steering left to correct errors.

### Making the path smooth: test and tune
Everything here is done with serial commands, no rebuild. The status line after each command shows `speed`, `look` and `kt`.
1. **Push test (straight line).** Mark a 4 m line on the floor. Car at the start, `zero`, then `goto 4 0`. During the first metre push the car about 30 cm to the side by hand. It should steer back and drive **on** the line, not parallel to it, and stop on the point. Watch `y_m` in the telemetry go back to 0.
2. **Lookahead.** Repeat with `look 0.2`, `look 0.3`, `look 0.5`. Small = returns to the line fast but may weave (zig-zag) around it. Big = calm and smooth, but slower back to the line and it cuts corners more. Pick the smallest value that does not weave. Do not go below ~0.2 m: the car's turning circle is 0.5 m, so it can't follow a closer aim point anyway.
3. **kt.** If it weaves even with a medium `look`, lower `kt` (`kt 2`). If it comes back to the line lazily or drifts wide in curves, raise it (`kt 4`). The PC test was best with `kt 3`.
4. **Speed.** Do 1–3 at `speed 40`. Then try `speed 60`, `speed 70`. If it starts to weave at the higher speed, raise `look` by 0.1 m or lower `kt` a little. Stay below ~80 %: near the top speed the motors have no margin left for the outer wheel in curves.
5. **Curve.** Write the quarter-circle example above into the route, build, upload, then `zero` + `auto`. Put tape on the floor along the curve and see how far off it drives. Tune `look`, then `kt` the same way.
6. Write the values you liked into `LOOKAHEAD_M`, `K_TURN` and `CRUISE_V` in `config.h` so they are the reset values.

## Sensor switches

Set one to 0 in `config.h` to run without that part. There is no GPS on this car.

| Switch | What changes | Driver | Functions |
|---|---|---|---|
| `USE_BNO055` | `odom.c` takes the heading from the IMU instead of the wheels (no slip drift) | `Src/bno055.c` (I2C1 PB8/PB9) | `bno055_init()`, `bno055_heading()` in rad, + = left |
| `USE_ULTRASONIC` | **0 now: no obstacle detection.** Set to 1 to switch it on: one front HC-SR04, `go`, `goto` and `auto` go around a small obstacle on the right (see below). `us` prints the distance | `Src/ultrasonic.c` (Trig A3/PB0, Echo D9/PC7), `Src/avoidance.c` | `ultra_init()`, `ultra_step()`, `ultra_cm()`, `ultra_close()` |

## Obstacles (front ultrasonic)

**Switched off** (`USE_ULTRASONIC 0` in `config.h`): the car does not detect obstacles. With 1 it works as below.

Detailed notes in Spanish, with the test steps: [`README_EVASION.md`](README_EVASION.md).

1. In `go` (forward), `goto` and `auto`, **two front readings in a row at 70 cm or less** (`OBST_STOP_CM`, `ULTRA_CONFIRM`) stop the motors. One stray echo is ignored.
2. Once stopped, if nothing is at 70 cm or less any more (it moved, or it was an echo), the car carries on along the same line.
3. If the obstacle is still there, it plans a detour **0.55 m to the right** at 0.15 m/s: two arcs out, a straight past the box, two arcs back, then it goes on to the same goal. It assumes a still box of about 20 × 20 cm and free space on the right.
4. If the detour does not fit (too close, too near the next corner, car more than 8° off the line, or a new echo under 35 cm during the detour) it stops in `HOLD` and waits for `s`.

States: `OBSTACLE` = 6 (not used), `AVOID` = 8. Check first that the sensor on A3/D9 is the one mounted at the front: `us` with a hand in front of it.

## Pins in use now

| Signal | Pin | Header | Peripheral |
|---|---|---|---|
| Left IN1 / IN2 | PA8 / PA9 | D7 / D8 | TIM1_CH1 / CH2 |
| Right IN1 / IN2 | PA10 / PA11 | D2 / CN10-14 | TIM1_CH3 / CH4 |
| Left encoder A / B | PA6 / PA7 | D12 / D11 | TIM3 |
| Right encoder A / B | PA0 / PA1 | A0 / A1 | TIM2 |
| Serial | PA2 / PA3 | on-board | USART2 → ST-LINK |
| HC-12 radio TXD → | PD2 | CN7-4 | UART5_RX, 9600 |
| HC-12 radio RXD ← | PC12 | CN7-3 | UART5_TX, 9600, interrupt-driven 512 B buffer |
| Servo signal | PB6 | D10 | TIM4_CH1, 50 Hz |
| BNO055 SCL / SDA | PB8 / PB9 | D15 / D14 | I2C1, 100 kHz, address 0x28 |
| Front ultrasonic Trig / Echo | PB0 / PC7 | A3 / D9 | GPIO / EXTI7, one shot every 60 ms |

## Test evidence

| Test | Result |
|---|---|
| Cross-compile, project flags (`-Wall -Wextra -Wpedantic`), arm-none-eabi-gcc 13.2, linked with the project's startup, syscalls and linker script | 0 errors, 0 warnings. Also linked in **your IDE's order** (libraries before the objects, then `m`). FLASH 68 976 B (13.2 %), RAM 4 240 B (3.2 %) |
| BNO055 + servo | Compile and link only. **Not run on hardware**; I2C timing and the heading sign need the real sensor |
| `test/sim.c` on a PC (motor model 130 rpm at 100 %, τ = 0.1 s, encoder quantization) | With car steering (wheelbase 0.2 m, 20° limit): `go 2` → 1.98 m, heading 0.0°. `turn 90` on a curve → 88.0°. `goto -1 2` → (−0.98, 1.99). `auto` 2 m square → back at x = −0.01, y = 0.02 m in 65 s. IMU heading passing 360° → 0° counts correctly |
| Line following, `test/sim.c` (2026-11-30, wheelbase 0.185 m) | `auto` 4 m + right + 4 m ends at (4.00, −3.98). **Pushed 30 cm sideways at the start:** back on the line (y = 0.000 m at x = 2 m; the old aim-at-the-point code was still 0.152 m off there), corner overshoot to x = 4.25 instead of 4.46 |
| Curved route (quarter circle R = 1 m, points every 15°, extra test not in the repo), max distance from the ideal curve | `speed 40`: `look 0.2` 0.8 cm, `look 0.3` 2.3 cm, `look 0.4` 5.4 cm, `look 0.6` 15 cm (all `kt 3`). `speed 70`, `kt 3`: `look 0.3` 0.9 cm, `look 0.4` 2.1 cm. A model only: real ground, slip and servo delay will need a bigger `look` |
| HC-12 RC drive (2026-11-30) | Cross-compiled with arm-none-eabi-gcc 13.2 and the project's startup + linker script: 0 warnings, `UART5_IRQHandler` linked. PC check of `nav_drive`: asked wheel angle = servo angle forward, backward and stopped (20°, −10°, 5°). `test/sim.c` still passes (line following unchanged). Radio itself **not tested** |
| HC-12 telemetry back (2026-12-02) | Cross-compiled, 0 warnings. Budget: CSV line ~50 characters × 10/s ≈ 500 of the ~960 characters/s at 9600 baud. **Not tested on hardware** |
| Real board | **Not done yet** |

Run the PC tests yourself (any gcc and Python 3): `python3 test/run_tests.py` (route, sensor driver and 12 obstacle scenarios).

## Testing on the robot

**First build and upload this new version.** Easiest way (no debugger needed): **Build** in VS Code, then copy `build/Debug/control-implementation.bin` onto the Nucleo drive **NOD_F446RE** in Windows Explorer. The board's LED blinks, the drive disappears and comes back, and the new program starts. If a `FAIL.TXT` appears on the drive, open it and send the text. The old program does not know `sv`, `st` or `imu` and only prints the `?` help line. The new one prints `# BNO055 ok (IMU mode)` (or `not found`) at start, and the telemetry has a 12th column `steer_deg`.

Telemetry keeps printing in every state, also when stopped, so you can push the robot by hand and watch the numbers.

### 0. Servo and BNO055 (robot on the table, wheels in the air)
**Servo** – the servo turns the big toothed sector, which turns the whole front axle. The risk is the sector running out of teeth or the axle hitting the frame or suspension arms and jamming the servo.
1. **Before power-on**, turn the front axle slowly by hand to each side and look where it must stop: before the last tooth of the sector leaves the small gear, and before anything touches. Mark both ends.
2. Servo BEC on (common GND). `sv 1500`: the axle should be straight. If not, try `sv 1480`, `sv 1520`… and write the straight value in `SERVO_CENTER_US`.
3. Go up in steps of 25 (`sv 1525`, `sv 1550`…) and watch the axle approach one of your marks. Stop one step before the mark, or as soon as the servo buzzes or the gears click. Then go down from 1500 the same way. Write the two values as `SERVO_MIN_US` / `SERVO_MAX_US`. Note: at first `sv` cannot go past 1300–1700 (safe start); if the axle hasn't reached the marks yet, widen the limits in `config.h`, rebuild, and continue.
4. Measure the axle angle at each end (protractor or a phone level app on the axle). `SERVO_US_PER_DEG_L` = (left pulse − centre) / left angle, `SERVO_US_PER_DEG_R` = (centre − right pulse) / right angle. Put the smaller of the two angles in `MAX_STEER_DEG`. **Done 2026-11-16:** centre 1650, right 1375 = 20°, left 2050 = 20°. The two scales are now computed from these three numbers, so only change the pulses.
5. `st 15` must turn the axle so the car would go **left**, `st -15` **right**. (Higher pulse = left on this car, the code assumes that.)

**BNO055**:
1. At start the terminal must say `# BNO055 ok (IMU mode)`. If it says `not found`, check 3V3, GND, SCL on D15, SDA on D14, and that ADR is on GND.
2. `imu`: `id=0xA0`. Leave the robot still for 2–3 s: `gyro=3`.
3. `zero`, then turn the robot by hand 90° to the **left**: `heading_deg` must go to about **+90**. To the right, about −90. If the sign is the other way, change `IMU_SIGN` to 1.
4. Turn it back to the start mark: `heading_deg` must come back to about 0. That shows it does not drift.

### A. Motor drivers (wheels off the ground)
1. Build + flash. The terminal shows the CSV header and lines with state 0.
2. Turn each wheel forward by hand: its `rpm` column must be positive. If it is negative, swap that encoder's A/B wires.
3. `u 20`: **both** wheels must turn forward. A wheel that turns backwards → set `L_SIGN` or `R_SIGN` to −1 in `config.h` (the right motor is mirrored, so `R_SIGN -1` is likely). `u -20` must reverse both. `s` stops.
4. If a motor does not turn, measure on its DRV8871 with a multimeter while `u 20` is active: VM ≈ battery voltage, IN1 ≈ 0.66 V (20 % of 3.3 V), IN2 = 0 V, OUT1–OUT2 ≈ 2.2 V (20 % of the battery).
5. `u 5`, `u 10`, `u 15`…: note the duty where each wheel starts to turn (dead zone).
6. `u 100`: note the top `rpmL` and `rpmR`. Compare with the speed on the motor label (at 11.1 V expect a bit less than the 12 V figure). If it is far off, `GEAR_RATIO` or `ENC_PPR` is wrong.

### B. Speed control (wheels off the ground)
1. `v 0.2`: `refL` and `refR` show 44. `rpmL`/`rpmR` must reach them in under a second and stay there.
2. Brake a wheel lightly with your hand: its `u` must rise to hold the speed. That proves the feedback works.
3. Tune: raise `p` until the wheel buzzes or hunts, then use half. Raise `i` until the speed reaches the reference quickly with no overshoot.
4. `v 0.2` then `w 30`: the front wheels steer left and the right rear wheel turns faster than the left. `s` stops.

### C. Odometry calibration (on the floor, on the same kind of ground as the circuit)
1. **Distance.** Put a tape on the floor. `zero`, then `go 3`. Measure the real distance. New `WHEEL_DIAM_M` = old × real distance / `x_m`. Repeat until three runs agree within 1 cm.
2. **Turning.** `zero`, then `turn 90`, and check with a floor mark that the car really points 90° left. With the BNO055 this should be within 1–2°. If the curve is much wider or tighter than expected, `WHEELBASE_M` or the `SERVO_US_PER_DEG_L/R` values are wrong.
3. **Straightness.** `zero`, `go 5`. Measure how far it ended to the side of the line. With the BNO055 holding the heading it should stay on the line; if it still drifts, check `SERVO_CENTER_US`.
4. `zero`, then `goto 2 2` and check where it ends. `auto` drives the Campanario loop (38.5 m straight first): only run it at the real start mark A.

## Pending
- Measured, not floor-calibrated yet: `WHEEL_DIAM_M` 86 mm, `TRACK_WIDTH_M` (rear) 195 mm, `WHEELBASE_M` (steering gear bolt to rear wheels) 185 mm. The front track (165 mm) is not used, because the whole front axle pivots. Servo centre/limits/µs-per-degree to find with test 0. Gear ratio and PPR still assumed. All gains and speeds are provisional.
- Real route table for the circuit (corner points in metres, waypoint flags, waypoint lat/lon).
- Arrival tolerance leaves ~2 cm / 2° per move; tighten `DIST_TOL_M` / `ANGLE_TOL` after tuning. Lost link stops only the RC drive commands (`f`/`b`/`l`/`r`/`c`); no stop on low battery yet.
