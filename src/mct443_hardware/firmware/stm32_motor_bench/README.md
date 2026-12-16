# STM32 motor bench: PWM, encoder speed, duty vs speed logging

Bench firmware for characterising one brushed DC motor with a quadrature encoder before it goes on the robot.
It is **not** the robot firmware (that is `../esp32_base`). It runs on an STM32 Nucleo-64 with register-level
CMSIS code, no HAL.

| Step | How |
|---|---|
| 1. PWM about 20 kHz with direction | TIM1_CH1 on PA8 at exactly 20.000 kHz (84 MHz / 4200, 0.024 % duty resolution); direction on PB5/PB4 |
| 2. Encoder read by a timer | TIM2 in encoder mode 3 (x4 counting on both edges of A and B), 32-bit counter, input filter on |
| 3. Speed at a fixed rate of 100 Hz or faster | TIM4 interrupt at `SPEED_HZ` = 100 Hz (hardware timed, no drift) reads the counter; speed = Δcounts over a whole number of periods |
| 4. Log duty vs speed over UART in both directions | `sweep` command steps duty 0 → +100 → 0 → −100 → 0 and prints one CSV line per point; `t` streams every 10 ms sample |
| Motor off at reset | pins driven low before the clock is even set up, PWM starts at 0 %, external pull-downs cover the reset window; fault handlers and the blue button kill the output |

Boards: Nucleo-F401RE (default), F411RE and F446RE use the same pins and also run at 84 MHz here.

## Wiring

![wiring diagram](docs/wiring.svg)

| Nucleo pin | Arduino header | Function | Goes to |
|---|---|---|---|
| PA8 | D7 | TIM1_CH1 PWM, 20 kHz | H-bridge EN / ENA / PWM (remove the ENA jumper on an L298N) |
| PB5 | D4 | IN1 (or DIR) | H-bridge IN1 |
| PB4 | D5 | IN2 | H-bridge IN2 (unused in PWM/DIR mode) |
| PA0 | A0 | TIM2_CH1 | encoder A |
| PA1 | A1 | TIM2_CH2 | encoder B |
| 3V3, GND | | | encoder VCC and GND |
| GND | | | H-bridge logic GND and supply GND (one common ground) |
| PA2/PA3 | | USART2 | nothing to wire: it is the ST-LINK virtual COM port on the USB cable |
| PC13 | B1 (blue button) | e-stop | on board |
| PA5 | LD2 (green LED) | motor driven | on board |

Notes:

- **Pull-downs (10 kΩ to GND) on PA8, PB5 and PB4.** During reset, while the board is being flashed or before
  `main()` runs, the STM32 pins float. A floating TTL input on an L298N tends to read high, so without
  pull-downs the motor can twitch or run at reset. The firmware also turns on the internal pull-downs, but only
  once it is running.
- **Encoder supply.** Power the encoder from 3V3 if it works at 3.3 V (most Hall encoders do). If it needs 5 V,
  put a divider (for example 10 kΩ / 20 kΩ) on A and B, or use open-collector outputs with the internal pull-ups
  (they are enabled on PA0/PA1). Treat PA0/PA1 as 3.3 V inputs.
- **Driver type** is set in `include/config.h`: `DRIVER_EN_IN1_IN2` (L298N, L293D, TB6612 with STBY high,
  default) or `DRIVER_PWM_DIR` (Cytron MD10C/MD13S style, D4 = DIR).
- **Supply.** Set the bench supply current limit at or below the motor's stall current. Keep the motor
  clamped: the sweep runs to 100 % in both directions.

## Configure

Everything is in `include/config.h`. Set these before trusting any speed number:

- `ENCODER_PPR`: pulses per channel per motor turn (11 for the usual JGA25-370 Hall encoder).
- `GEAR_RATIO`: motor turns per output turn (34 for the 1:34 gearbox; `1.0f` for a bare motor).
- `ENCODER_INVERT`: set to 1 if `d 30` gives a negative speed.

`COUNTS_PER_REV = ENCODER_PPR × 4 × GEAR_RATIO` (default 1496) is counts per **output shaft** turn, and all
rpm values refer to the output shaft. Check it with the manual count below.

## Build and flash

PlatformIO (same tool as the ESP32 firmware):

```bash
cd src/mct443_hardware/firmware/stm32_motor_bench
pio run -e nucleo_f401re -t upload        # or nucleo_f411re / nucleo_f446re
pio device monitor -b 115200
```

Or plain `arm-none-eabi-gcc` (`sudo apt install gcc-arm-none-eabi stlink-tools`):

```bash
make cmsis      # once: fetches the ST CMSIS headers and startup file into .cmsis/
make            # build/motor_bench.elf and .bin
make flash      # st-flash through the Nucleo's ST-LINK
make test       # host unit test of the speed math
```

Any serial terminal works (115200 8N1, it accepts `\r` or `\n`). After a reset you see:

```
# stm32 motor bench, motor OFF, clock=HSE
# duty=0.0% estop=0 cpr=1496.0 speed_hz=100 pwm_hz=20000 driver=en_in1_in2
```

`clock=HSE` means the 8 MHz clock from the ST-LINK is used. `HSI` means it fell back to the internal RC
oscillator (±1 %); that still meets 5 %, but if you want HSE check the MCO solder bridges in the Nucleo-64 user manual (UM1724).

## UART commands

| Command | Does | Output |
|---|---|---|
| `d <pct>` | set duty −100…100, sign is direction; also clears an e-stop | `# duty=37.5` |
| `s` | stop (duty 0, both inputs low = coast) | `# stopped` |
| `t` | toggle streaming of every speed sample (100 per second) | `S,t_ms,duty_pct,count,delta,rpm_inst,rpm_avg` |
| `m [ms]` | average speed over a window (default 5000 ms) | `M,duty_pct,rpm,counts,window_s` |
| `z` / `p` | zero / print the position | `P,count,rev` |
| `sweep [step] [settle_ms] [measure_ms]` | duty sweep in both directions (defaults 2 %, 800 ms, 700 ms, about 5 min) | `W,pass,duty_pct,rpm,counts,window_s` |
| `i`, `h` | info, help | |

Any key during `m` or `sweep` aborts it and stops the motor. The blue B1 button is a latched e-stop from an
interrupt: PWM and both inputs go low at once, and the motor stays off until the next `d` or `sweep`.

`rpm_inst` is one 10 ms sample, so it moves in steps of `60 × 100 / 1496 = 4.0 rpm`. `rpm_avg` is the last
100 ms. `m` and `sweep` count encoder edges over a whole number of 10 ms periods, so their resolution is
`4.0 rpm / number of periods` (0.008 rpm for `m 5000`). Use `m` or `sweep` numbers for the 5 % check.

## Duty vs speed plot (with the dead zone)

```bash
pip install pyserial matplotlib
python3 tools/run_sweep.py --port /dev/ttyACM0 --out docs/sweep.csv       # COMx on Windows
python3 tools/plot_duty_speed.py docs/sweep.csv -o docs/duty_vs_speed.png
```

The sweep runs four passes: `fwd_up` (0 → +100 %), `fwd_down` (+100 → 0 %), `rev_up` (0 → −100 %) and
`rev_down` (−100 → 0 %). The plot shades the dead zone between the reverse and forward **start duty** (lowest
duty that starts the motor from rest on a rising sweep) and marks the **stop duty** (lowest duty that keeps it
turning on a falling sweep) with dashed lines. The two differ because static friction is higher than kinetic
friction. The script also prints a line fit `rpm = k × (|duty| − d0)` for each direction, which is the
feed-forward the robot's speed loop needs (`KFF` and `PWM_MIN_MOVE` in `../esp32_base/include/config.h`).

Commit the CSV and PNG from your bench run to `docs/` so the numbers stay with the firmware.

## Acceptance tests

### 1. Motor stays off at reset

1. Wire everything, supply on, motor connected.
2. Press the black RESET button and hold it for a few seconds, then release. The motor must not move or twitch,
   during or after. The boot banner says `motor OFF`.
3. Run `d 50`, then press RESET while it spins. The motor must stop at once and stay stopped.
4. Unplug USB while the 12 V supply stays on (MCU unpowered). The motor must stay off. This one only passes
   with the pull-downs fitted.
5. Press B1 while running: `# E-STOP (B1)` and the motor stops.

### 2. Speed within 5 % of a tachometer or a manual count

Static count (checks `COUNTS_PER_REV`):

1. Supply off. Mark the output shaft or wheel with tape. Send `z`.
2. Turn the shaft by hand exactly 10 turns forward and send `p`. Expect `P,14960,10.000` (with CPR 1496).
   10 turns must read between 9.5 and 10.5; a mismatch means `ENCODER_PPR` or `GEAR_RATIO` is wrong.
3. Turn it back 10 turns: `p` must return to about 0. Turning the wrong way giving positive counts means
   swap A/B or set `ENCODER_INVERT`.

Running, against a tachometer (optical tachometer with reflective tape on the output shaft or wheel):

1. `d 30`, wait 2 s, `m 5000`. Read the tachometer at the same time. Repeat at `d 60`, `d 100`, `d -60`.
2. Error = |firmware rpm − tachometer rpm| / tachometer rpm. Must be below 5 % at every point.

Running, by manual count (no tachometer): run at a low duty where you can count turns (`d 20`), start
`m 30000` and at the same moment start counting tape passes for 30 s. Firmware rpm × 0.5 should match the
count within 5 % (a ±1 turn counting error is 3 % at 30 turns, so count at least 20 turns).

Record the results in this table and commit it:

| Duty | Firmware rpm (`m`) | Reference rpm | Method | Error |
|---|---|---|---|---|
| +30 % | | | | |
| +60 % | | | | |
| +100 % | | | | |
| −60 % | | | | |

## What was checked without hardware

- Builds clean (`-Wall -Wextra`) with arm-none-eabi-gcc 13.2 for the STM32F401RE: 33 KB flash, 4.9 KB RAM.
- `make test`: wrap-around of the 32-bit counter in both directions, rpm conversion, duty clamping, compare
  values.
- Run in the Renode STM32F4 emulator: boot banner and commands over USART2; after boot TIM1_CCR1 = 0 and
  IN1/IN2 low; `d 37.5` gives CCR1 = 1575 with IN1 high, `d -60` gives CCR1 = 2520 with IN2 high; `s` and
  the B1 interrupt return CCR1 and both inputs to 0; with encoder counts injected into TIM2, `m 1000` reported
  1500 counts in 1.000 s = 60.16 rpm, `p` after 14960 counts reported 10.000 rev, and a backwards count
  across the 32-bit wrap gave the correct negative speed.
- Not checked: the real PWM waveform, encoder-mode counting (Renode does not model it), and anything on the
  bench. Those are the acceptance tests above.

## Files

```
include/config.h        motor, encoder, driver and timing settings
include/speed.h         speed math shared with the host test
include/hw.h, src/hw.c  clock, PWM, encoder, sampler, UART, e-stop (registers)
src/main.c              sampling, streaming, measure, sweep, command line
src/syscalls.c          newlib stubs
tools/run_sweep.py      runs the sweep over serial, writes CSV
tools/plot_duty_speed.py  duty vs speed plot with the dead zone
test/test_speed.c       host unit test (make test)
docs/wiring.svg         wiring diagram
platformio.ini, Makefile, stm32f401re.ld
```
