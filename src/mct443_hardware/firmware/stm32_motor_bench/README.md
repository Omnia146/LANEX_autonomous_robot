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

Motor: **JGA25-371, 6 V, 170 rpm, magnetic (Hall) encoder**: 11 pulses per channel per motor turn, 1:34
gearbox, so 11 × 4 × 34 = **1496 counts per output turn**. Encoder powered from 5 V. On the 12 V bench supply the
firmware caps the duty at **57 %** so the motor never sees more than its rated 6 V on average (see *Supply
and duty cap*). Expect about 170 rpm unloaded at the top of the sweep.

## Wiring

![wiring diagram](docs/wiring.svg)

| Nucleo pin | Arduino header | Function | Goes to |
|---|---|---|---|
| PA8 | D7 | TIM1_CH1 PWM, 20 kHz | H-bridge EN / ENA / PWM (remove the ENA jumper on an L298N) |
| PB5 | D4 | IN1 (or DIR) | H-bridge IN1 |
| PB4 | D5 | IN2 | H-bridge IN2 (unused in PWM/DIR mode) |
| PA0 | A0 | TIM2_CH1 | encoder A (C1, often yellow) |
| PA1 | A1 | TIM2_CH2 | encoder B (C2, often green) |
| 5V, GND | | | encoder VCC (often blue) and GND (often white) |
| GND | | | H-bridge logic GND and supply GND (one common ground) |

Motor side: motor + (M1, often red) to H-bridge OUT1, motor − (M2, often black) to OUT2. The 12 V supply goes
to the H-bridge `+12V` and `GND` terminals. Wire colours differ between sellers: go by the labels printed on the
encoder board (M1, GND, C1, C2, VCC/3.3V, M2) when there are any. If `d 30` gives a negative speed, swap C1/C2
or set `ENCODER_INVERT 1`; if you want the motor itself to turn the other way, swap M1/M2.
| PA2/PA3 | | USART2 | nothing to wire: it is the ST-LINK virtual COM port on the USB cable |
| PC13 | B1 (blue button) | e-stop | on board |
| PA5 | LD2 (green LED) | motor driven | on board |

Notes:

- **Pull-downs (10 kΩ to GND) on PA8, PB5 and PB4.** During reset, while the board is being flashed or before
  `main()` runs, the STM32 pins float. A floating TTL input on an L298N tends to read high, so without
  pull-downs the motor can twitch or run at reset. The firmware also turns on the internal pull-downs, but only
  once it is running.
- **Encoder supply.** Power the encoder from the Nucleo's 5V pin. PA0 and PA1 are 5 V tolerant (FT in the
  STM32F401RE datasheet pin table) as long as their internal pull-ups are off, which is the default
  (`ENCODER_PULLUP 0`); the encoder board has its own pull-ups. No divider needed.
- **Driver type** is set in `include/config.h`: `DRIVER_EN_IN1_IN2` (L298N, L293D, TB6612 with STBY high,
  default) or `DRIVER_PWM_DIR` (Cytron MD10C/MD13S style, D4 = DIR).
- **Supply.** Set the bench supply current limit to about 1 A, roughly the stall current of this motor
  size. Keep the motor clamped: the sweep runs to the duty cap in both directions.

## Supply and duty cap (6 V motor, 12 V supply)

The average voltage the motor sees is `duty × (supply − H-bridge drop)`. An L298N drops about 1.5–3 V, so on 12 V
the motor gets about 10.5 V at 100 % duty, which overdrives a 6 V motor. `include/config.h` computes the cap:

```c
#define SUPPLY_V       12.0f
#define DRIVER_DROP_V  1.5f    // L298N; about 0.2f for MOSFET drivers (TB6612, DRV8871)
#define MOTOR_RATED_V  6.0f
// MAX_DUTY_PCT = 100 x 6 / (12 - 1.5) = 57.1 %
```

Every `d` command and the sweep are clamped to it (`d 100` gives 57.1 %), and the boot banner prints `max_duty=`.
The 1.5 V drop is the low end of the L298N range, so the real motor voltage at the cap is at or below 6 V.

If you can, the better option is to set the bench supply to about 7.5 V and change `SUPPLY_V` to `7.5f`.
The cap then becomes 100 %, and the sweep covers the full duty range with 2.5× finer voltage steps around
the dead zone. With a MOSFET driver, set `DRIVER_DROP_V` to `0.2f` as well.

## Configure

Everything is in `include/config.h`. Set these before trusting any speed number:

- `ENCODER_PPR`: pulses per channel per motor turn (11 for the JGA25-371 Hall encoder).
- `GEAR_RATIO`: motor turns per output turn. 34 for the 6 V / 170 rpm version, but sellers also print it as
  1:35, and that 3 % difference alone uses up most of the 5 % budget. Confirm it with the manual count.
- `SUPPLY_V`, `DRIVER_DROP_V`, `MOTOR_RATED_V`: set the duty cap (above).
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
| `sweep [step] [settle_ms] [measure_ms]` | duty sweep in both directions up to the duty cap (defaults 2 %, 800 ms, 700 ms, about 3 min at a 57 % cap) | `W,pass,duty_pct,rpm,counts,window_s` |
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

The sweep runs four passes up to the duty cap (shown here for a 100 % cap): `fwd_up` (0 → +100 %),
`fwd_down` (+100 → 0 %), `rev_up` (0 → −100 %) and `rev_down` (−100 → 0 %). The plot shades the dead zone between the reverse and forward **start duty** (lowest
duty that starts the motor from rest on a rising sweep) and marks the **stop duty** (lowest duty that keeps it
turning on a falling sweep) with dashed lines. The two differ because static friction is higher than kinetic
friction. The script also prints a line fit `rpm = k × (|duty| − d0)` for each direction, which is the
feed-forward the robot's speed loop needs (`KFF` and `PWM_MIN_MOVE` in `../esp32_base/include/config.h`).

Commit the CSV and PNG from your bench run to `docs/` so the numbers stay with the firmware.

## One-command bench test

`tools/bench_test.py` runs every acceptance check below in order, tells you what to do at each step, and
prints PASS/FAIL per check plus an overall result:

```bash
pip install pyserial matplotlib
python3 tools/bench_test.py --port /dev/ttyACM0                  # with a tachometer (COM5 on Windows)
python3 tools/bench_test.py --port /dev/ttyACM0 --method count   # no tachometer: count turns for 30 s
python3 tools/bench_test.py --port /dev/ttyACM0 --skip reset,estop   # rerun only some steps
```

| Step | What you do | What the script checks |
|---|---|---|
| reset | press RESET | boot banner `motor OFF`, duty 0, speed 0 for 2 s, you confirm no twitch |
| estop | press B1 while the motor runs | `E-STOP` reported, speed 0 after it |
| direction | watch | + duty gives + rpm and − duty gives − rpm (otherwise tells you to swap A/B) |
| gear | turn the output shaft 10 turns by hand | 10.00 ± 1 % turns counted; if not, prints the `GEAR_RATIO` to put in `config.h` |
| speed | read the tachometer, or count turns | firmware rpm vs reference at 50, 75, 100 % of the duty cap and in reverse: error < 5 % |
| sweep | wait about 3 min | full duty sweep both ways, CSV + plot with the dead zone |

Everything is saved in `bench_results/<date_time>/`: `report.md` (the PASS/FAIL table, ready to paste into a
PR), `sweep.csv`, `duty_vs_speed.png` and `serial.log`. Ctrl+C at any point stops the motor. The manual
steps below are the same checks, if you prefer a serial terminal.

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

1. `d 30`, wait 2 s, `m 5000`. Read the tachometer at the same time. Repeat at `d 45`, `d 57`, `d -45`
   (with a 7.5 V supply: `d 50`, `d 80`, `d 100`, `d -80`).
2. Error = |firmware rpm − tachometer rpm| / tachometer rpm. Must be below 5 % at every point.

Running, by manual count (no tachometer): run at a low duty where you can count turns (`d 20`), start
`m 30000` and at the same moment start counting tape passes for 30 s. Firmware rpm × 0.5 should match the
count within 5 % (a ±1 turn counting error is 3 % at 30 turns, so count at least 20 turns).

Record the results in this table and commit it:

| Duty | Firmware rpm (`m`) | Reference rpm | Method | Error |
|---|---|---|---|---|
| +30 % | | | | |
| +45 % | | | | |
| +57 % | | | | |
| −45 % | | | | |

## What was checked without hardware

- Builds clean (`-Wall -Wextra`) with arm-none-eabi-gcc 13.2 for the STM32F401RE: 33 KB flash, 4.9 KB RAM.
- Duty cap: in the emulator `d 100` gives TIM1_CCR1 = 2398 of 4200 (57.1 %), and the sweep tops out on its
  step grid below the cap.
- `make test`: wrap-around of the 32-bit counter in both directions, rpm conversion, duty clamping, compare
  values.
- Run in the Renode STM32F4 emulator: boot banner and commands over USART2; after boot TIM1_CCR1 = 0 and
  IN1/IN2 low; `d 37.5` gives CCR1 = 1575 with IN1 high, `d -60` gives CCR1 = 2520 with IN2 high; `s` and
  the B1 interrupt return CCR1 and both inputs to 0; with encoder counts injected into TIM2, `m 1000` reported
  1500 counts in 1.000 s = 60.16 rpm, `p` after 14960 counts reported 10.000 rev, and a backwards count
  across the 32-bit wrap gave the correct negative speed.
- `tools/bench_test.py` dry run against the firmware in Renode, with a simulated motor (a hook on the TIM4
  interrupt advances TIM2 from the PWM duty and direction pins, with a 12 % dead zone) and scripted answers:
  e-stop, direction, gear (10.000 turns), speed (about 1 % error against the scripted tachometer) and sweep +
  plot all pass, and the report is written. The reset step can't be emulated (Renode can't reset this core
  cleanly), so it was skipped there.
- Not checked: the real PWM waveform, encoder-mode counting (Renode does not model it), and anything on the
  bench. Those are the acceptance tests above.

## Files

```
include/config.h        motor, encoder, driver and timing settings
include/speed.h         speed math shared with the host test
include/hw.h, src/hw.c  clock, PWM, encoder, sampler, UART, e-stop (registers)
src/main.c              sampling, streaming, measure, sweep, command line
src/syscalls.c          newlib stubs
tools/bench_test.py     guided acceptance test of everything, PASS/FAIL report
tools/run_sweep.py      runs the sweep over serial, writes CSV
tools/plot_duty_speed.py  duty vs speed plot with the dead zone
test/test_speed.c       host unit test (make test)
docs/wiring.svg         wiring diagram
platformio.ini, Makefile, stm32f401re.ld
```
