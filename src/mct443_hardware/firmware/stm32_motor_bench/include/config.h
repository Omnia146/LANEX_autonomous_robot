// ===== Motor bench configuration =====
// Edit this file for your motor, encoder and H-bridge. Everything else reads from here.
#pragma once

// ---------- Motor: JGA25-371 6 V 170 rpm with magnetic (Hall) encoder ----------
// Encoder: 11 pulses per channel per MOTOR turn, A/B outputs, 5 V supply (blue/VCC, white/GND).
// Gearbox: 6 V / 170 rpm versions are sold as 1:34 (often printed 1:35). The exact ratio decides whether the
// 5 % test passes (1:34 vs 1:35 is already 3 %), so run the manual-count test in the README
// ("z", turn the output shaft 10 times by hand, "p" must print 10.00 rev) and fix GEAR_RATIO if needed.
// COUNTS_PER_REV is quadrature counts (x4 decoding) per turn of the gearbox OUTPUT shaft.
#define ENCODER_PPR        11       // pulses per channel per motor turn
#define GEAR_RATIO         34.0f    // motor turns per output turn
#define COUNTS_PER_REV     (ENCODER_PPR * 4.0f * GEAR_RATIO)   // 1496
#define ENCODER_INVERT     0        // 1 if a positive duty gives negative speed
#define ENCODER_PULLUP     0        // internal pull-ups on A/B. Keep 0 with a 5 V encoder: the encoder board has
                                    // its own pull-ups, and an FT pin above 3.6 V needs its pull-up off.
#define ENCODER_FILTER     0xF      // TIMx input filter: 0xF = fDTS/32, N=8 (about 3 us at 84 MHz)

// ---------- Supply / motor voltage: keeps a 6 V motor from being overdriven ----------
// Average motor voltage = duty x (supply - H-bridge drop). The duty is capped so it never exceeds the
// motor's rated voltage. 12 V supply, L298N drop ~1.5 V, 6 V motor -> cap 57 %. If you can set the bench
// supply to about 7.5 V, change SUPPLY_V and you get the full 0..100 % range (better duty resolution).
#define SUPPLY_V           12.0f
#define DRIVER_DROP_V      1.5f     // L298N: 1.5..3 V (bipolar). MOSFET drivers (TB6612, DRV8871): 0.2f
#define MOTOR_RATED_V      6.0f
#define MAX_DUTY_RAW       (100.0f * MOTOR_RATED_V / (SUPPLY_V - DRIVER_DROP_V))
#define MAX_DUTY_PCT       (MAX_DUTY_RAW > 100.0f ? 100.0f : MAX_DUTY_RAW)   // hard clamp on every duty command

// ---------- H-bridge ----------
// DRIVER_EN_IN1_IN2: L298N, L293D, TB6612 (STBY tied high): PWM on EN/PWMA, direction on IN1/IN2.
// DRIVER_PWM_DIR:    Cytron MD10C/MD13S, Pololu "PWM/DIR" carriers: PWM pin + one DIR pin (D4).
#define DRIVER_EN_IN1_IN2  0
#define DRIVER_PWM_DIR     1
#define DRIVER_MODE        DRIVER_EN_IN1_IN2

#define PWM_FREQ_HZ        20000    // TIM1 edge-aligned PWM; 84 MHz / 20 kHz = 4200 steps

// ---------- Timing ----------
#define SYSCLK_HZ          84000000u
#define SPEED_HZ           100u     // fixed, hardware-timed speed sample rate (TIM4). Must be >= 100.
#define AVG_WINDOW         10u      // samples in the streamed moving average (10 = 100 ms at 100 Hz)
#define UART_BAUD          115200u  // USART2 = ST-LINK virtual COM port, no wiring needed

// ---------- Sweep defaults (overridable: "sweep <step%> <settle ms> <measure ms>") ----------
#define SWEEP_STEP_PCT     2
#define SWEEP_SETTLE_MS    800
#define SWEEP_MEASURE_MS   700

#if SPEED_HZ < 100
#error "SPEED_HZ must be at least 100"
#endif
#if (1000000u % SPEED_HZ) != 0
#error "SPEED_HZ must divide 1 MHz exactly so the sample period is exact"
#endif
