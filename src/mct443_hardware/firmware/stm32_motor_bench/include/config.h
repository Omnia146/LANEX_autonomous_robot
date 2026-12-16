// ===== Motor bench configuration =====
// Edit this file for your motor, encoder and H-bridge. Everything else reads from here.
#pragma once

// ---------- Encoder / gearbox ----------
// COUNTS_PER_REV is quadrature counts (x4 decoding) per turn of the shaft you measure,
// normally the gearbox OUTPUT shaft. Check it with the manual-count test in the README
// ("z", turn the shaft 10 times by hand, "p" must print 10.00 rev).
#define ENCODER_PPR        11       // pulses per channel per MOTOR turn (lines / CPR on the label)
#define GEAR_RATIO         34.0f    // motor turns per output turn (1.0f for a bare motor)
#define COUNTS_PER_REV     (ENCODER_PPR * 4.0f * GEAR_RATIO)
#define ENCODER_INVERT     0        // 1 if a positive duty gives negative speed
#define ENCODER_FILTER     0xF      // TIMx input filter: 0xF = fDTS/32, N=8 (about 3 us at 84 MHz)

// ---------- H-bridge ----------
// DRIVER_EN_IN1_IN2: L298N, L293D, TB6612 (STBY tied high): PWM on EN/PWMA, direction on IN1/IN2.
// DRIVER_PWM_DIR:    Cytron MD10C/MD13S, Pololu "PWM/DIR" carriers: PWM pin + one DIR pin (D4).
#define DRIVER_EN_IN1_IN2  0
#define DRIVER_PWM_DIR     1
#define DRIVER_MODE        DRIVER_EN_IN1_IN2

#define PWM_FREQ_HZ        20000    // TIM1 edge-aligned PWM; 84 MHz / 20 kHz = 4200 steps
#define MAX_DUTY_PCT       100.0f   // hard clamp on every duty command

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
