// ===== Pin map and constants =====
// !! PLACEHOLDER PINS: check every pin against your PCB shield before flashing. !!
#pragma once

// L298N (ENA/ENB must be PWM capable; remove the ENA/ENB jumpers on the L298N)
#define PIN_L_EN   25
#define PIN_L_IN1  26
#define PIN_L_IN2  27
#define PIN_R_EN   14
#define PIN_R_IN1  12   // strapping pin on some boards: move if boot fails
#define PIN_R_IN2  13

// 25GA370 hall encoders (A/B), 3.3 V logic
#define PIN_ENC_L_A 34
#define PIN_ENC_L_B 35
#define PIN_ENC_R_A 32
#define PIN_ENC_R_B 33

// BNO085 on I2C (SDA/SCL), address 0x4A (0x4B if ADR pulled high)
#define PIN_SDA 21
#define PIN_SCL 22
#define BNO_ADDR 0x4A

// HC-SR04 x3: ECHO is 5 V -> use a divider / level shifter to the ESP32
#define PIN_SONAR_TRIG_L 4
#define PIN_SONAR_ECHO_L 36
#define PIN_SONAR_TRIG_C 16
#define PIN_SONAR_ECHO_C 39
#define PIN_SONAR_TRIG_R 17
#define PIN_SONAR_ECHO_R 19

// Motor / control
#define PWM_FREQ_HZ      20000
#define PWM_BITS         10
#define PWM_MAX          1023
#define PWM_MIN_MOVE     260      // deadband of the L298N + gearbox (tune)
#define TICKS_PER_REV    1496.0f  // x4 quadrature counts per WHEEL rev (JGA25-370: check PPR x gear ratio on the label)
#define CTRL_HZ          100
#define KP 18.0f
#define KI 120.0f
#define KFF 60.0f                 // PWM per rad/s feed-forward
#define CMD_TIMEOUT_MS   500      // stop motors if no /esp32/wheel_cmd
