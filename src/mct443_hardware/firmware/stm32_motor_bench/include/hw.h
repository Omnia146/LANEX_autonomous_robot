// Register-level drivers for the Nucleo-64 (STM32F401RE / F411RE / F446RE).
#pragma once
#include <stdint.h>

// Pin map (Arduino header names in brackets)
//   PA8  [D7]  TIM1_CH1  PWM  -> H-bridge EN / PWM      (10k pull-down to GND, see README)
//   PB5  [D4]  GPIO           -> IN1 (or DIR)           (10k pull-down to GND)
//   PB4  [D5]  GPIO           -> IN2                    (10k pull-down to GND)
//   PA0  [A0]  TIM2_CH1  encoder A
//   PA1  [A1]  TIM2_CH2  encoder B
//   PA2/PA3    USART2    ST-LINK virtual COM port
//   PA5  [D13] LD2 green LED: on while the motor is commanded
//   PC13       B1 blue button: emergency stop (latched)

void     hw_outputs_safe(void);          // first call in main(): H-bridge pins driven low
int      hw_clock_init(void);            // 84 MHz; returns 1 if HSE (ST-LINK MCO), 0 if HSI fallback
void     hw_systick_init(void);
uint32_t millis(void);

void     hw_motor_init(void);
void     hw_motor_set_permille(int32_t pm); // -1000..1000, 0 = off (coast)
int32_t  hw_motor_get_permille(void);
void     hw_motor_kill(void);            // safe from any context, also from fault handlers
void     hw_motor_arm(void);             // clear an e-stop latch
int      hw_motor_estopped(void);

void     hw_encoder_init(void);
uint32_t hw_encoder_raw(void);           // free-running 32-bit count, never reset (zeroing is an offset in main.c)

void     hw_sampler_init(void (*cb)(void)); // calls cb at exactly SPEED_HZ from the TIM4 interrupt

void     hw_uart_init(void);
void     uart_write(const char *s);
int      uart_getc(void);                // -1 when no byte is waiting

void     hw_button_init(void);
