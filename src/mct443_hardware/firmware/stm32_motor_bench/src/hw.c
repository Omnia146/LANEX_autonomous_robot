// Register-level drivers: clock, SysTick, TIM1 PWM, TIM2 encoder, TIM4 sampler, USART2, B1 button.
#include "hw.h"
#include "config.h"
#include "speed.h"
#include "stm32f4xx.h"

#define GPIO_IN  0u
#define GPIO_OUT 1u
#define GPIO_AF  2u
#define PULL_NONE 0u
#define PULL_UP   1u
#define PULL_DOWN 2u

#define PIN_PWM  8u   // PA8  TIM1_CH1
#define PIN_IN1  5u   // PB5
#define PIN_IN2  4u   // PB4
#define PIN_LED  5u   // PA5

static void gpio_cfg(GPIO_TypeDef *g, uint32_t pin, uint32_t mode, uint32_t af, uint32_t pull)
{
    g->MODER   = (g->MODER & ~(3u << (pin * 2))) | (mode << (pin * 2));
    g->PUPDR   = (g->PUPDR & ~(3u << (pin * 2))) | (pull << (pin * 2));
    g->OTYPER &= ~(1u << pin);
    g->OSPEEDR = (g->OSPEEDR & ~(3u << (pin * 2))) | (2u << (pin * 2));
    volatile uint32_t *afr = &g->AFR[pin >> 3];
    *afr = (*afr & ~(0xFu << ((pin & 7u) * 4))) | (af << ((pin & 7u) * 4));
}

static inline void pin_write(GPIO_TypeDef *g, uint32_t pin, int high)
{
    g->BSRR = high ? (1u << pin) : (1u << (pin + 16));
}

// ---------------------------------------------------------------- safe outputs at boot
void hw_outputs_safe(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    // Latch "low" in the output registers before switching the pins to outputs, so they never
    // glitch high. Pull-downs on top of the external ones keep them low while still inputs.
    pin_write(GPIOA, PIN_PWM, 0);
    pin_write(GPIOB, PIN_IN1, 0);
    pin_write(GPIOB, PIN_IN2, 0);
    pin_write(GPIOA, PIN_LED, 0);
    gpio_cfg(GPIOA, PIN_PWM, GPIO_OUT, 0, PULL_DOWN);
    gpio_cfg(GPIOB, PIN_IN1, GPIO_OUT, 0, PULL_DOWN);
    gpio_cfg(GPIOB, PIN_IN2, GPIO_OUT, 0, PULL_DOWN);
    gpio_cfg(GPIOA, PIN_LED, GPIO_OUT, 0, PULL_NONE);
}

// ---------------------------------------------------------------- clock: 84 MHz
int hw_clock_init(void)
{
    // Nucleo-64: the ST-LINK feeds an 8 MHz MCO clock into OSC_IN (HSE bypass). If the solder
    // bridge for it is open, fall back to the 16 MHz internal HSI (factory trimmed, +/-1 %).
    int hse = 0;
    RCC->CR |= RCC_CR_HSEBYP | RCC_CR_HSEON;
    for (uint32_t i = 0; i < 200000u; i++) {
        if (RCC->CR & RCC_CR_HSERDY) { hse = 1; break; }
    }
    if (!hse) {
        RCC->CR &= ~RCC_CR_HSEON;
        RCC->CR &= ~RCC_CR_HSEBYP;
    }

    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_2WS;

    // VCO in = 1 MHz, VCO = 336 MHz, SYSCLK = VCO/4 = 84 MHz, 48 MHz domain = VCO/7
    uint32_t m = hse ? 8u : 16u;
    uint32_t cfg = RCC->PLLCFGR;
    cfg &= ~(RCC_PLLCFGR_PLLM | RCC_PLLCFGR_PLLN | RCC_PLLCFGR_PLLP | RCC_PLLCFGR_PLLSRC | RCC_PLLCFGR_PLLQ);
    cfg |= (m << RCC_PLLCFGR_PLLM_Pos) | (336u << RCC_PLLCFGR_PLLN_Pos) | (1u << RCC_PLLCFGR_PLLP_Pos) |
           (7u << RCC_PLLCFGR_PLLQ_Pos) | (hse ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI);
    RCC->PLLCFGR = cfg;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    // AHB = 84 MHz, APB1 = 42 MHz (timers 84 MHz), APB2 = 84 MHz
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) | RCC_CFGR_PPRE1_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    SystemCoreClock = SYSCLK_HZ;
    return hse;
}

// ---------------------------------------------------------------- SysTick 1 kHz
static volatile uint32_t s_ms;
void SysTick_Handler(void) { s_ms++; }
uint32_t millis(void) { return s_ms; }
void hw_systick_init(void) { SysTick_Config(SYSCLK_HZ / 1000u); }

// ---------------------------------------------------------------- TIM1 PWM + direction
#define PWM_ARR (SYSCLK_HZ / PWM_FREQ_HZ - 1u)
static volatile int32_t s_permille;
static volatile int     s_sign;
static volatile int     s_estop;

static void dir_pins(int sign)
{
#if DRIVER_MODE == DRIVER_EN_IN1_IN2
    pin_write(GPIOB, PIN_IN1, sign > 0);
    pin_write(GPIOB, PIN_IN2, sign < 0);
#elif DRIVER_MODE == DRIVER_PWM_DIR
    pin_write(GPIOB, PIN_IN1, sign < 0);   // DIR: low = forward, high = reverse
    pin_write(GPIOB, PIN_IN2, 0);
#else
#error "unknown DRIVER_MODE"
#endif
}

void hw_motor_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    TIM1->CR1   = 0;
    TIM1->PSC   = 0;
    TIM1->ARR   = PWM_ARR;
    TIM1->CCR1  = 0;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;  // PWM mode 1, preloaded
    TIM1->CCER  = TIM_CCER_CC1E;                                  // active high
    TIM1->CR1   = TIM_CR1_ARPE;
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->BDTR  = TIM_BDTR_MOE;
    TIM1->CR1  |= TIM_CR1_CEN;
    // Only now hand PA8 to the timer: its output is already low (CCR1 = 0).
    gpio_cfg(GPIOA, PIN_PWM, GPIO_AF, 1u, PULL_DOWN);
    s_permille = 0;
    s_sign = 0;
    dir_pins(0);
}

void hw_motor_set_permille(int32_t pm)
{
    if (pm > 1000) pm = 1000;
    if (pm < -1000) pm = -1000;
    __disable_irq();
    if (s_estop) pm = 0;
    int sign = (pm > 0) - (pm < 0);
    if (sign != s_sign) {
        // Direction change: PWM to 0 and wait for the update event so the new compare value is
        // live, coast both inputs, then set the new direction. Takes at most one PWM period.
        TIM1->CCR1 = 0;
        TIM1->SR = ~TIM_SR_UIF;
        for (uint32_t i = 0; i < 20000u && !(TIM1->SR & TIM_SR_UIF); i++) {}  // ~50 us, bounded
        dir_pins(0);
        dir_pins(sign);
        s_sign = sign;
    }
    TIM1->CCR1 = permille_to_ccr(pm, PWM_ARR);
    s_permille = pm;
    pin_write(GPIOA, PIN_LED, pm != 0);
    __enable_irq();
}

int32_t hw_motor_get_permille(void) { return s_permille; }

void hw_motor_kill(void)
{
    s_estop = 1;
    TIM1->CCR1 = 0;
    TIM1->BDTR &= ~TIM_BDTR_MOE;      // outputs off at once (no wait for the PWM period)
    pin_write(GPIOA, PIN_PWM, 0);
    gpio_cfg(GPIOA, PIN_PWM, GPIO_OUT, 0, PULL_DOWN);
    dir_pins(0);
    s_sign = 0;
    s_permille = 0;
    pin_write(GPIOA, PIN_LED, 0);
}

void hw_motor_arm(void)
{
    __disable_irq();
    if (s_estop) {
        s_estop = 0;
        TIM1->CCR1 = 0;
        TIM1->EGR = TIM_EGR_UG;
        TIM1->BDTR |= TIM_BDTR_MOE;
        gpio_cfg(GPIOA, PIN_PWM, GPIO_AF, 1u, PULL_DOWN);
    }
    __enable_irq();
}

int hw_motor_estopped(void) { return s_estop; }

// Any CPU fault: motor off, then stop. The default handlers would spin with the PWM still running.
static void fault(void) { hw_motor_kill(); for (;;) {} }
void HardFault_Handler(void)  { fault(); }
void MemManage_Handler(void)  { fault(); }
void BusFault_Handler(void)   { fault(); }
void UsageFault_Handler(void) { fault(); }

// ---------------------------------------------------------------- TIM2 encoder (32-bit)
void hw_encoder_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    // PA0/PA1 are 5 V tolerant (FT) as long as their internal pull-ups are off (ENCODER_PULLUP 0).
    gpio_cfg(GPIOA, 0u, GPIO_AF, 1u, ENCODER_PULLUP ? PULL_UP : PULL_NONE);
    gpio_cfg(GPIOA, 1u, GPIO_AF, 1u, ENCODER_PULLUP ? PULL_UP : PULL_NONE);
    TIM2->CR1   = 0;
    TIM2->PSC   = 0;
    TIM2->ARR   = 0xFFFFFFFFu;
    TIM2->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (1u << TIM_CCMR1_CC2S_Pos) |
                  ((uint32_t)ENCODER_FILTER << TIM_CCMR1_IC1F_Pos) |
                  ((uint32_t)ENCODER_FILTER << TIM_CCMR1_IC2F_Pos);
    TIM2->CCER  = ENCODER_INVERT ? TIM_CCER_CC1P : 0u;
    TIM2->SMCR  = 3u << TIM_SMCR_SMS_Pos;          // encoder mode 3: count on both edges of A and B (x4)
    TIM2->CNT   = 0;
    TIM2->CR1   = TIM_CR1_CEN;
}

uint32_t hw_encoder_raw(void) { return TIM2->CNT; }

// ---------------------------------------------------------------- TIM4 sampler at SPEED_HZ
static void (*s_sample_cb)(void);

void hw_sampler_init(void (*cb)(void))
{
    s_sample_cb = cb;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    TIM4->PSC  = SYSCLK_HZ / 1000000u - 1u;        // 1 MHz tick (APB1 timer clock = 84 MHz)
    TIM4->ARR  = 1000000u / SPEED_HZ - 1u;
    TIM4->EGR  = TIM_EGR_UG;
    TIM4->SR   = 0;
    TIM4->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM4_IRQn, 1);
    NVIC_EnableIRQ(TIM4_IRQn);
    TIM4->CR1  = TIM_CR1_CEN;
}

void TIM4_IRQHandler(void)
{
    if (TIM4->SR & TIM_SR_UIF) {
        TIM4->SR = ~TIM_SR_UIF;
        if (s_sample_cb) s_sample_cb();
    }
}

// ---------------------------------------------------------------- USART2 (ST-LINK VCP)
#define RX_SIZE 128u
static volatile uint8_t  s_rx[RX_SIZE];
static volatile uint32_t s_rx_head, s_rx_tail;

void hw_uart_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    gpio_cfg(GPIOA, 2u, GPIO_AF, 7u, PULL_NONE);
    gpio_cfg(GPIOA, 3u, GPIO_AF, 7u, PULL_UP);
    const uint32_t pclk1 = SYSCLK_HZ / 2u;
    USART2->BRR = (pclk1 + UART_BAUD / 2u) / UART_BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 2);
    NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t c = (uint8_t)USART2->DR;           // reading DR also clears ORE
        uint32_t next = (s_rx_head + 1u) % RX_SIZE;
        if (next != s_rx_tail) { s_rx[s_rx_head] = c; s_rx_head = next; }
    }
}

int uart_getc(void)
{
    if (s_rx_tail == s_rx_head) return -1;
    int c = s_rx[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) % RX_SIZE;
    return c;
}

void uart_write(const char *s)
{
    while (*s) {
        while (!(USART2->SR & USART_SR_TXE)) {}
        USART2->DR = (uint8_t)*s++;
    }
}

// ---------------------------------------------------------------- B1 (PC13) emergency stop
void hw_button_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    gpio_cfg(GPIOC, 13u, GPIO_IN, 0, PULL_NONE);   // B1 has an external pull-up, pressed = low
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~SYSCFG_EXTICR4_EXTI13) | SYSCFG_EXTICR4_EXTI13_PC;
    EXTI->FTSR |= EXTI_FTSR_TR13;
    EXTI->PR    = EXTI_PR_PR13;
    EXTI->IMR  |= EXTI_IMR_MR13;
    NVIC_SetPriority(EXTI15_10_IRQn, 0);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void EXTI15_10_IRQHandler(void)
{
    if (EXTI->PR & EXTI_PR_PR13) {
        EXTI->PR = EXTI_PR_PR13;
        hw_motor_kill();
    }
}
