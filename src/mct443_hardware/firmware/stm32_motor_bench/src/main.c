// STM32 Nucleo motor bench: 20 kHz PWM + direction, TIM2 quadrature encoder, speed sampled at a
// fixed SPEED_HZ by TIM4, and a line-based UART console for duty commands, streaming and sweeps.
// The motor is OFF after every reset and only moves after a "d <duty>" or "sweep" command.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "config.h"
#include "speed.h"
#include "hw.h"
#include "stm32f4xx.h"

// ------------------------------------------------------------------ sampling (TIM4 interrupt)
typedef struct {
    uint32_t tick;
    uint32_t raw;
    int32_t  delta;   // counts in this sample period
    int32_t  win;     // counts over the last AVG_WINDOW periods
    int32_t  duty;    // permille at sample time
} sample_t;

#define QLEN 32u
static volatile sample_t s_q[QLEN];
static volatile uint32_t s_q_head, s_q_tail, s_q_drops;
static volatile int      s_stream;
static volatile uint32_t s_tick, s_raw;
static uint32_t s_last_raw;
static int32_t  s_hist[AVG_WINDOW];
static uint32_t s_hist_i;
static int32_t  s_win;

static void on_sample(void)
{
    uint32_t raw = hw_encoder_raw();
    int32_t d = enc_delta(raw, s_last_raw);
    s_last_raw = raw;
    s_win += d - s_hist[s_hist_i];
    s_hist[s_hist_i] = d;
    s_hist_i = (s_hist_i + 1u) % AVG_WINDOW;
    s_raw = raw;
    s_tick++;
    if (s_stream) {
        uint32_t next = (s_q_head + 1u) % QLEN;
        if (next == s_q_tail) { s_q_drops++; return; }
        volatile sample_t *e = &s_q[s_q_head];
        e->tick = s_tick; e->raw = raw; e->delta = d; e->win = s_win; e->duty = hw_motor_get_permille();
        s_q_head = next;
    }
}

static void snapshot(uint32_t *tick, uint32_t *raw)
{
    __disable_irq();
    *tick = s_tick;
    *raw = s_raw;
    __enable_irq();
}

// ------------------------------------------------------------------ output helpers
static char   s_line[128];
static size_t s_len;

static void o_str(const char *s)
{
    while (*s && s_len < sizeof(s_line) - 3u) s_line[s_len++] = *s++;
}
static void o_int(long v)
{
    char b[16];
    snprintf(b, sizeof b, "%ld", v);
    o_str(b);
}
static void o_fix(float v, int dec)   // fixed point without printf float support
{
    long scale = dec == 1 ? 10 : dec == 2 ? 100 : 1000;
    long x = (long)(v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f));
    char b[24];
    snprintf(b, sizeof b, "%s%ld.%0*ld", x < 0 ? "-" : "", labs(x) / scale, dec, labs(x) % scale);
    o_str(b);
}
static void o_end(void)
{
    s_line[s_len++] = '\r';
    s_line[s_len++] = '\n';
    s_line[s_len] = 0;
    uart_write(s_line);
    s_len = 0;
}
static void say(const char *s) { o_str(s); o_end(); }

// Streamed sample: S,t_ms,duty_pct,count,delta,rpm_inst,rpm_avg
static void service(void)
{
    while (s_q_tail != s_q_head) {
        sample_t e;
        e.tick = s_q[s_q_tail].tick; e.raw = s_q[s_q_tail].raw; e.delta = s_q[s_q_tail].delta;
        e.win = s_q[s_q_tail].win;   e.duty = s_q[s_q_tail].duty;
        s_q_tail = (s_q_tail + 1u) % QLEN;
        o_str("S,"); o_int((long)((uint64_t)e.tick * 1000u / SPEED_HZ));
        o_str(",");  o_fix(e.duty / 10.0f, 1);
        o_str(",");  o_int((long)(int32_t)e.raw);
        o_str(",");  o_int(e.delta);
        o_str(",");  o_fix(counts_to_rpm(e.delta, 1), 2);
        o_str(",");  o_fix(counts_to_rpm(e.win, AVG_WINDOW), 2);
        o_end();
    }
    if (s_q_drops) {
        o_str("# stream dropped "); o_int((long)s_q_drops); o_str(" samples (UART too slow)"); o_end();
        s_q_drops = 0;
    }
}

// Waits while servicing the stream. Returns 0 if a key was pressed or B1 e-stop hit (abort).
// Only a NEW e-stop aborts: "m" still works after an e-stop (to check the motor really stopped).
static int s_estop_at_start;
static int abort_requested(void) { return uart_getc() >= 0 || (hw_motor_estopped() && !s_estop_at_start); }

static int wait_ms(uint32_t ms)
{
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        service();
        if (abort_requested()) return 0;
    }
    return 1;
}

// Counts over (at least) n sample periods, aligned to sample ticks so the window is exact.
static int measure(uint32_t n, int32_t *counts, uint32_t *ticks)
{
    uint32_t t0, c0, t1, c1, start;
    snapshot(&start, &c0);
    do { service(); if (abort_requested()) return 0; snapshot(&t0, &c0); } while (t0 == start);
    do { service(); if (abort_requested()) return 0; snapshot(&t1, &c1); } while (t1 - t0 < n);
    *counts = enc_delta(c1, c0);
    *ticks = t1 - t0;
    return 1;
}

static uint32_t ms_to_samples(uint32_t ms)
{
    uint32_t n = ms * SPEED_HZ / 1000u;
    return n ? n : 1u;
}

// ------------------------------------------------------------------ commands
static uint32_t s_zero;   // encoder offset for "z" / "p"

static void set_duty(float pct)
{
    hw_motor_set_permille(duty_pct_to_permille(pct));
}

static void cmd_help(void)
{
    say("# commands (one per line):");
    say("#   d <pct>        set duty -100..100 (sign = direction, clamped to max_duty), re-arms after an e-stop");
    say("#   s              stop (duty 0, coast)");
    say("#   t              toggle stream: S,t_ms,duty_pct,count,delta,rpm_inst,rpm_avg");
    say("#   m [ms]         average speed over ms (default 5000): M,duty_pct,rpm,counts,window_s");
    say("#   z / p          zero / print position: P,count,rev   (manual count check)");
    say("#   sweep [step] [settle_ms] [measure_ms]   duty sweep both directions, W,... lines");
    say("#   i              info     h  this help.   Any key aborts m/sweep and stops; blue B1 = e-stop");
}

static void cmd_info(void)
{
    o_str("# duty="); o_fix(hw_motor_get_permille() / 10.0f, 1);
    o_str("% estop="); o_int(hw_motor_estopped());
    o_str(" cpr="); o_fix(COUNTS_PER_REV, 1);
    o_str(" speed_hz="); o_int(SPEED_HZ);
    o_str(" pwm_hz="); o_int(PWM_FREQ_HZ);
    o_str(" max_duty="); o_fix(MAX_DUTY_PCT, 1);
    o_str("% driver="); o_str(DRIVER_MODE == DRIVER_PWM_DIR ? "pwm_dir" : "en_in1_in2");
    o_end();
}

static void cmd_measure(uint32_t ms)
{
    int32_t counts; uint32_t ticks;
    s_estop_at_start = hw_motor_estopped();
    if (!measure(ms_to_samples(ms), &counts, &ticks)) {
        hw_motor_set_permille(0);
        say("# aborted, motor stopped");
        return;
    }
    o_str("M,"); o_fix(hw_motor_get_permille() / 10.0f, 1);
    o_str(","); o_fix(counts_to_rpm(counts, ticks), 2);
    o_str(","); o_int(counts);
    o_str(","); o_fix((float)ticks / (float)SPEED_HZ, 3);
    o_end();
}

static void cmd_pos(void)
{
    int32_t c = enc_delta(hw_encoder_raw(), s_zero);
    o_str("P,"); o_int(c); o_str(","); o_fix((float)c / COUNTS_PER_REV, 3); o_end();
}

static int sweep_point(const char *pass, int32_t pm, uint32_t settle_ms, uint32_t meas_n)
{
    hw_motor_set_permille(pm);
    if (!wait_ms(settle_ms)) return 0;
    int32_t counts; uint32_t ticks;
    if (!measure(meas_n, &counts, &ticks)) return 0;
    o_str("W,"); o_str(pass);
    o_str(","); o_fix(pm / 10.0f, 1);
    o_str(","); o_fix(counts_to_rpm(counts, ticks), 2);
    o_str(","); o_int(counts);
    o_str(","); o_fix((float)ticks / (float)SPEED_HZ, 3);
    o_end();
    return 1;
}

static void cmd_sweep(int step_pct, uint32_t settle_ms, uint32_t meas_ms)
{
    if (step_pct < 1 || step_pct > 50) { say("# step must be 1..50 %"); return; }
    int32_t step = step_pct * 10;
    int32_t max = duty_pct_to_permille(MAX_DUTY_PCT) / step * step;   // top point on the step grid
    uint32_t n = ms_to_samples(meas_ms);
    hw_motor_arm();
    s_estop_at_start = 0;
    o_str("# sweep step_pct="); o_int(step_pct); o_str(" settle_ms="); o_int((long)settle_ms);
    o_str(" measure_ms="); o_int((long)meas_ms); o_str(" cpr="); o_fix(COUNTS_PER_REV, 1);
    o_str(" speed_hz="); o_int(SPEED_HZ);
    o_str(" max_duty="); o_fix(max / 10.0f, 1); o_end();
    say("# W,pass,duty_pct,rpm,counts,window_s");
    int ok = 1;
    for (int dir = 1; dir >= -1 && ok; dir -= 2) {
        const char *up = dir > 0 ? "fwd_up" : "rev_up";
        const char *down = dir > 0 ? "fwd_down" : "rev_down";
        hw_motor_set_permille(0);
        ok = wait_ms(settle_ms);
        for (int32_t pm = 0; pm <= max && ok; pm += step) ok = sweep_point(up, dir * pm, settle_ms, n);
        for (int32_t pm = max - step; pm >= 0 && ok; pm -= step) ok = sweep_point(down, dir * pm, settle_ms, n);
    }
    hw_motor_set_permille(0);
    say(ok ? "# done" : "# aborted, motor stopped");
}

static void handle(char *line)
{
    char *argv[5];
    int argc = 0;
    for (char *tok = strtok(line, " \t,"); tok && argc < 5; tok = strtok(NULL, " \t,")) argv[argc++] = tok;
    if (argc == 0) return;
    for (char *c = argv[0]; *c; c++) *c = (char)tolower((unsigned char)*c);
    const char *c = argv[0];

    if (!strcmp(c, "d") || !strcmp(c, "duty")) {
        if (argc < 2) { say("# usage: d <pct>"); return; }
        hw_motor_arm();
        set_duty(strtof(argv[1], NULL));
        o_str("# duty="); o_fix(hw_motor_get_permille() / 10.0f, 1); o_end();
    } else if (!strcmp(c, "s") || !strcmp(c, "stop")) {
        hw_motor_set_permille(0);
        say("# stopped");
    } else if (!strcmp(c, "t") || !strcmp(c, "stream")) {
        if (argc > 1) s_stream = !strcmp(argv[1], "on") || !strcmp(argv[1], "1");
        else s_stream = !s_stream;
        if (s_stream) say("# S,t_ms,duty_pct,count,delta,rpm_inst,rpm_avg");
        else say("# stream off");
    } else if (!strcmp(c, "m")) {
        cmd_measure(argc > 1 ? (uint32_t)atol(argv[1]) : 5000u);
    } else if (!strcmp(c, "z")) {
        s_zero = hw_encoder_raw();
        say("# position zeroed");
    } else if (!strcmp(c, "p")) {
        cmd_pos();
    } else if (!strcmp(c, "sweep")) {
        cmd_sweep(argc > 1 ? atoi(argv[1]) : SWEEP_STEP_PCT,
                  argc > 2 ? (uint32_t)atol(argv[2]) : SWEEP_SETTLE_MS,
                  argc > 3 ? (uint32_t)atol(argv[3]) : SWEEP_MEASURE_MS);
    } else if (!strcmp(c, "i")) {
        cmd_info();
    } else if (!strcmp(c, "h") || !strcmp(c, "?") || !strcmp(c, "help")) {
        cmd_help();
    } else {
        say("# unknown command, h for help");
    }
}

int main(void)
{
    hw_outputs_safe();          // H-bridge inputs low before anything else
    int hse = hw_clock_init();
    hw_systick_init();
    hw_motor_init();            // PWM running at 0 % duty, both IN pins low: motor off
    hw_encoder_init();
    s_last_raw = hw_encoder_raw();
    s_zero = s_last_raw;
    hw_uart_init();
    hw_button_init();
    hw_sampler_init(on_sample);

    say("");
    o_str("# stm32 motor bench, motor OFF, clock="); o_str(hse ? "HSE" : "HSI"); o_end();
    cmd_info();
    cmd_help();

    char buf[64];
    size_t n = 0;
    int was_estopped = 0;
    for (;;) {
        service();
        if (hw_motor_estopped() && !was_estopped) say("# E-STOP (B1): motor off, send d <pct> to re-arm");
        was_estopped = hw_motor_estopped();
        int ch = uart_getc();
        if (ch < 0) continue;
        if (ch == '\r' || ch == '\n') {
            buf[n] = 0;
            if (n) handle(buf);
            n = 0;
        } else if (n < sizeof(buf) - 1u) {
            buf[n++] = (char)ch;
        }
    }
}
