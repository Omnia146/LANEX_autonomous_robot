// Pure speed math, shared by the firmware and the host unit test (test/test_speed.c).
#pragma once
#include <stdint.h>
#include "config.h"

// Signed difference of two readings of a free-running 32-bit counter. Correct across wrap-around
// as long as fewer than 2^31 counts happen between the two readings.
static inline int32_t enc_delta(uint32_t now, uint32_t before)
{
    return (int32_t)(now - before);
}

// counts measured over n_samples periods of 1/SPEED_HZ -> output shaft speed in rpm.
static inline float counts_to_rpm(int32_t counts, uint32_t n_samples)
{
    return (float)counts * 60.0f * (float)SPEED_HZ / (COUNTS_PER_REV * (float)n_samples);
}

// Duty in percent -> permille, clamped to +/-MAX_DUTY_PCT, rounded to nearest.
static inline int32_t duty_pct_to_permille(float pct)
{
    if (pct > MAX_DUTY_PCT) pct = MAX_DUTY_PCT;
    if (pct < -MAX_DUTY_PCT) pct = -MAX_DUTY_PCT;
    float pm = pct * 10.0f;
    return (int32_t)(pm >= 0.0f ? pm + 0.5f : pm - 0.5f);
}

// Permille duty -> TIM1 compare value for a period of (arr + 1) timer ticks.
static inline uint32_t permille_to_ccr(int32_t permille, uint32_t arr)
{
    uint32_t mag = (uint32_t)(permille < 0 ? -permille : permille);
    if (mag > 1000u) mag = 1000u;
    return (mag * (arr + 1u) + 500u) / 1000u;
}
