// Host unit test for include/speed.h:  make test
#include <math.h>
#include <stdio.h>
#include "speed.h"

static int fails;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

int main(void)
{
    // wrap-around of the 32-bit encoder counter, both directions
    CHECK(enc_delta(5u, 0xFFFFFFFBu) == 10);
    CHECK(enc_delta(0xFFFFFFFBu, 5u) == -10);
    CHECK(enc_delta(1000u, 400u) == 600);

    // one output revolution per second = 60 rpm, whatever the window length
    int32_t cpr = (int32_t)COUNTS_PER_REV;
    CHECK(fabsf(counts_to_rpm(cpr, SPEED_HZ) - 60.0f) < 1e-3f);
    CHECK(fabsf(counts_to_rpm(-cpr * 2, SPEED_HZ) + 120.0f) < 1e-3f);
    CHECK(fabsf(counts_to_rpm(cpr, SPEED_HZ / 2) - 120.0f) < 1e-3f);

    // duty conversion and clamping
    CHECK(duty_pct_to_permille(37.46f) == 375);
    CHECK(duty_pct_to_permille(-37.46f) == -375);
    CHECK(duty_pct_to_permille(250.0f) == (int32_t)(MAX_DUTY_PCT * 10.0f + 0.5f));
    CHECK(duty_pct_to_permille(-250.0f) == -(int32_t)(MAX_DUTY_PCT * 10.0f + 0.5f));

    // 6 V motor on a 12 V supply with a 1.5 V L298N drop: average motor voltage capped at 6 V
    CHECK(MAX_DUTY_PCT > 57.0f && MAX_DUTY_PCT < 57.2f);
    CHECK(duty_pct_to_permille(100.0f) == 571);

    // compare values for a 20 kHz period at 84 MHz (ARR = 4199)
    CHECK(permille_to_ccr(0, 4199) == 0);
    CHECK(permille_to_ccr(1000, 4199) == 4200);   // CCR > ARR = 100 % on
    CHECK(permille_to_ccr(-500, 4199) == 2100);
    CHECK(permille_to_ccr(5000, 4199) == 4200);

    printf(fails ? "%d check(s) failed\n" : "all speed math checks passed\n", fails);
    return fails != 0;
}
