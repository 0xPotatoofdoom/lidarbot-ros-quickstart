// Host test for main/gyro_zupt.c (no ESP-IDF needed):
//   cc -std=c11 -Wall -Wextra -fsanitize=address,undefined -I main test/test_gyro_zupt.c main/gyro_zupt.c -lm -o /tmp/tgz && /tmp/tgz
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "gyro_zupt.h"

#define DPS (M_PI / 180.0)
static const double GRAV[3] = {0, 0, 9.81};

static void run(zupt_t *z, double gz, const double a[3], bool still, double secs) {
    double g[3] = {0.001, -0.002, gz};
    for (int i = 0; i < (int)(secs * 250); i++) zupt_step(z, g, a, still, 0.004);
}

int main(void) {
    zupt_t z;
    const double zero[3] = {0, 0, 0};
    const double bad[3] = {0, 0, -4.0 * DPS};          // learned while being moved: off by 4 deg/s

    // Parked with a bad bias: not before the settle time, then converges.
    zupt_init(&z, bad);
    run(&z, 0.0, GRAV, true, 0.9);
    assert(!z.active && fabs(z.bias[2] - bad[2]) < 1e-12);
    run(&z, 0.0, GRAV, true, 0.2);
    assert(z.active);
    run(&z, 0.0, GRAV, true, 10.0);
    assert(fabs(z.bias[2]) < 0.05 * DPS);              // 4 deg/s -> under 0.05 after ~10 s

    // Driving (wheels turning): never learns, even if the gyro is quiet.
    zupt_init(&z, bad);
    run(&z, 0.0, GRAV, false, 20.0);
    assert(!z.active && fabs(z.bias[2] - bad[2]) < 1e-12);

    // Turned by hand with the wheels still (30 deg/s): too fast to be bias, never learns.
    zupt_init(&z, zero);
    run(&z, 30.0 * DPS, GRAV, true, 10.0);
    assert(!z.active && fabs(z.bias[2]) < 1e-12);

    // Carried (accelerometer jumping about): never learns.
    zupt_init(&z, bad);
    double g[3] = {0, 0, 0};
    for (int i = 0; i < 2500; i++) {
        double a[3] = {0.0, (i % 50 < 25) ? 1.0 : -1.0, 9.81};
        zupt_step(&z, g, a, true, 0.004);
        assert(!z.active);
    }
    assert(fabs(z.bias[2] - bad[2]) < 1e-12);

    // Moving again stops learning at once and restarts the settle time.
    zupt_init(&z, zero);
    run(&z, 0.0, GRAV, true, 2.0);
    assert(z.active);
    run(&z, 0.0, GRAV, false, 0.004);
    assert(!z.active && z.still_s == 0.0);

    // A stalled loop (dt 2 s) doesn't count toward the settle time.
    zupt_init(&z, zero);
    zupt_step(&z, g, GRAV, true, 2.0);
    assert(!z.active);

    puts("gyro_zupt: all tests passed");
    return 0;
}
