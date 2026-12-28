#include "gyro_zupt.h"
#include <math.h>
#include <string.h>

void zupt_init(zupt_t *z, const double bias[3]) {
    memset(z, 0, sizeof *z);
    for (int k = 0; k < 3; k++) z->bias[k] = bias[k];
}

bool zupt_step(zupt_t *z, const double g[3], const double a[3], bool wheels_still, double dt) {
    if (dt <= 0 || dt > 0.5) dt = 0.0;                     // first call or a stall: don't count it
    bool steady = true, calm = true;
    if (!z->primed) {
        for (int k = 0; k < 3; k++) z->acc_lp[k] = a[k];
        z->primed = true;
    }
    double ka = dt / ZUPT_ACCEL_LP_S;
    if (ka > 1) ka = 1;
    for (int k = 0; k < 3; k++) {
        z->acc_lp[k] += ka * (a[k] - z->acc_lp[k]);
        if (fabs(a[k] - z->acc_lp[k]) > ZUPT_ACCEL_DEV) steady = false;
        if (fabs(g[k] - z->bias[k]) > ZUPT_MAX_DPS * M_PI / 180.0) calm = false;
    }
    z->still_s = (wheels_still && steady && calm) ? z->still_s + dt : 0.0;
    z->active = z->still_s >= ZUPT_SETTLE_S;
    if (z->active) {
        double kb = dt / ZUPT_TAU_S;
        if (kb > 1) kb = 1;
        for (int k = 0; k < 3; k++) z->bias[k] += kb * (g[k] - z->bias[k]);
    }
    return z->active;
}
