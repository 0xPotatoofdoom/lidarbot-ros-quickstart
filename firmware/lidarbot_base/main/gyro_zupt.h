// Gyro bias re-learned whenever the robot is parked (zero-velocity update). Pure logic, no hardware
// calls, so it can be tested on the host: test/test_gyro_zupt.c.
//
// Why: the bias is first measured in the 2 s after power-on. Moved or bumped then (seen 2026-12-22:
// switched on by hand), it kept a 4 deg/s error, the yaw ran away at 4 deg/s and slam_toolbox drew
// the walls as a star. Now, once the wheels have been still for ZUPT_SETTLE_S with the accelerometer
// steady and every gyro axis under ZUPT_MAX_DPS (being carried or turned by hand fails one of these),
// the bias follows the gyro with time constant ZUPT_TAU_S, and the caller holds the yaw.
#pragma once
#include <stdbool.h>

#define ZUPT_SETTLE_S 1.0       // wheels still this long before learning
#define ZUPT_TAU_S 2.0          // bias time constant while parked
#define ZUPT_MAX_DPS 8.0        // any axis off its bias by more: something is turning it
#define ZUPT_ACCEL_DEV 0.3      // m/s^2: accelerometer within this of its 0.5 s average on every axis
#define ZUPT_ACCEL_LP_S 0.5

typedef struct {
    double bias[3];             // rad/s
    double acc_lp[3];
    double still_s;
    bool primed;
    bool active;                // parked: learning, and the yaw should hold
} zupt_t;

void zupt_init(zupt_t *z, const double bias[3]);
// g: gyro (rad/s, bias NOT removed), a: accel (m/s^2), wheels_still from the encoders, dt in s.
// Returns z->active.
bool zupt_step(zupt_t *z, const double g[3], const double a[3], bool wheels_still, double dt);
