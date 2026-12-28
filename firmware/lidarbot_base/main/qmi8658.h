// QMI8658 6-axis IMU, converted to the robot's ROS frame (x forward, y left, z up) and SI units,
// with a complementary filter for orientation (roll/pitch from gravity, yaw from the gyro).
#pragma once
#include <stdbool.h>
#include "driver/i2c_master.h"

typedef struct {
    double accel[3];   // m/s^2
    double gyro[3];    // rad/s, bias removed
    double q[4];       // orientation quaternion x, y, z, w
    double temp_c;
    bool parked;       // wheels still and IMU steady: bias being re-learned, yaw held (gyro_zupt.h)
    double bias_z;     // rad/s, the yaw-rate bias in use
} imu_state_t;

bool qmi8658_init(i2c_master_bus_handle_t bus);
// Averages the gyro for `ms` milliseconds; the robot must be still.
bool qmi8658_calibrate(int ms);
// Reads one sample and advances the filter by dt seconds. wheels_still: the encoders say the robot
// isn't driving (lets the gyro bias be re-learned; see gyro_zupt.h).
bool qmi8658_update(double dt, bool wheels_still, imu_state_t *out);
