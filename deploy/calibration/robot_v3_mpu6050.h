#pragma once

/* Robot v3, external MPU6050. Level calibration 20261224_111931 (board build 20261223_175702).
 * Written by deploy/calibration/imu_level.py; earlier values are in robot_v3_mpu6050_history.json.
 * Body axes: +X forward, +Y left, +Z up. Applies to gyro and accelerometer. */
static const float MPU6050_SENSOR_TO_BODY[3][3] = {
    {-0.999676f, -0.000272f, -0.025462f},
    { 0.000272f,  0.999772f, -0.021356f},
    { 0.025462f, -0.021356f, -0.999448f},
};
