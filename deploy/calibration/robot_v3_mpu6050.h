#pragma once

/* Robot v3, external MPU6050 measured on 2026-12-15.
 * Body axes: +X forward, +Y left, +Z up. Applies to gyro and accelerometer. */
static const float MPU6050_SENSOR_TO_BODY[3][3] = {
    {-1.0f,  0.0f,  0.0f},
    { 0.0f,  1.0f,  0.0f},
    { 0.0f,  0.0f, -1.0f},
};
