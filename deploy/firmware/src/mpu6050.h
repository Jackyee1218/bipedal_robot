#pragma once

#include <stdbool.h>

bool mpu6050_init(void);
/* Sensor-frame gyro [rad/s] and acceleration [g]. */
bool mpu6050_read(float gyro[3], float acc[3]);
