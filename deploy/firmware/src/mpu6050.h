#pragma once

#include <stdbool.h>

bool mpu6050_init(void);
/* Sensor-frame gyro [rad/s] and acceleration [g]. */
bool mpu6050_read(float gyro[3], float acc[3]);

/* 200 Hz samples from the sensor's FIFO (build option IMU_FIFO, 2026-12-22): one sample per 20 ms period aliases the walking
 * vibration, which turned the simulated robot 33 deg off course in 120 s (11 deg with every sample integrated). I2C at 400 kHz. */
#define MPU6050_FIFO_MAX 8
bool mpu6050_fifo_start(void);
/* All samples since the last call, oldest first. Returns their number (0 = none yet), -1 = I2C error, -2 = too many were waiting
 * (first call, after a blocking command): the FIFO was emptied, use mpu6050_read for this period. */
int mpu6050_read_fifo(float gyro[MPU6050_FIFO_MAX][3], float acc[MPU6050_FIFO_MAX][3]);
