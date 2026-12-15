#include "mpu6050.h"

#include <stdint.h>

#include "hardware/i2c.h"
#include "pico/stdlib.h"

/* TDK InvenSense register map RM-MPU-6000A-00, rev 4.2. */
enum {
    MPU_SDA_PIN = 40,
    MPU_SCL_PIN = 41,
    MPU_TIMEOUT_US = 2000,
    MPU_SAMPLE_RATE_DIV = 0x19,
    MPU_CONFIG = 0x1a,
    MPU_GYRO_CONFIG = 0x1b,
    MPU_ACCEL_CONFIG = 0x1c,
    MPU_ACCEL_XOUT_H = 0x3b,
    MPU_PWR_MGMT_1 = 0x6b,
    MPU_WHO_AM_I = 0x75,
    MPU_DEVICE_ID = 0x68,
};
static uint8_t address;

static bool read_registers(uint8_t device, uint8_t reg, uint8_t *data, size_t len) {
    return i2c_write_timeout_us(i2c0, device, &reg, 1, true, MPU_TIMEOUT_US) == 1
        && i2c_read_timeout_us(i2c0, device, data, len, false, MPU_TIMEOUT_US) == (int)len;
}

static bool write_register(uint8_t reg, uint8_t value) {
    const uint8_t packet[] = {reg, value};
    return i2c_write_timeout_us(i2c0, address, packet, sizeof(packet), false, MPU_TIMEOUT_US) == (int)sizeof(packet);
}

bool mpu6050_init(void) {
    i2c_init(i2c0, 100000);
    gpio_set_function(MPU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(MPU_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(MPU_SDA_PIN);
    gpio_pull_up(MPU_SCL_PIN);
    sleep_ms(100);

    uint8_t id;
    address = 0x68;
    if (!read_registers(address, MPU_WHO_AM_I, &id, 1) || id != MPU_DEVICE_ID) {
        address = 0x69;
        if (!read_registers(address, MPU_WHO_AM_I, &id, 1) || id != MPU_DEVICE_ID) return false;
    }
    if (!write_register(MPU_PWR_MGMT_1, 0x01)) return false; /* Wake, gyro X PLL. */
    sleep_ms(100);
    return write_register(MPU_CONFIG, 0x03)                  /* DLPF on, gyro 1 kHz. */
        && write_register(MPU_SAMPLE_RATE_DIV, 4)           /* 1 kHz / (1 + 4). */
        && write_register(MPU_GYRO_CONFIG, 0x08)             /* +/-500 deg/s. */
        && write_register(MPU_ACCEL_CONFIG, 0x08);           /* +/-4 g. */
}

static int32_t signed_word(const uint8_t *data) {
    const int32_t word = (int32_t)data[0] * 256 + data[1];
    return word < 32768 ? word : word - 65536;
}

bool mpu6050_read(float gyro[3], float acc[3]) {
    uint8_t data[14]; /* Acceleration, temperature, then gyro. */
    if (!read_registers(address, MPU_ACCEL_XOUT_H, data, sizeof(data))) return false;
    for (int axis = 0; axis < 3; ++axis) {
        acc[axis] = signed_word(&data[2 * axis]) / 8192.0f;
        gyro[axis] = signed_word(&data[8 + 2 * axis]) * (0.0174532925f / 65.5f);
    }
    return true;
}
