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
    MPU_FIFO_EN = 0x23,
    MPU_ACCEL_XOUT_H = 0x3b,
    MPU_USER_CTRL = 0x6a,
    MPU_PWR_MGMT_1 = 0x6b,
    MPU_FIFO_COUNT_H = 0x72,
    MPU_FIFO_R_W = 0x74,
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

static bool fifo_reset(void) {
    return write_register(MPU_USER_CTRL, 0x00) && write_register(MPU_USER_CTRL, 0x04) && write_register(MPU_USER_CTRL, 0x40);
}

bool mpu6050_fifo_start(void) {
    i2c_set_baudrate(i2c0, 400000);
    return write_register(MPU_FIFO_EN, 0x78) && fifo_reset(); /* gyro x, y, z + acceleration at the sample rate (200 Hz) */
}

int mpu6050_read_fifo(float gyro[MPU6050_FIFO_MAX][3], float acc[MPU6050_FIFO_MAX][3]) {
    enum { SAMPLE = 12 }; /* acceleration, then gyro */
    uint8_t count[2], data[MPU6050_FIFO_MAX * SAMPLE];
    if (!read_registers(address, MPU_FIFO_COUNT_H, count, sizeof(count))) return -1;
    const int n = (count[0] * 256 + count[1]) / SAMPLE; /* a sample being written now is left for the next call */
    if (n > MPU6050_FIFO_MAX) return fifo_reset() ? -2 : -1;
    if (n == 0) return 0;
    if (!read_registers(address, MPU_FIFO_R_W, data, (size_t)(n * SAMPLE))) { fifo_reset(); return -1; }
    for (int k = 0; k < n; ++k) {
        for (int axis = 0; axis < 3; ++axis) {
            acc[k][axis] = signed_word(&data[SAMPLE * k + 2 * axis]) / 8192.0f;
            gyro[k][axis] = signed_word(&data[SAMPLE * k + 6 + 2 * axis]) * (0.0174532925f / 65.5f);
        }
    }
    return n;
}
