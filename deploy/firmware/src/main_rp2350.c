/* robot v2 on-board runtime for the MANGO X4 (RP2350): 50 Hz closed loop
 *   read 10 servos + IMU -> attitude -> controller (fixed stance / student policy) -> sync-write goal positions.
 *
 * Hardware access follows the teammate's validated firmware (references/mango_x4_handoff_20261117,
 * mango_feetech/scan_readonly.c, right_leg_motion.h, stance_setup/imu_reference.h): FEETECH bus on UART1 GPIO8/9 at
 * 1 Mbps half duplex (the receiver sees our own echo), BMI270 on SPI0 (MISO20, CS21, SCK22, MOSI23; TFT CS33 held high),
 * USB CDC console. Everything robot-specific comes from the generated robot_config.h.
 *
 * USB commands (one per line):
 *   PING | STATUS | TELEM 0|1 | INIT | WALK <vx> <freq> [clearance] [ZERO_HEADING] | SET <vx> <freq> | STAND | STOP
 *   LOG (torque off: the last run, recorded on board; deploy/host/pull_log.py)
 *   HEAD <deg> | TURN <deg> (WALK only, models trained to turn: new direction from the WALK start / from now, left positive)
 *   BENCH (policy self-test + timing, OFF only) | BUSTEST <rounds> (read timing, OFF only) | IMUCAL (gyro bias, OFF / STAND)
 *   SCAN [max_id] (read-only bus scan of IDs 0..max_id, default 253, OFF only)
 *   ALIGN (redo the turn alignment, OFF only)
 *   PLAY <rate> [loops] (slow open-loop preview of the simulated gait, STAND only)
 *   VSTOP <volts> (voltage stop threshold 5.5..7.0 V, default 6.5, OFF only, not saved)
 *   JOG <joint_name> <delta_deg> [speed_deg_s] (one servo, +-15 deg, <= 20 deg/s, out-hold-back-hold, OFF only)
 *   REGDUMP <id> | STEP <joint> <delta_deg> [hold_ms] [start_deg] | SWEEP <joint> <amp_deg> <f0> <f1> <dur_s> [start_deg]
 *     (actuator bench, one servo, OFF only; deploy/actuator_bench)
 * Torque is switched off on STOP, any fault and USB disconnect: the robot is then NOT held.
 * User keys (BUTTON_WALK_FREQ > 0): tap either key to prepare, start a countdown, stand, or release torque.
 * The stand-alone walk uses BUTTON_WALK_VX / BUTTON_WALK_FREQ and the BUTTON_VSTOP voltage threshold. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/structs/pads_bank0.h"
#include "hardware/uart.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#include "attitude.h"
#ifdef USE_MPU6050
#include "mpu6050.h"
#define IMU_CHIP_NAME "MPU6050"
#else
#include "hardware/spi.h"
#include "bmi270.h"
#define IMU_CHIP_NAME "BMI270"
#endif
#include "controller.h"
#include "feetech.h"
#include "joints.h"
#include "policy.h"
#include "robot_config.h"
#include "runlog.h"
#ifdef XBOX_BLE_RUNTIME
#include "xbox_ble_rp2350.h"
#ifndef HEADING_ERROR_CLIP
#error Xbox BLE walking requires an export trained for heading commands (g2t2).
#endif
static xbox_control xbox;
static xbox_start_key start_key;
static bool xbox_owned;
#endif

#ifdef MPU6050_CALIBRATION_HEADER
#include MPU6050_CALIBRATION_HEADER
#define ACTIVE_IMU_SENSOR_TO_BODY MPU6050_SENSOR_TO_BODY
#else
#define ACTIVE_IMU_SENSOR_TO_BODY IMU_SENSOR_TO_BODY
#endif

#define FW_VERSION "BIPED_V2_RUNTIME 0.2" /* 0.2 (2026-11-25): PLT per-servo telemetry in PLAY, build id in MODEL */
#ifndef FW_BUILD_ID
#define FW_BUILD_ID "unknown" /* build_firmware.sh passes the firmware_build/<timestamp> folder name */
#endif
/* gait playback for PLAY (deploy/export/make_playback.py), optional per export */
#if defined(__has_include)
#if __has_include("playback.h")
#include "playback.h"
#define HAVE_PLAYBACK 1
#endif
#endif
#ifdef HAVE_PLAYBACK
#define HAVE_PLAYBACK_FLAG 1
#else
#define HAVE_PLAYBACK_FLAG 0
#endif
#define BUS uart1
#define PERIOD_US 20000u
#define READ_TIMEOUT_US 3000u
#define SYNC_READ_TIMEOUT_US 6000u
#define OVERRUN_TICKS 5
#define IMU_CS 21
#ifndef BUTTON_WALK_VX
#define BUTTON_WALK_VX 0.0f
#endif
#ifndef BUTTON_WALK_FREQ
#define BUTTON_WALK_FREQ 0.0f
#endif
#ifndef BUTTON_COUNTDOWN_S
#define BUTTON_COUNTDOWN_S 3.0f
#endif
#ifndef BUTTON_VSTOP
#define BUTTON_VSTOP 5.5f
#endif

/* ------------------------------------------------------------------ servo bus */
static uint8_t rxbuf[512];

static void bus_flush(void) {
    while (uart_is_readable(BUS)) (void)uart_getc(BUS);
    uart_get_hw(BUS)->rsr = 0;
}

static void bus_send(const uint8_t *tx, size_t n) {
    bus_flush();
    uart_write_blocking(BUS, tx, n);
    uart_tx_wait_blocking(BUS);
}

/* collect bytes until `want` bytes after the echo arrived or the timeout expires; returns bytes received */
static size_t bus_collect(size_t want, uint32_t timeout_us, bool *uart_err) {
    size_t used = 0;
    const uint64_t until = time_us_64() + timeout_us;
    *uart_err = false;
    while (time_us_64() < until && used < want && used < sizeof(rxbuf)) {
        if (uart_is_readable(BUS)) {
            const uint32_t v = uart_get_hw(BUS)->dr;
            if ((v >> 8) & 15) *uart_err = true;
            rxbuf[used++] = (uint8_t)v;
        }
    }
    return used;
}

static bool read_reg(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out) {
    uint8_t tx[8], err;
    const size_t tl = ft_build_read(tx, id, addr, len);
    bus_send(tx, tl);
    bool uerr;
    const size_t used = bus_collect(tl + 6 + len, READ_TIMEOUT_US, &uerr);
    return !uerr && ft_parse_status(rxbuf, used, tx, tl, id, len, out, &err) == 1 && err == 0;
}

static bool write_verify(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n) {
    uint8_t tx[16], back[4];
    const size_t tl = ft_build_write(tx, id, addr, data, n);
    for (int attempt = 0; attempt < 3; ++attempt) {
        bus_send(tx, tl);
        sleep_us(1500); /* the status reply of the write, discarded by the next flush */
        if (read_reg(id, addr, n, back) && !memcmp(back, data, n)) return true;
    }
    return false;
}

static const uint8_t *ids(void) { return SERVO_ID; }

static bool use_sync_read;
static ft_feedback fb[NUM_JOINTS];
static unsigned bus_fail_total;

static bool read_feedback_seq(void) {
    bool ok = true;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint8_t d[FT_FEEDBACK_LEN];
        if (read_reg(SERVO_ID[j], FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d)) ft_decode_feedback(d, &fb[j]);
        else ok = false;
    }
    return ok;
}

static bool read_feedback_sync(void) {
    uint8_t tx[32], d[FT_FEEDBACK_LEN], err;
    const size_t tl = ft_build_sync_read(tx, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, ids(), NUM_JOINTS);
    bus_send(tx, tl);
    bool uerr;
    const size_t used = bus_collect(tl + (size_t)NUM_JOINTS * (6 + FT_FEEDBACK_LEN), SYNC_READ_TIMEOUT_US, &uerr);
    if (uerr) return false;
    bool ok = true;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (ft_parse_status(rxbuf, used, tx, tl, SERVO_ID[j], FT_FEEDBACK_LEN, d, &err) == 1 && err == 0)
            ft_decode_feedback(d, &fb[j]);
        else ok = false;
    }
    return ok;
}

static bool read_feedback(void) {
    const bool ok = use_sync_read ? read_feedback_sync() : read_feedback_seq();
    if (!ok) ++bus_fail_total;
    return ok;
}

static void write_goals(const int32_t *goals) {
    uint8_t tx[64];
    const size_t n = ft_build_goal_sync(tx, ids(), goals, NUM_JOINTS);
    bus_send(tx, n); /* broadcast: no reply */
}

static bool torque_all(uint8_t on) {
    bool all = true;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const bool ok = write_verify(SERVO_ID[j], FT_REG_TORQUE, &on, 1);
        if (!ok) printf("TORQUE %s id=%u UNCONFIRMED\n", on ? "ON" : "OFF", SERVO_ID[j]);
        all &= ok;
    }
    return all;
}

/* identity 10/31, own ID, position mode, torque off */
static bool precheck(void) {
    bool ok = true;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint8_t ident[3], mode, torque;
        const uint8_t id = SERVO_ID[j];
        if (!read_reg(id, FT_REG_MODEL_L, 3, ident) || ident[0] != 10 || ident[1] != 31 || ident[2] != id ||
            !read_reg(id, FT_REG_MODE, 1, &mode) || mode != 4 || !read_reg(id, FT_REG_TORQUE, 1, &torque) || torque) {
            printf("ERROR PRECHECK id=%u (%s)\n", id, JOINT_NAMES[j]);
            ok = false;
        }
    }
    return ok;
}

/* ------------------------------------------------------------------ IMU */
static bool imu_ready;

#ifdef USE_MPU6050
#ifdef IMU_FIFO
static bool imu_init(void) { return mpu6050_init() && mpu6050_fifo_start(); }
#else
static bool imu_init(void) { return mpu6050_init(); }
#endif
static bool imu_read_sensor(float gyro[3], float acc[3]) { return mpu6050_read(gyro, acc); }
#else
static struct bmi2_dev imu;

static BMI2_INTF_RETURN_TYPE spi_read_cb(uint8_t reg, uint8_t *data, uint32_t len, void *ctx) {
    (void)ctx;
    gpio_put(IMU_CS, 0);
    busy_wait_us_32(1);
    const int a = spi_write_blocking(spi0, &reg, 1);
    const int b = spi_read_blocking(spi0, 0, data, len);
    busy_wait_us_32(1);
    gpio_put(IMU_CS, 1);
    return a == 1 && b == (int)len ? BMI2_INTF_RET_SUCCESS : -1;
}

static BMI2_INTF_RETURN_TYPE spi_write_cb(uint8_t reg, const uint8_t *data, uint32_t len, void *ctx) {
    (void)ctx;
    gpio_put(IMU_CS, 0);
    busy_wait_us_32(1);
    const int a = spi_write_blocking(spi0, &reg, 1);
    const int b = spi_write_blocking(spi0, data, len);
    busy_wait_us_32(1);
    gpio_put(IMU_CS, 1);
    return a == 1 && b == (int)len ? BMI2_INTF_RET_SUCCESS : -1;
}

static void delay_cb(uint32_t us, void *ctx) { (void)ctx; sleep_us(us); }

static bool imu_init(void) {
    gpio_init(IMU_CS); gpio_put(IMU_CS, 1); gpio_set_dir(IMU_CS, GPIO_OUT);
    gpio_init(33); gpio_put(33, 1); gpio_set_dir(33, GPIO_OUT); /* TFT chip select shares SPI0 */
    spi_init(spi0, 1000000);
    spi_set_format(spi0, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(20, GPIO_FUNC_SPI); gpio_set_function(22, GPIO_FUNC_SPI); gpio_set_function(23, GPIO_FUNC_SPI);
    sleep_ms(10);
    memset(&imu, 0, sizeof(imu));
    imu.intf = BMI2_SPI_INTF; imu.read = spi_read_cb; imu.write = spi_write_cb; imu.delay_us = delay_cb;
    imu.read_write_len = 32;
    if (bmi270_init(&imu) != BMI2_OK || imu.chip_id != BMI270_CHIP_ID) return false;
    if (bmi2_set_adv_power_save(BMI2_DISABLE, &imu) != BMI2_OK) return false;
    struct bmi2_sens_config cfg[2] = {{0}};
    cfg[0].type = BMI2_ACCEL; cfg[1].type = BMI2_GYRO;
    if (bmi270_get_sensor_config(cfg, 2, &imu) != BMI2_OK) return false;
    cfg[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ; cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
    cfg[0].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4; cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
    cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_200HZ; cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_500;
    cfg[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE; cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
    cfg[1].cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
    if (bmi270_set_sensor_config(cfg, 2, &imu) != BMI2_OK) return false;
    const uint8_t sensors[] = {BMI2_ACCEL, BMI2_GYRO};
    if (bmi270_sensor_enable(sensors, 2, &imu) != BMI2_OK) return false;
    sleep_ms(100);
    return true;
}

static bool imu_read_sensor(float gyro[3], float acc[3]) {
    struct bmi2_sens_data d = {0};
    if (bmi2_get_sensor_data(&d, &imu) != BMI2_OK) return false;
    const float gs[3] = {d.gyr.x / 65.536f * 0.0174532925f, d.gyr.y / 65.536f * 0.0174532925f,
                         d.gyr.z / 65.536f * 0.0174532925f};
    const float as[3] = {d.acc.x / 8192.0f, d.acc.y / 8192.0f, d.acc.z / 8192.0f};
    memcpy(gyro, gs, sizeof(gs));
    memcpy(acc, as, sizeof(as));
    return true;
}
#endif

/* body-frame gyro [rad/s] and accelerometer [g] */
static void imu_to_body(const float gs[3], const float as[3], float gyro[3], float acc[3]) {
    for (int i = 0; i < 3; ++i) {
        const float *row = ACTIVE_IMU_SENSOR_TO_BODY[i];
        gyro[i] = row[0] * gs[0] + row[1] * gs[1] + row[2] * gs[2];
        acc[i] = row[0] * as[0] + row[1] * as[1] + row[2] * as[2];
    }
}

static bool imu_read(float gyro[3], float acc[3]) {
    float gs[3], as[3];
    if (!imu_ready || !imu_read_sensor(gs, as)) return false;
    imu_to_body(gs, as, gyro, acc);
    return true;
}

/* ------------------------------------------------------------------ state */
static controller ctl;
static joint_map jmap;
static attitude att;
static bool torque_on, telemetry, have_prev_q;
static float prev_q[NUM_JOINTS];
static float last_gyro[3], last_acc[3];
static uint32_t loop_us, bus_us, ctl_us;
static int overrun_count;
#ifdef IMU_FIFO
static uint32_t imu_us, imu_samples, imu_periods, imu_fifo_resets; /* STATUS: about 4 samples per period */
#endif

static void gyro_calibrate(float seconds) {
    float sum[3] = {0}, g[3], a[3];
    int n = 0;
    const uint64_t end = time_us_64() + (uint64_t)(seconds * 1e6f);
    while (time_us_64() < end) {
        if (imu_read(g, a)) { for (int i = 0; i < 3; ++i) sum[i] += g[i]; ++n; }
        sleep_ms(5);
    }
    if (n > 10) for (int i = 0; i < 3; ++i) att.bias[i] = sum[i] / n;
    printf("IMUCAL samples=%d bias_rad_s=%.5f %.5f %.5f (robot must be still)\n", n, att.bias[0], att.bias[1], att.bias[2]);
}

/* one period of IMU data into the attitude filter; gyro / acc = the newest sample */
static bool imu_update(float gyro[3], float acc[3], float dt) {
#ifdef IMU_FIFO
    static float waiting;
    float gs[MPU6050_FIFO_MAX][3], as[MPU6050_FIFO_MAX][3];
    const uint64_t t0 = time_us_64();
    const int n = imu_ready ? mpu6050_read_fifo(gs, as) : -1;
    imu_us = (uint32_t)(time_us_64() - t0);
    if (n >= 0) {
        imu_samples += (uint32_t)n;
        ++imu_periods;
        waiting += dt;
        memcpy(gyro, last_gyro, 3 * sizeof(float));
        memcpy(acc, last_acc, 3 * sizeof(float));
        for (int k = 0; k < n; ++k) {
            imu_to_body(gs[k], as[k], gyro, acc);
            attitude_update(&att, gyro, acc, waiting / (float)n);
        }
        if (n > 0) waiting = 0.0f;
        return true;
    }
    ++imu_fifo_resets;
    waiting = 0.0f;
    if (n == -1) return false;
#endif
    if (!imu_read(gyro, acc)) return false;
    attitude_update(&att, gyro, acc, dt);
    return true;
}

static void sense(ctl_sensors *s, float dt) {
    memset(s, 0, sizeof(*s));
    const uint64_t t0 = time_us_64();
    const bool bus_ok = read_feedback();
    bus_us = (uint32_t)(time_us_64() - t0);
    float gyro[3], acc[3];
    const bool imu_ok = imu_update(gyro, acc, dt);
    if (imu_ok) {
        memcpy(last_gyro, gyro, sizeof(gyro));
        memcpy(last_acc, acc, sizeof(acc));
    }
    s->ok = bus_ok && imu_ok && jmap.aligned;
    for (int i = 0; i < 3; ++i) s->ang_vel[i] = last_gyro[i] - att.bias[i];
    attitude_gravity(&att, s->gravity);
    s->heading = attitude_heading(&att);
    s->v_min = 99.0f;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        s->q[j] = joints_count_to_rad(&jmap, j, fb[j].position);
        s->qd[j] = (have_prev_q && dt > 0.0f) ? (s->q[j] - prev_q[j]) / dt : 0.0f; /* JOINT_VEL_SOURCE 0 */
        s->v_min = fminf(s->v_min, fb[j].voltage_raw * 0.1f);
        if (fb[j].temp_c > s->temp_max) s->temp_max = fb[j].temp_c;
        s->status_or |= fb[j].status;
    }
    if (bus_ok) { memcpy(prev_q, s->q, sizeof(prev_q)); have_prev_q = true; }
}

static void apply(const ctl_output *o, const ctl_sensors *s) {
    if (o->torque) {
        int32_t goals[NUM_JOINTS];
        for (int j = 0; j < NUM_JOINTS; ++j) goals[j] = joints_rad_to_count(&jmap, j, o->target[j]);
        write_goals(goals);
        if (!torque_on) {
            torque_on = true; /* set first: a partial enable must still be switched off */
            if (!torque_all(1)) {
                ctl_host_fault(&ctl, FAULT_SERVO_STATUS);
                puts("ERROR TORQUE_ON_VERIFY");
            } else puts("TORQUE ON");
        }
    } else if (torque_on) {
        const bool off = torque_all(0);
        torque_on = !off;
        printf("TORQUE OFF %s state=%s fault=%s joint=%d\n", off ? "TORQUE_OFF_VERIFIED" : "UNCONFIRMED",
               ctl_state_name(ctl.state), ctl_fault_name(ctl.fault), ctl.fault_joint);
    }
    (void)s;
}

static void print_status(const ctl_sensors *s) {
    printf("STATUS %s state=%s fault=%s joint=%d torque=%d calib_verified=%d imu=%d sync_read=%d aligned=%d "
           "loop_us=%lu bus_us=%lu ctl_us=%lu bus_fail=%u vmin=%.1f tmax=%d policy=%s imu_chip=%s "
           "walk_start_deg_s=%.1f walk_start_ticks=%lu walk_rate_ramp_ticks=%lu walk_target_deg_s=%.1f "
           "vstop=%.2f keys=%d key_vx=%.3f key_freq=%.2f key_delay=%.1f key_vstop=%.2f\n",
           FW_VERSION, ctl_state_name(ctl.state), ctl_fault_name(ctl.fault), ctl.fault_joint, torque_on, CALIB_VERIFIED,
           imu_ready, use_sync_read, jmap.aligned, (unsigned long)loop_us, (unsigned long)bus_us, (unsigned long)ctl_us,
           bus_fail_total, s->v_min, s->temp_max, policy_kind(), IMU_CHIP_NAME, ctl.p.walk_start_deg_s,
           (unsigned long)ctl.p.walk_start_ticks, (unsigned long)ctl.p.walk_rate_ramp_ticks, ctl.p.walk_target_deg_s,
           ctl.p.v_min_stop, (float)BUTTON_WALK_FREQ > 0.0f, (float)BUTTON_WALK_VX, (float)BUTTON_WALK_FREQ,
           (float)BUTTON_COUNTDOWN_S, (float)BUTTON_VSTOP);
    printf("POSE");
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %s=%d/%.1fdeg", JOINT_NAMES[j], (int)fb[j].position, s->q[j] * 57.2958f);
    printf("\nMODEL %s vx=0..%.3f freq=%.2f..%.2f clearance<=%.3f build=%s playback=%d\n", POLICY_NAME, ctl.p.cmd_vx_max,
           ctl.p.freq_min, ctl.p.freq_max, CLEARANCE_MAX, FW_BUILD_ID, HAVE_PLAYBACK_FLAG);
    printf("IMU gravity=%.3f %.3f %.3f heading_deg=%.1f\n", s->gravity[0], s->gravity[1], s->gravity[2],
           s->heading * 57.2958f);
#ifdef XBOX_BLE_RUNTIME
    const xbox_sample pad = xbox_ble_snapshot(false);
    printf("XBOX ready=%d pairing=%d connected=%d input=%d owner=%d vx=%.3f freq=%.2f armed=%d countdown=%d link_ms=%u\n",
           pad.radio_ready, pad.pairing, pad.connected, xbox_input_live(&pad, to_ms_since_boot(get_absolute_time())),
           xbox_owned, (float)XBOX_WALK_VX, (float)XBOX_WALK_FREQ, xbox.armed, xbox.countdown,
           (unsigned)pad.link_timeout_ms);
#endif
#ifdef IMU_FIFO
    printf("IMUFIFO samples_per_period=%.2f read_us=%lu resets=%lu\n",
           imu_periods ? (double)imu_samples / imu_periods : 0.0, (unsigned long)imu_us, (unsigned long)imu_fifo_resets);
    imu_samples = imu_periods = 0;
#endif
}

static void telemetry_line(const ctl_sensors *s, const ctl_output *o) {
    printf("T %lu %d %lu %lu %lu", (unsigned long)(time_us_64() / 1000), ctl.state, (unsigned long)loop_us,
           (unsigned long)bus_us, (unsigned long)ctl_us);
    for (int i = 0; i < 3; ++i) printf(" %.4f", s->ang_vel[i]);
    for (int i = 0; i < 3; ++i) printf(" %.4f", s->gravity[i]);
    printf(" %.4f %.3f", s->heading, ctl.phase);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %.4f", s->q[j]);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %.4f", o->target[j]);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %ld", (long)fb[j].speed_raw);
    printf(" %.1f %d", s->v_min, s->temp_max);
    /* 2026-11-23: per-servo load (60-61) and current (69-70) registers, raw (units not verified) */
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %ld", (long)fb[j].load_raw);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %ld", (long)fb[j].current_raw);
    /* 2026-11-25 (0.2): per-servo voltage (0.1 V) and temperature, appended so older columns keep their index */
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %u", fb[j].voltage_raw);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %u", fb[j].temp_c);
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (o->policy_ran) printf(" %.4f", o->raw_target[j]);
        else fputs(" nan", stdout);
    }
    printf("\n");
}

static runlog rlog;

/* every second control period while the torque is on, plus the period in which it is switched off (state / fault) */
static void runlog_step(const ctl_sensors *s, const ctl_output *o) {
    static bool was_on;
    static uint32_t tick;
    const bool on = o->torque;
    if (on && !was_on) { runlog_clear(&rlog); tick = 0; }
    if ((on && tick++ % 2u == 0u) || (!on && was_on)) {
        runlog_entry *e = runlog_push(&rlog);
        e->t_ms = (uint32_t)(time_us_64() / 1000u);
        e->state = (uint8_t)ctl.state;
        e->fault = (uint8_t)ctl.fault;
        e->volt_raw = (uint8_t)fminf(s->v_min * 10.0f + 0.5f, 255.0f);
        e->temp_c = (uint8_t)s->temp_max;
        for (int i = 0; i < 3; ++i) { e->gravity[i] = runlog_i16(s->gravity[i], 1e4f); e->gyro[i] = runlog_i16(s->ang_vel[i], 1e3f); }
        e->heading = runlog_i16(s->heading, 1e4f);
        e->target_heading = runlog_i16(ctl.target_heading, 1e4f);
        e->phase = runlog_i16(ctl.phase, 1e4f);
        e->cmd_vx = runlog_i16(ctl.state == ST_WALK ? ctl.vx_now : 0.0f, 1e4f);
        for (int j = 0; j < NUM_JOINTS; ++j) {
            e->q[j] = runlog_i16(s->q[j], 1e4f);
            e->target[j] = runlog_i16(ctl.last_target[j], 1e4f);
        }
    }
    was_on = on;
}

/* LOG: integers in the units of runlog_entry; deploy/host/pull_log.py turns them into a csv */
static void runlog_dump(void) {
    printf("LOG BEGIN n=%lu joints=%d model=%s build=%s\n", (unsigned long)rlog.count, NUM_JOINTS, POLICY_NAME, FW_BUILD_ID);
    for (uint32_t i = 0; i < rlog.count; ++i) {
        const runlog_entry *e = runlog_get(&rlog, i);
        printf("L %lu %u %u %u %u", (unsigned long)e->t_ms, e->state, e->fault, e->volt_raw, e->temp_c);
        for (int k = 0; k < 3; ++k) printf(" %d", e->gravity[k]);
        for (int k = 0; k < 3; ++k) printf(" %d", e->gyro[k]);
        printf(" %d %d %d %d", e->heading, e->target_heading, e->phase, e->cmd_vx);
        for (int j = 0; j < NUM_JOINTS; ++j) printf(" %d", e->q[j]);
        for (int j = 0; j < NUM_JOINTS; ++j) printf(" %d", e->target[j]);
        printf("\n");
    }
    puts("LOG END");
}

static void bench(void) {
    float a[POLICY_ACT_DIM];
    uint32_t worst = 0, total = 0;
    const int n = 20;
    bool ok = true;
    for (int k = 0; k < n; ++k) {
        const uint64_t t0 = time_us_64();
        ok &= policy_forward(policy_test_obs(), a);
        const uint32_t us = (uint32_t)(time_us_64() - t0);
        total += us;
        if (us > worst) worst = us;
    }
    float err = 0.0f;
    for (int j = 0; j < POLICY_ACT_DIM; ++j) err = fmaxf(err, fabsf(a[j] - policy_test_act()[j]));
    printf("BENCH policy=%s ok=%d max_abs_err=%.3g mean_us=%lu max_us=%lu %s\n", policy_kind(), ok, err,
           (unsigned long)(total / n), (unsigned long)worst, ok && err < POLICY_REF_TOL ? "PASS" : "FAIL");
}

static void bustest(int rounds) {
    for (int mode = 0; mode < 2; ++mode) {
        uint32_t worst = 0, total = 0;
        int fails = 0;
        for (int k = 0; k < rounds; ++k) {
            const uint64_t t0 = time_us_64();
            if (!(mode ? read_feedback_sync() : read_feedback_seq())) ++fails;
            const uint32_t us = (uint32_t)(time_us_64() - t0);
            total += us;
            if (us > worst) worst = us;
            sleep_ms(2);
        }
        printf("BUSTEST mode=%s rounds=%d fails=%d mean_us=%lu max_us=%lu\n", mode ? "sync_read" : "sequential", rounds,
               fails, (unsigned long)(total / rounds), (unsigned long)worst);
    }
}

/* Single-joint bench move (2026-11-23): torque on ONE servo only, goal ramps current -> current + delta -> back.
 * Safety: OFF state only, calibration aligned, |delta| <= 15 deg, speed <= 20 deg/s, the target inside the joint
 * limits, goal set to the present position before torque-on, any byte from the host aborts with torque off.
 * Prints "JOG t_ms goal_count pos_count speed_raw load_raw volt_raw" at 100 Hz for tracking / latency analysis. */
#define JOG_MAX_DEG 15.0f
#define JOG_MAX_SPEED 20.0f
static bool write_goal_one(uint8_t id, int32_t goal) {
    uint8_t tx[16], d[2];
    ft_encode_signed(goal, &d[0], &d[1]);
    bus_send(tx, ft_build_write(tx, id, FT_REG_GOAL, d, 2));
    sleep_us(400); /* status reply of the write, dropped by the next flush */
    return true;
}

static void jog(const char *name, float delta_deg, float speed_deg_s) {
    int j = -1;
    for (int k = 0; k < NUM_JOINTS; ++k)
        if (!strcmp(name, JOINT_NAMES[k])) j = k;
    if (j < 0) { puts("ERROR JOG unknown joint"); return; }
    if (!jmap.aligned) { puts("ERROR JOG calibration not aligned"); return; }
    if (fabsf(delta_deg) > JOG_MAX_DEG || fabsf(delta_deg) < 0.5f) { puts("ERROR JOG |delta| must be 0.5..15 deg"); return; }
    if (speed_deg_s <= 0.0f || speed_deg_s > JOG_MAX_SPEED) { puts("ERROR JOG speed must be 0..20 deg/s"); return; }
    const uint8_t id = SERVO_ID[j];
    uint8_t d[FT_FEEDBACK_LEN], torque = 1;
    if (!read_reg(id, FT_REG_TORQUE, 1, &torque) || torque) { puts("ERROR JOG torque already on / no reply"); return; }
    if (!read_reg(id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d)) { puts("ERROR JOG feedback"); return; }
    ft_feedback f;
    ft_decode_feedback(d, &f);
    const float q0 = joints_count_to_rad(&jmap, j, f.position);
    const float q1 = q0 + delta_deg * 0.0174533f;
    if (q1 < RANGE_LOWER[j] || q1 > RANGE_UPPER[j]) {
        printf("ERROR JOG target %.1f deg outside [%.1f, %.1f]\n", q1 * 57.2958f, RANGE_LOWER[j] * 57.2958f,
               RANGE_UPPER[j] * 57.2958f);
        return;
    }
    const int32_t c0 = f.position, c1 = joints_rad_to_count(&jmap, j, q1);
    write_goal_one(id, c0);
    const uint8_t on = 1, off = 0;
    if (!write_verify(id, FT_REG_TORQUE, &on, 1)) { (void)write_verify(id, FT_REG_TORQUE, &off, 1); puts("ERROR JOG torque on"); return; }
    printf("JOG start joint=%s id=%u q0=%.2fdeg target=%.2fdeg c0=%ld c1=%ld speed=%.1fdeg/s\n", name, id, q0 * 57.2958f,
           q1 * 57.2958f, (long)c0, (long)c1, speed_deg_s);
    const float ramp_s = fabsf(delta_deg) / speed_deg_s, hold_s = 1.0f;
    const float phases[4] = {ramp_s, hold_s, ramp_s, hold_s}; /* out, hold, back, hold */
    const uint64_t t0 = time_us_64();
    bool aborted = false;
    int fails = 0;
    float t_end = 0.0f;
    for (int p = 0; p < 4 && !aborted; ++p) {
        const float tp0 = t_end;
        t_end += phases[p];
        for (;;) {
            const uint64_t tick = time_us_64();
            const float t = (float)(tick - t0) * 1e-6f;
            if (t >= t_end) break;
            if (getchar_timeout_us(0) >= 0) { aborted = true; break; }
            float a = (t - tp0) / phases[p];
            float frac = p == 0 ? a : p == 1 ? 1.0f : p == 2 ? 1.0f - a : 0.0f;
            const int32_t goal = c0 + (int32_t)lrintf((float)(c1 - c0) * frac);
            write_goal_one(id, goal);
            if (read_reg(id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d)) {
                ft_decode_feedback(d, &f);
                printf("JOG %lu %ld %ld %ld %ld %u\n", (unsigned long)((tick - t0) / 1000), (long)goal, (long)f.position,
                       (long)f.speed_raw, (long)f.load_raw, f.voltage_raw);
            } else if (++fails >= 5) { aborted = true; break; }
            sleep_until(from_us_since_boot(tick + 10000));
        }
    }
    const bool off_ok = write_verify(id, FT_REG_TORQUE, &off, 1);
    printf("JOG done %s fails=%d torque_off=%s\n", aborted ? "ABORTED" : "OK", fails, off_ok ? "VERIFIED" : "UNCONFIRMED");
}

/* ------------------------------------------------------------------ actuator bench (2026-11-24, deploy/actuator_bench)
 * REGDUMP <id>: read-only dump of registers 0..86 of one servo (E0: gains, limits, protection settings).
 * STEP <joint> <delta_deg> [hold_ms] [start_deg]: one servo, goal jumps start -> start + delta -> back (E1 step response).
 * SWEEP <joint> <amp_deg> <f0_hz> <f1_hz> <dur_s> [start_deg]: one servo, goal = start + amp * fade * sin(chirp), log-frequency
 *   chirp f0 -> f1 (E2 frequency response).
 * start_deg defaults to the stance angle (DEFAULT_POS); the servo first moves there at 20 deg/s and holds 0.5 s.
 * Both: OFF state only, calibration aligned, targets inside RANGE_LOWER/UPPER, goal = present position before
 * torque-on, any byte from the host aborts, 5 failed reads or |error| > 35 deg for 0.2 s abort; torque off at the end.
 * Output "BS t_us goal_count pos_count speed_raw load_raw current_raw volt_raw temp" per sample (as fast as the bus
 * allows for STEP, every 2 ms for SWEEP). */
#define BENCH_STEP_MAX_DEG 20.0f
#define BENCH_SWEEP_MAX_DEG 10.0f
#define BENCH_SWEEP_MAX_HZ 8.0f
#define BENCH_SWEEP_MAX_DEG_S 400.0f /* peak goal speed 2 pi amp f1 */
#define BENCH_ERR_ABORT_DEG 35.0f

static void regdump(int id) {
    if (id < 0 || id > 253) { puts("ERROR REGDUMP id 0..253"); return; }
    uint8_t r[87];
    if (!read_reg((uint8_t)id, 0, 44, r) || !read_reg((uint8_t)id, 44, 43, r + 44)) { puts("ERROR REGDUMP no reply"); return; }
    printf("REGDUMP id=%d", id);
    for (int a = 0; a < 87; ++a) printf(" %d", r[a]);
    putchar('\n');
}

typedef struct {
    int j;
    uint8_t id;
    int32_t c0;
    float q0;
    uint64_t t0;
    int fails, err_ms;
    bool aborted;
} bench_run;

/* Torque on one servo, then move it at <= 20 deg/s to the start angle (stance DEFAULT_POS when start_deg is NAN) and
 * hold 0.5 s there; the test runs around that angle (b->c0 / b->q0 = start goal). [lo_deg, hi_deg] = test excursion. */
static bool bench_begin(bench_run *b, const char *tag, const char *name, float lo_deg, float hi_deg, float start_deg) {
    b->j = -1;
    for (int k = 0; k < NUM_JOINTS; ++k)
        if (!strcmp(name, JOINT_NAMES[k])) b->j = k;
    if (b->j < 0) { printf("ERROR %s unknown joint\n", tag); return false; }
    if (!jmap.aligned) { printf("ERROR %s calibration not aligned\n", tag); return false; }
    b->id = SERVO_ID[b->j];
    uint8_t d[FT_FEEDBACK_LEN], torque = 1;
    if (!read_reg(b->id, FT_REG_TORQUE, 1, &torque) || torque) { printf("ERROR %s torque already on / no reply\n", tag); return false; }
    if (!read_reg(b->id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d)) { printf("ERROR %s feedback\n", tag); return false; }
    ft_feedback f;
    ft_decode_feedback(d, &f);
    const int32_t c_now = f.position;
    const float q_now = joints_count_to_rad(&jmap, b->j, c_now);
    b->q0 = isnan(start_deg) ? DEFAULT_POS[b->j] : start_deg * 0.0174533f;
    const float lo = b->q0 + lo_deg * 0.0174533f, hi = b->q0 + hi_deg * 0.0174533f;
    if (lo < RANGE_LOWER[b->j] || hi > RANGE_UPPER[b->j]) {
        printf("ERROR %s targets [%.1f, %.1f] deg outside [%.1f, %.1f]\n", tag, lo * 57.2958f, hi * 57.2958f,
               RANGE_LOWER[b->j] * 57.2958f, RANGE_UPPER[b->j] * 57.2958f);
        return false;
    }
    if (fabsf(b->q0 - q_now) > 120.0f * 0.0174533f) { printf("ERROR %s start more than 120 deg away\n", tag); return false; }
    b->c0 = joints_rad_to_count(&jmap, b->j, b->q0);
    write_goal_one(b->id, c_now);
    const uint8_t on = 1, off = 0;
    if (!write_verify(b->id, FT_REG_TORQUE, &on, 1)) {
        (void)write_verify(b->id, FT_REG_TORQUE, &off, 1);
        printf("ERROR %s torque on\n", tag);
        return false;
    }
    b->fails = b->err_ms = 0;
    b->aborted = false;
    /* move to the start angle at 20 deg/s, then hold 0.5 s (not logged) */
    const float move_s = fabsf(b->q0 - q_now) * 57.2958f / 20.0f;
    const uint64_t tm = time_us_64();
    for (;;) {
        const uint64_t tick = time_us_64();
        const float t = (float)(tick - tm) * 1e-6f;
        if (t >= move_s + 0.5f) break;
        if (getchar_timeout_us(0) >= 0) { b->aborted = true; break; }
        const float a = move_s > 0.0f ? fminf(1.0f, t / move_s) : 1.0f;
        write_goal_one(b->id, c_now + (int32_t)lrintf((float)(b->c0 - c_now) * a));
        if (!read_reg(b->id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d) && ++b->fails >= 5) { b->aborted = true; break; }
        sleep_until(from_us_since_boot(tick + 10000));
    }
    if (b->aborted) {
        (void)write_verify(b->id, FT_REG_TORQUE, &off, 1);
        printf("ERROR %s aborted while moving to the start angle\n", tag);
        return false;
    }
    b->t0 = time_us_64();
    return true;
}

static int32_t bench_count(const bench_run *b, float dq_deg) {
    return joints_rad_to_count(&jmap, b->j, b->q0 + dq_deg * 0.0174533f);
}

/* one feedback sample; returns false when the run must stop */
static bool bench_sample(bench_run *b, int32_t goal, int dt_ms) {
    if (getchar_timeout_us(0) >= 0) { b->aborted = true; return false; }
    uint8_t d[FT_FEEDBACK_LEN];
    const uint64_t t = time_us_64();
    if (!read_reg(b->id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d)) {
        if (++b->fails >= 5) { b->aborted = true; return false; }
        return true;
    }
    ft_feedback f;
    ft_decode_feedback(d, &f);
    printf("BS %llu %ld %ld %ld %ld %ld %u %u\n", (unsigned long long)(t - b->t0), (long)goal, (long)f.position,
           (long)f.speed_raw, (long)f.load_raw, (long)f.current_raw, f.voltage_raw, f.temp_c);
    const float err = fabsf((float)(f.position - goal)) * (360.0f / 4096.0f);
    b->err_ms = err > BENCH_ERR_ABORT_DEG ? b->err_ms + dt_ms : 0;
    if (b->err_ms > 200) { b->aborted = true; return false; }
    return true;
}

static void bench_end(bench_run *b, const char *tag) {
    const uint8_t off = 0;
    const bool off_ok = write_verify(b->id, FT_REG_TORQUE, &off, 1);
    printf("%s done %s fails=%d torque_off=%s\n", tag, b->aborted ? "ABORTED" : "OK", b->fails,
           off_ok ? "VERIFIED" : "UNCONFIRMED");
}

static void bench_step(const char *name, float delta_deg, int hold_ms, float start_deg) {
    if (fabsf(delta_deg) > BENCH_STEP_MAX_DEG || fabsf(delta_deg) < 0.5f) { puts("ERROR STEP |delta| must be 0.5..20 deg"); return; }
    if (hold_ms < 200 || hold_ms > 3000) { puts("ERROR STEP hold_ms 200..3000"); return; }
    bench_run b;
    if (!bench_begin(&b, "STEP", name, fminf(0.0f, delta_deg), fmaxf(0.0f, delta_deg), start_deg)) return;
    const int32_t c1 = bench_count(&b, delta_deg);
    printf("STEP start joint=%s id=%u q0=%.2fdeg delta=%.2fdeg c0=%ld c1=%ld hold_ms=%d\n", name, b.id, b.q0 * 57.2958f,
           delta_deg, (long)b.c0, (long)c1, hold_ms);
    /* 200 ms at the start pose, hold at the target, hold back at the start pose */
    const uint32_t edge[3] = {200000u, 200000u + 1000u * (uint32_t)hold_ms, 200000u + 2000u * (uint32_t)hold_ms};
    int32_t goal = b.c0;
    for (;;) {
        const uint32_t t = (uint32_t)(time_us_64() - b.t0);
        if (t >= edge[2]) break;
        const int32_t want = (t >= edge[0] && t < edge[1]) ? c1 : b.c0;
        if (want != goal) { goal = want; write_goal_one(b.id, goal); }
        if (!bench_sample(&b, goal, 1)) break;
    }
    bench_end(&b, "STEP");
}

static void bench_sweep(const char *name, float amp_deg, float f0, float f1, float dur_s, float start_deg) {
    if (!(amp_deg >= 0.5f && amp_deg <= BENCH_SWEEP_MAX_DEG)) { puts("ERROR SWEEP amp 0.5..10 deg"); return; }
    if (!(f0 >= 0.1f && f1 >= f0 && f1 <= BENCH_SWEEP_MAX_HZ)) { puts("ERROR SWEEP need 0.1 <= f0 <= f1 <= 8 Hz"); return; }
    if (2.0f * 3.14159265f * amp_deg * f1 > BENCH_SWEEP_MAX_DEG_S) { puts("ERROR SWEEP 2 pi amp f1 > 400 deg/s"); return; }
    if (!(dur_s >= 2.0f && dur_s <= 60.0f)) { puts("ERROR SWEEP dur 2..60 s"); return; }
    bench_run b;
    if (!bench_begin(&b, "SWEEP", name, -amp_deg, amp_deg, start_deg)) return;
    printf("SWEEP start joint=%s id=%u q0=%.2fdeg amp=%.2fdeg f0=%.3f f1=%.3f dur=%.2fs c0=%ld\n", name, b.id,
           b.q0 * 57.2958f, amp_deg, f0, f1, dur_s, (long)b.c0);
    /* log chirp f(t) = f0 k^(t/T), k = f1/f0; phase = 2 pi f0 T (k^(t/T) - 1) / ln k; 0.5 s fade in/out, 0.3 s rest */
    const float rest = 0.3f, fade = 0.5f, k = f1 / f0, lnk = logf(k);
    const float total = dur_s + 2.0f * rest;
    for (;;) {
        const uint64_t tick = time_us_64();
        const float t = (float)(tick - b.t0) * 1e-6f;
        if (t >= total) break;
        float dq = 0.0f;
        const float ts = t - rest;
        if (ts > 0.0f && ts < dur_s) {
            const float ph = lnk > 1e-6f ? 2.0f * 3.14159265f * f0 * dur_s * (powf(k, ts / dur_s) - 1.0f) / lnk
                                         : 2.0f * 3.14159265f * f0 * ts;
            const float w = fminf(1.0f, fminf(ts / fade, (dur_s - ts) / fade));
            dq = amp_deg * w * sinf(ph);
        }
        const int32_t goal = bench_count(&b, dq);
        write_goal_one(b.id, goal);
        if (!bench_sample(&b, goal, 2)) break;
        sleep_until(from_us_since_boot(tick + 2000));
    }
    write_goal_one(b.id, b.c0);
    bench_end(&b, "SWEEP");
}

/* Slow open-loop preview of the simulated walking gait (2026-11-23): STAND only (torque on). Ramps the stance to the
 * first frame (1.5 s), plays PLAYBACK (deploy/export/make_playback.py) at `rate` x real time `loops` times, ramps back
 * to the stance (1.5 s) and stays in STAND. Aborts with torque off on any host byte, 3 bus failures, voltage below the
 * controller limit, servo temperature limit or tracking error > track limit for 3 ticks.
 * Prints "PL t_ms frame v_min max_err_deg worst_joint" at 10 Hz and the per-joint max tracking error at the end.
 * With TELEM 1 (2026-11-25) also one "PLT" line per tick: t_ms frame, then per joint (firmware order) q_rad,
 * target_rad, volt_raw (0.1 V), temp_c, load_raw, current_raw (deploy/host/play_test.py writes play_telemetry.csv). */
static void play(float rate, int loops) {
#ifndef HAVE_PLAYBACK
    (void)rate;
    (void)loops;
    puts("ERROR PLAY no playback.h in this build (deploy/export/make_playback.py)");
#else
    if (ctl.state != ST_STAND || !torque_on) { puts("ERROR PLAY only in STAND (INIT first)"); return; }
    if (!(rate >= 0.05f && rate <= 1.0f) || loops < 1 || loops > 5) { puts("ERROR PLAY rate 0.05..1, loops 1..5"); return; }
    const float ramp_s = 1.5f, play_s = (float)PLAYBACK_FRAMES / 50.0f / rate * (float)loops;
    const float total_s = 2.0f * ramp_s + play_s;
    printf("PLAY start rate=%.2f loops=%d frames=%d duration=%.1fs\n", rate, loops, PLAYBACK_FRAMES, total_s);
    float max_err[NUM_JOINTS] = {0};
    float v_low = 99.0f;
    int fails = 0, track_bad = 0, tick = 0;
    const char *why = NULL;
    const uint64_t t0 = time_us_64();
    for (;;) {
        const uint64_t now = time_us_64();
        const float t = (float)(now - t0) * 1e-6f;
        if (t >= total_s) break;
        if (getchar_timeout_us(0) >= 0) { why = "host"; break; }
        float target[NUM_JOINTS];
        int frame = 0;
        if (t < ramp_s || t >= ramp_s + play_s) {
            const bool in = t < ramp_s;
            const float a = in ? t / ramp_s : (t - ramp_s - play_s) / ramp_s;
            const float x = a * a * (3.0f - 2.0f * a);
            const float *edge = in ? PLAYBACK[0] : PLAYBACK[PLAYBACK_FRAMES - 1];
            for (int j = 0; j < NUM_JOINTS; ++j)
                target[j] = in ? DEFAULT_POS[j] + x * (edge[j] - DEFAULT_POS[j]) : edge[j] + x * (DEFAULT_POS[j] - edge[j]);
            frame = in ? 0 : PLAYBACK_FRAMES - 1;
        } else {
            const float f = fmodf((t - ramp_s) * rate * 50.0f, (float)PLAYBACK_FRAMES);
            const int k = (int)f;
            const int k1 = k + 1 < PLAYBACK_FRAMES ? k + 1 : k;
            const float w = f - (float)k;
            for (int j = 0; j < NUM_JOINTS; ++j) target[j] = PLAYBACK[k][j] + w * (PLAYBACK[k1][j] - PLAYBACK[k][j]);
            frame = k;
        }
        int32_t goals[NUM_JOINTS];
        for (int j = 0; j < NUM_JOINTS; ++j) goals[j] = joints_rad_to_count(&jmap, j, target[j]);
        write_goals(goals);
        if (!read_feedback()) {
            if (++fails >= 3) { why = "bus"; break; }
        } else {
            fails = 0;
            float worst = 0.0f, vmin = 99.0f;
            int wj = 0, tmax = 0;
            for (int j = 0; j < NUM_JOINTS; ++j) {
                const float e = fabsf(joints_count_to_rad(&jmap, j, fb[j].position) - target[j]) * 57.2958f;
                if (e > max_err[j]) max_err[j] = e;
                if (e > worst) { worst = e; wj = j; }
                const float v = fb[j].voltage_raw * 0.1f;
                if (v < vmin) vmin = v;
                if (fb[j].temp_c > tmax) tmax = fb[j].temp_c;
            }
            if (vmin < v_low) v_low = vmin;
            track_bad = worst > ctl.p.track_limit_deg ? track_bad + 1 : 0;
            if (vmin < ctl.p.v_min_stop) { why = "voltage"; break; }
            if (tmax >= ctl.p.temp_stop) { why = "temperature"; break; }
            if (track_bad >= 3) { why = "tracking"; break; }
            if (telemetry) {
                printf("PLT %lu %d", (unsigned long)((now - t0) / 1000), frame);
                for (int j = 0; j < NUM_JOINTS; ++j)
                    printf(" %.4f %.4f %u %u %ld %ld", joints_count_to_rad(&jmap, j, fb[j].position), target[j],
                           fb[j].voltage_raw, fb[j].temp_c, (long)fb[j].load_raw, (long)fb[j].current_raw);
                printf("\n");
            }
            if (tick % 5 == 0)
                printf("PL %lu %d %.1f %.2f %s\n", (unsigned long)((now - t0) / 1000), frame, vmin, worst, JOINT_NAMES[wj]);
        }
        ++tick;
        sleep_until(from_us_since_boot(now + PERIOD_US));
    }
    if (why) {
        ctl_cmd_stop(&ctl);
        const bool off = torque_all(0);
        torque_on = !off;
        printf("PLAY ABORTED reason=%s torque_off=%s\n", why, off ? "VERIFIED" : "UNCONFIRMED");
    }
    printf("PLAY done v_min=%.1f max_err_deg", v_low);
    for (int j = 0; j < NUM_JOINTS; ++j) printf(" %s=%.2f", JOINT_NAMES[j], max_err[j]);
    printf("\n");
#endif
}

/* read-only bus scan: every responding ID with identity, mode, torque flag and feedback (no writes) */
static void scan(int max_id) {
    int found = 0;
    if (max_id < 0 || max_id > 253) max_id = 253;
    for (int id = 0; id <= max_id; ++id) {
        uint8_t ident[3], mode = 255, torque = 255, d[FT_FEEDBACK_LEN];
        if (!read_reg((uint8_t)id, FT_REG_MODEL_L, 3, ident)) continue;
        ft_feedback f;
        memset(&f, 0, sizeof(f));
        (void)read_reg((uint8_t)id, FT_REG_MODE, 1, &mode);
        (void)read_reg((uint8_t)id, FT_REG_TORQUE, 1, &torque);
        const bool fok = read_reg((uint8_t)id, FT_REG_FEEDBACK, FT_FEEDBACK_LEN, d);
        if (fok) ft_decode_feedback(d, &f);
        printf("SCAN id=%d model=%u/%u reg_id=%u mode=%u torque=%u pos=%ld speed=%ld volt=%.1f temp=%u status=%u%s\n",
               id, ident[0], ident[1], ident[2], mode, torque, (long)f.position, (long)f.speed_raw,
               f.voltage_raw * 0.1f, f.temp_c, f.status, fok ? "" : " feedback=FAIL");
        ++found;
    }
    printf("SCAN done found=%d range=0..%d\n", found, max_id);
}

/* INIT (USB command or user key): checks, turn alignment, then the controller moves to the stance; true when
 * the controller accepted it */
static bool cmd_init(void) {
    const char *why = "";
    if (!imu_ready) { printf("ERROR INIT %s IMU not ready\n", IMU_CHIP_NAME); return false; }
    /* The servo rail can still be off when the board probes SYNC READ at boot. */
    if (!use_sync_read) {
        for (int attempt = 0; attempt < 3 && !use_sync_read; ++attempt) use_sync_read = read_feedback_sync();
        if (!use_sync_read) {
            const uint64_t start = time_us_64();
            if (!read_feedback()) { puts("ERROR INIT servo feedback unavailable"); return false; }
            if (time_us_64() - start >= PERIOD_US) {
                puts("ERROR INIT bus read exceeds the control period; check servo power and cabling");
                return false;
            }
        }
    }
    if (!precheck()) { puts("ERROR INIT precheck failed"); return false; }
    int32_t counts[NUM_JOINTS];
    if (!read_feedback()) { puts("ERROR INIT feedback"); return false; }
    for (int j = 0; j < NUM_JOINTS; ++j) counts[j] = fb[j].position;
    int bad;
    if (!joints_align_turns(&jmap, counts, RANGE_TOL_RAD, &bad)) {
        printf("ERROR INIT joint %s outside its range (check calibration / pose)\n", JOINT_NAMES[bad]);
        return false;
    }
    const bool ok = ctl_cmd_init(&ctl, &why);
    printf(ok ? "ACK INIT\n" : "ERROR INIT %s\n", why);
    return ok;
}

/* ------------------------------------------------------------------ user keys (stand-alone walk) */
static ctl_keys user_keys;
static bool key_session;
static float usb_vstop;
static uint64_t key_monitor_until_us;

static ctl_key_action read_key_action(uint64_t now_us) {
#ifndef XBOX_BLE_RUNTIME
    if (!((float)BUTTON_WALK_FREQ > 0.0f)) return KEY_NONE;
#endif
    if (now_us < key_monitor_until_us) {
        /* Re-arm only after a release when returning from a read-only KEY test. */
        user_keys = (ctl_keys){.changed_at_us = now_us};
#ifdef XBOX_BLE_RUNTIME
        start_key = (xbox_start_key){.changed_ms = (uint32_t)(now_us / 1000u)};
#endif
        return KEY_NONE;
    }
    const bool pressed = gpio_get(MANGO_X4_KEY1_PIN) || gpio_get(MANGO_X4_KEY2_PIN);
    const bool busy = ctl.pending_stop || ctl.pending_init || ctl.pending_walk || ctl.pending_stand;
#ifdef XBOX_BLE_RUNTIME
    if (ctl.state == ST_OFF && !torque_on) {
        ctl_keys_step(&user_keys, ST_OFF, busy, false, now_us, 0);
        if (!busy) {
            const xbox_key_action action = xbox_start_key_step(&start_key, pressed, (uint32_t)(now_us / 1000u));
            if (action == XBOX_KEY_SHORT && (float)BUTTON_WALK_FREQ > 0.0f) return KEY_PREPARE;
            if (action == XBOX_KEY_PAIR) puts(xbox_ble_request_pair() ? "XBOX PAIRING" : "ERROR XBOX pairing unavailable");
            return KEY_NONE;
        }
    }
    start_key = (xbox_start_key){.changed_ms = (uint32_t)(now_us / 1000u)};
    if (xbox_owned && ctl.state == ST_STAND) user_keys.stopped_walking = true;
    if (!xbox_owned && !((float)BUTTON_WALK_FREQ > 0.0f)) return KEY_NONE;
#endif
    return ctl_keys_step(&user_keys, ctl.state, busy, pressed, now_us, (uint64_t)((float)BUTTON_COUNTDOWN_S * 1e6f));
}

static bool standalone_prepare(float vx, float freq) {
    if (torque_on) { puts("ERROR standby torque already on"); return false; }
#ifdef XBOX_BLE_RUNTIME
    if (xbox_ble_snapshot(false).pairing) { puts("ERROR XBOX pairing in progress"); return false; }
#endif
    if (!(vx >= CMD_VX_MIN && vx <= CMD_VX_MAX && freq >= GAIT_FREQ_MIN && freq <= GAIT_FREQ_MAX &&
          (float)BUTTON_VSTOP >= 5.5f && (float)BUTTON_VSTOP <= 7.0f)) {
        puts("ERROR stand-alone walk settings outside limits");
        return false;
    }
    if (!cmd_init()) return false;
    usb_vstop = ctl.p.v_min_stop;
    ctl.p.v_min_stop = BUTTON_VSTOP;
    key_session = true;
    return true;
}

static bool key_ready(const ctl_sensors *s) {
    if (!s->ok) { puts("ERROR KEY sensor feedback or alignment unavailable"); return false; }
    if (!(s->v_min >= ctl.p.v_min_stop)) {
        printf("ERROR KEY voltage %.2f V below %.2f V\n", s->v_min, ctl.p.v_min_stop);
        return false;
    }
    if (s->temp_max >= ctl.p.temp_stop || s->status_or) { puts("ERROR KEY servo temperature or status"); return false; }
    if (!(s->gravity[2] <= -cosf(ctl.p.tilt_limit_deg * 0.01745329252f))) {
        puts("ERROR KEY tilt limit"); return false;
    }
    return true;
}

static void apply_key_action(ctl_key_action action, const ctl_sensors *s) {
    const char *why = "";
    switch (action) {
    case KEY_NONE: break;
    case KEY_PREPARE:
        if (key_session && !key_ready(s)) ctl.pending_init = false;
        else if (key_session) printf("KEY PREPARE vstop=%.2f\n", ctl.p.v_min_stop);
        break;
    case KEY_COUNTDOWN:
        if (key_ready(s)) printf("KEY COUNTDOWN %.1f\n", (float)BUTTON_COUNTDOWN_S);
        else user_keys.walk_at_us = 0;
        break;
    case KEY_CANCEL: puts("KEY COUNTDOWN CANCELLED"); break;
    case KEY_WALK:
        if (!key_ready(s)) break;
        if (ctl_cmd_walk(&ctl, (float)BUTTON_WALK_VX, (float)BUTTON_WALK_FREQ, 0.0f, false, &why)) puts("KEY WALK");
        else printf("ERROR KEY WALK %s\n", why);
        break;
    case KEY_STAND:
        if (ctl_cmd_stand(&ctl, &why)) puts("KEY STAND");
        else printf("ERROR KEY STAND %s\n", why);
        break;
    case KEY_STOP:
        ctl_cmd_stop(&ctl);
        puts("KEY STOP");
        break;
    }
}

#ifdef XBOX_BLE_RUNTIME
static void apply_xbox_action(xbox_action action, const ctl_sensors *s, const xbox_sample *sample) {
    const char *why = "";
    const bool linked = sample->connected && sample->link_generation == xbox.generation;
    const bool fresh = xbox_input_live(sample, to_ms_since_boot(get_absolute_time()));
    switch (action) {
    case XBOX_PREPARE:
        if (xbox_owned && (!linked || !key_ready(s))) ctl.pending_init = false;
        else if (xbox_owned) puts("XBOX PREPARE");
        break;
    case XBOX_COUNTDOWN:
        if (ctl.trick.id) { puts("XBOX COUNTDOWN CANCELLED: a trick is running"); xbox.countdown = false; }
        else if (linked && key_ready(s)) printf("XBOX COUNTDOWN %.1f\n", (float)BUTTON_COUNTDOWN_S);
        else xbox.countdown = false;
        break;
    case XBOX_WALK:
        if (!linked) { puts("XBOX LOST"); break; }
        if (sample->pressed & (XBOX_B | XBOX_X)) break;
        if (!xbox_input_neutral(&sample->input)) { puts("XBOX COUNTDOWN CANCELLED: center the stick"); break; }
        if (key_ready(s) && ctl_cmd_walk(&ctl, 0.0f, (float)XBOX_WALK_FREQ, 0.0f, false, &why)) puts("XBOX WALK");
        break;
    case XBOX_CANCEL:
        puts("XBOX COUNTDOWN CANCELLED: center the stick");
        break;
    case XBOX_STOP:
        ctl_cmd_stop(&ctl);
        puts("XBOX STOP");
        break;
    case XBOX_STAND:
    case XBOX_LOST:
    case XBOX_STALE:
        xbox.countdown = false;
        if (ctl.trick.id && (action == XBOX_STAND || ctl.state == ST_STAND)) { /* B leaves the trick first, a second B leaves WALK */
            ctl_trick_cancel(&ctl);
            puts("XBOX TRICK CANCELLED");
            break;
        }
        if (ctl.state == ST_WALK) ctl_cmd_stand(&ctl, &why);
        if (action == XBOX_STALE) puts("XBOX DRIVE INPUT TIMEOUT: STAND");
        else puts(action == XBOX_LOST ? "XBOX LOST" : "XBOX STAND");
        break;
    case XBOX_TRICK:
    {
        const bool running = ctl.trick.id != TRICK_NONE;
        if (linked && ctl_cmd_trick(&ctl, xbox.trick, &why)) printf("XBOX TRICK %s%s\n", running ? "SWITCH " : "", trick_name(xbox.trick));
        else printf("XBOX TRICK REFUSED: %s\n", linked ? why : "pad lost");
        break;
    }
    case XBOX_NONE:
        if (!xbox_owned) break;
        if (!linked) {
            xbox.countdown = false;
            if (ctl.state == ST_WALK) ctl_cmd_stand(&ctl, &why);
        } else if (ctl.state == ST_WALK && !fresh && (xbox.moving || ctl.turning)) {
            xbox.armed = false;
            ctl_cmd_stand(&ctl, &why);
            puts("XBOX DRIVE INPUT TIMEOUT: STAND");
        } else if (!ctl.pending_stop && !ctl.pending_stand) { /* not fresh: the stick was released, so the robot may stop stepping */
            xbox_steer(&xbox, &ctl, &sample->input, s->heading, (float)XBOX_WALK_VX);
        }
        break;
    }
}
#endif

static void dispatch(char *line, const ctl_sensors *s) {
    char *argv[8];
    int argc = 0;
    for (char *p = strtok(line, " \t"); p && argc < 8; p = strtok(NULL, " \t")) argv[argc++] = p;
    if (!argc) return;
    const char *why = "";
    const char *c = argv[0];
    if (!strcmp(c, "STOP")) { ctl_cmd_stop(&ctl); puts("ACK STOP"); return; }
    if (!strcmp(c, "PING")) { printf("PONG %s\n", FW_VERSION); return; }
    if (!strcmp(c, "STATUS")) { print_status(s); return; }
    if (!strcmp(c, "TELEM") && argc == 2) { telemetry = atoi(argv[1]) != 0; printf("ACK TELEM %d\n", telemetry); return; }
    if (!strcmp(c, "STAND")) {
#ifdef XBOX_BLE_RUNTIME
        xbox.countdown = false;
#endif
        printf(ctl_cmd_stand(&ctl, &why) ? "ACK STAND\n" : "ERROR STAND %s\n", why);
        return;
    }
#ifdef XBOX_BLE_RUNTIME
    if (!strcmp(c, "BTPAIR") && argc == 1) {
        const bool idle = ctl.state == ST_OFF && !torque_on && !ctl.pending_init && !ctl.pending_stop;
        puts(idle && xbox_ble_request_pair() ? "XBOX PAIRING" : "ERROR XBOX pairing unavailable");
        return;
    }
    if (xbox_owned && (!strcmp(c, "WALK") || !strcmp(c, "SET") || !strcmp(c, "HEAD") ||
                       !strcmp(c, "TURN") || !strcmp(c, "PLAY"))) {
        puts("ERROR Xbox owns motion (STOP first)");
        return;
    }
    if (xbox_ble_snapshot(false).pairing && (!strcmp(c, "INIT") || !strcmp(c, "JOG") ||
                                          !strcmp(c, "STEP") || !strcmp(c, "SWEEP"))) {
        puts("ERROR XBOX pairing in progress");
        return;
    }
#endif
    if ((!strcmp(c, "HEAD") || !strcmp(c, "TURN")) && argc == 2) { /* degrees, left positive: from the WALK start / from now */
        const float rad = strtof(argv[1], NULL) * 0.0174532925f;
        printf(ctl_cmd_heading(&ctl, rad, c[0] == 'T', s->heading, &why) ? "ACK %s\n" : "ERROR %s %s\n", c, why);
        return;
    }
    if (!strcmp(c, "SET") && argc == 3) {
        printf(ctl_cmd_set(&ctl, strtof(argv[1], NULL), strtof(argv[2], NULL), &why) ? "ACK SET\n" : "ERROR SET %s\n", why);
        return;
    }
    if (!strcmp(c, "WALK")) {
        const bool zero_heading_error = argc >= 4 && !strcmp(argv[argc - 1], "ZERO_HEADING");
        argc -= zero_heading_error;
        if (argc != 3 && argc != 4) { puts("ERROR WALK usage: WALK <vx> <freq> [clearance] [ZERO_HEADING]"); return; }
        char *end = NULL;
        const float clr = argc == 4 ? strtof(argv[3], &end) : 0.0f;
        if (argc == 4 && (end == argv[3] || *end)) { puts("ERROR WALK invalid clearance"); return; }
        printf(ctl_cmd_walk(&ctl, strtof(argv[1], NULL), strtof(argv[2], NULL), clr, zero_heading_error, &why)
                   ? "ACK WALK\n" : "ERROR WALK %s\n", why);
        return;
    }
    if (!strcmp(c, "PLAY") && (argc == 2 || argc == 3)) {
        play(strtof(argv[1], NULL), argc == 3 ? atoi(argv[2]) : 1);
        return;
    }
    if (ctl.state != ST_OFF && strcmp(c, "IMUCAL")) { puts("ERROR BUSY (STOP first)"); return; }
    if (!strcmp(c, "KEYS") && argc == 1) {
        if (torque_on) { puts("ERROR KEYS torque must be off"); return; }
        key_monitor_until_us = time_us_64() + 2000000u;
        printf("KEYS KEY1_GPIO30=%u KEY2_GPIO31=%u\n",
               (unsigned)gpio_get(MANGO_X4_KEY1_PIN), (unsigned)gpio_get(MANGO_X4_KEY2_PIN));
        return;
    }
    if (!strcmp(c, "IMUCAL")) {
        if (ctl.state == ST_WALK || ctl.state == ST_INIT) { puts("ERROR IMUCAL only in OFF / STAND"); return; }
        gyro_calibrate(2.0f);
        return;
    }
    if (!strcmp(c, "BENCH")) { bench(); return; }
    if (!strcmp(c, "LOG")) { if (torque_on) puts("ERROR LOG torque must be off"); else runlog_dump(); return; }
    if (!strcmp(c, "VSTOP") && argc == 2) { /* OFF only, RAM only (6.5 V again after reboot); for hanging tests */
        const float v = strtof(argv[1], NULL);
        if (!(v >= 5.5f && v <= 7.0f)) { puts("ERROR VSTOP 5.5..7.0 V"); return; }
        ctl.p.v_min_stop = v;
        printf("ACK VSTOP %.2f\n", v);
        return;
    }
    if (!strcmp(c, "REGDUMP") && argc == 2) { regdump(atoi(argv[1])); return; }
    if (!strcmp(c, "STEP") && argc >= 3 && argc <= 5) {
        bench_step(argv[1], strtof(argv[2], NULL), argc >= 4 ? atoi(argv[3]) : 1000, argc == 5 ? strtof(argv[4], NULL) : NAN);
        return;
    }
    if (!strcmp(c, "SWEEP") && (argc == 6 || argc == 7)) {
        bench_sweep(argv[1], strtof(argv[2], NULL), strtof(argv[3], NULL), strtof(argv[4], NULL), strtof(argv[5], NULL),
                    argc == 7 ? strtof(argv[6], NULL) : NAN);
        return;
    }
    if (!strcmp(c, "BUSTEST")) {
        char *end = NULL;
        const long rounds = argc == 2 ? strtol(argv[1], &end, 10) : 100;
        if (argc > 2 || (end && *end) || rounds < 1 || rounds > 1000) {
            puts("ERROR BUSTEST rounds must be 1..1000");
            return;
        }
        bustest((int)rounds);
        return;
    }
    if (!strcmp(c, "SCAN")) { scan(argc == 2 ? atoi(argv[1]) : 253); return; }
    if (!strcmp(c, "ALIGN")) { /* redo the boot-time turn alignment (OFF only), e.g. after moving a joint into range */
        int bad = -1;
        if (read_feedback()) {
            int32_t counts[NUM_JOINTS];
            for (int j = 0; j < NUM_JOINTS; ++j) counts[j] = fb[j].position;
            joints_align_turns(&jmap, counts, RANGE_TOL_RAD, &bad);
        }
        printf("ALIGN aligned=%d bad_joint=%s\n", jmap.aligned, bad >= 0 ? JOINT_NAMES[bad] : "none");
        return;
    }
    if (!strcmp(c, "JOG") && (argc == 3 || argc == 4)) {
        jog(argv[1], strtof(argv[2], NULL), argc == 4 ? strtof(argv[3], NULL) : 10.0f);
        return;
    }
    if (!strcmp(c, "INIT")) { cmd_init(); return; }
    puts("ERROR SYNTAX");
}

int main(void) {
    stdio_init_all();
    gpio_init(MANGO_X4_KEY1_PIN);
    gpio_pull_up(MANGO_X4_KEY1_PIN);
    gpio_init(MANGO_X4_KEY2_PIN);
    gpio_pull_up(MANGO_X4_KEY2_PIN);
    uart_init(BUS, 1000000);
    gpio_set_function(8, GPIO_FUNC_UART);
    gpio_set_function(9, GPIO_FUNC_UART);
    uart_set_hw_flow(BUS, false, false);
    uart_set_format(BUS, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(BUS, true);
    pads_bank0_hw->io[8] = 0x56; /* as in the teammate's firmware */
    pads_bank0_hw->io[9] = 0x56;

    ctl_init(&ctl);
    joints_init(&jmap);
    attitude_init(&att);
    imu_ready = imu_init();
    use_sync_read = read_feedback_sync(); /* falls back to sequential reads if the servos ignore SYNC READ */
    if (read_feedback()) {
        int32_t counts[NUM_JOINTS];
        int bad;
        for (int j = 0; j < NUM_JOINTS; ++j) counts[j] = fb[j].position;
        joints_align_turns(&jmap, counts, RANGE_TOL_RAD, &bad);
    }
    gyro_calibrate(2.0f);
#ifdef XBOX_BLE_RUNTIME
    xbox_ble_launch();
#endif

    char line[96];
    unsigned used = 0;
    bool connected = false;
    ctl_sensors s;
    ctl_output o;
    memset(&s, 0, sizeof(s));
    memset(&o, 0, sizeof(o));
    uint64_t next = time_us_64(), last = next;
    for (;;) {
        sleep_until(from_us_since_boot(next));
        const uint64_t t0 = time_us_64();
        /* a blocking command (PLAY, JOG, BENCH ...) leaves a long gap: integrate it as one normal period, otherwise the
         * attitude filter multiplies the gyro by the whole gap (2026-11-23: TILT fault right after a 19 s PLAY) */
        float dt = (float)(t0 - last) * 1e-6f;
        if (dt > 0.1f) dt = (float)PERIOD_US * 1e-6f;
        last = t0;
        next += PERIOD_US;

        const bool usb = stdio_usb_connected();
        if (usb && !connected) {
            if (!torque_on) sleep_ms(50);
            printf("READY %s robot_v%d model=%s policy=%s calib_verified=%d imu=%d sync_read=%d aligned=%d\n", FW_VERSION,
                   ROBOT_VERSION, POLICY_NAME, policy_kind(), CALIB_VERIFIED, imu_ready, use_sync_read, jmap.aligned);
        }
        if (!usb && connected && !key_session) ctl_host_fault(&ctl, FAULT_HOST);
        connected = usb;

        for (int n = 0; n < 96; ++n) {
            const int ch = getchar_timeout_us(0);
            if (ch < 0) break;
            if (ch == 3 || ch == 27) { ctl_cmd_stop(&ctl); used = 0; puts("ACK STOP"); continue; }
            if (ch == '\r') continue;
            if (ch == '\n') { line[used] = 0; dispatch(line, &s); used = 0; continue; }
            if (used + 1 < sizeof(line)) line[used++] = (char)ch;
        }

        const ctl_key_action key_action = read_key_action(t0);
        if (key_action == KEY_PREPARE) standalone_prepare((float)BUTTON_WALK_VX, (float)BUTTON_WALK_FREQ);
#ifdef XBOX_BLE_RUNTIME
        const xbox_sample pad = xbox_ble_snapshot(true);
        const bool can_prepare = key_action == KEY_NONE && !torque_on && !key_session && !pad.pairing &&
                                 !ctl.pending_init && !ctl.pending_stop;
        xbox_action pad_action = xbox_control_step(&xbox, &pad, ctl.state, xbox_owned, can_prepare,
                                                   to_ms_since_boot(get_absolute_time()), (uint32_t)(1000.0f * BUTTON_COUNTDOWN_S));
        if (key_action != KEY_NONE || ctl.pending_stop || ctl.pending_stand) {
            xbox.countdown = false;
            pad_action = XBOX_NONE;
        }
        if (pad_action == XBOX_PREPARE) xbox_owned = standalone_prepare((float)XBOX_WALK_VX, (float)XBOX_WALK_FREQ);
#endif
        sense(&s, dt);
        apply_key_action(key_action, &s);
#ifdef XBOX_BLE_RUNTIME
        if (key_action == KEY_NONE) {
            const xbox_sample latest = xbox_ble_snapshot(false);
            apply_xbox_action(pad_action, &s, &latest);
        }
#endif
        const ctl_state previous_state = ctl.state;
        const uint64_t t1 = time_us_64();
        ctl_step(&ctl, &s, dt, &o);
        ctl_us = (uint32_t)(time_us_64() - t1);
        apply(&o, &s);
        runlog_step(&s, &o);
        loop_us = (uint32_t)(time_us_64() - t0);
        if (torque_on && loop_us > PERIOD_US) {
            if (++overrun_count >= OVERRUN_TICKS) ctl_host_fault(&ctl, FAULT_OVERRUN);
        } else overrun_count = 0;
        if (key_session && (ctl.state == ST_OFF || ctl.state == ST_FAULT)) {
            ctl.p.v_min_stop = usb_vstop;
            key_session = false;
#ifdef XBOX_BLE_RUNTIME
            xbox_owned = false;
            xbox.countdown = false;
#endif
        }
        if (time_us_64() > next + PERIOD_US) next = time_us_64(); /* do not try to catch up after a long command */
        if (usb && previous_state != ST_WALK && ctl.state == ST_WALK) {
            printf("WALK_HEADING target_rad=%.4f zero_error=%d\n", ctl.target_heading, ctl.walk_zero_heading_error);
        }
        if (telemetry && usb) telemetry_line(&s, &o);
    }
}
