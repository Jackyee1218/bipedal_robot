/* On-board log of the last run (2026-12-22): walks started with the board keys have no USB, so nothing is recorded on a PC.
 * Kept in RAM at 25 Hz while the torque is on (ring, the last RUNLOG_LEN / 25 s stay); it survives STOP / FAULT until the next INIT
 * or power-off: leave the battery on, plug in USB and send LOG (deploy/host/pull_log.py). Portable C, tested in test_host.c. */
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "robot_config.h"

#ifndef RUNLOG_LEN
#define RUNLOG_LEN 2500u /* 100 s, 170 KB; about 50 KB of RAM stay free (the policy weights are in RAM too) */
#endif

typedef struct {
    uint32_t t_ms;
    uint8_t state, fault, volt_raw, temp_c;  /* volt_raw: lowest servo voltage [0.1 V] */
    int16_t gravity[3];                      /* 1e-4 */
    int16_t gyro[3];                         /* 1e-3 rad/s, bias removed */
    int16_t heading, target_heading;         /* 1e-4 rad */
    int16_t phase, cmd_vx;                   /* 1e-4, 1e-4 m/s */
    int16_t q[NUM_JOINTS], target[NUM_JOINTS]; /* 1e-4 rad */
} runlog_entry;

typedef struct {
    runlog_entry e[RUNLOG_LEN];
    uint32_t head, count; /* next slot, number of valid entries */
} runlog;

static inline int16_t runlog_i16(float x, float scale) {
    const float v = x * scale;
    if (!(v > -32767.0f)) return -32767; /* also NaN */
    return v < 32767.0f ? (int16_t)lrintf(v) : 32767;
}

static inline void runlog_clear(runlog *l) { l->head = l->count = 0; }

static inline runlog_entry *runlog_push(runlog *l) {
    runlog_entry *e = &l->e[l->head];
    l->head = (l->head + 1u) % RUNLOG_LEN;
    if (l->count < RUNLOG_LEN) ++l->count;
    return e;
}

/* i = 0 is the oldest entry */
static inline const runlog_entry *runlog_get(const runlog *l, uint32_t i) {
    return &l->e[(l->head + RUNLOG_LEN - l->count + i) % RUNLOG_LEN];
}
