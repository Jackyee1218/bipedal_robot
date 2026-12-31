/* Host unit tests for the portable firmware modules (gcc on the PC; no hardware).
 *   test_host <export_dir>
 * Uses golden_mlp.bin / golden_rollout.bin written by deploy/export/export_policy.py and record_golden.py.
 * Built twice by build_host_tests.sh: fp32 policy and int8 policy (-DPOLICY_INT8). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "attitude.h"
#include "controller.h"
#include "feetech.h"
#include "joints.h"
#include "obs.h"
#include "policy.h"
#include "xbox_control.h"
#define RUNLOG_LEN 5u
#include "runlog.h"

static int failures;
#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            ++failures;                                   \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

static float *load(const char *dir, const char *name, int *hdr, int nhdr, size_t *count) {
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) { printf("  cannot open %s\n", path); ++failures; return NULL; }
    if (fread(hdr, sizeof(int), (size_t)nhdr, f) != (size_t)nhdr) { fclose(f); ++failures; return NULL; }
    fseek(f, 0, SEEK_END);
    long end = ftell(f);
    fseek(f, (long)(nhdr * sizeof(int)), SEEK_SET);
    *count = (size_t)(end - nhdr * (long)sizeof(int)) / sizeof(float);
    float *d = malloc(*count * sizeof(float));
    if (fread(d, sizeof(float), *count, f) != *count) { free(d); fclose(f); ++failures; return NULL; }
    fclose(f);
    return d;
}

#ifdef POLICY_INT8
#define EXPECT_COL 1
#else
#define EXPECT_COL 0
#endif

static void test_golden_mlp(const char *dir) {
    printf("[mlp] golden vectors (%s)\n", policy_kind());
    int n;
    size_t cnt;
    float *d = load(dir, "golden_mlp.bin", &n, 1, &cnt);
    if (!d) return;
    const int row = POLICY_OBS_DIM + 2 * POLICY_ACT_DIM;
    CHECK(cnt == (size_t)n * row, "size %zu", cnt);
    double max_err = 0.0;
    for (int k = 0; k < n; ++k) {
        const float *r = d + (size_t)k * row;
        const float *want = r + POLICY_OBS_DIM + EXPECT_COL * POLICY_ACT_DIM;
        float a[POLICY_ACT_DIM];
        CHECK(policy_forward(r, a), "forward failed at %d", k);
        for (int j = 0; j < POLICY_ACT_DIM; ++j) max_err = fmax(max_err, fabs(a[j] - want[j]));
    }
    printf("  %d vectors, max |C - reference| = %.3g\n", n, max_err);
    CHECK(max_err < POLICY_REF_TOL, "max error %.3g", max_err);
    /* self-test vector used by the BENCH command */
    float a[POLICY_ACT_DIM];
    policy_forward(policy_test_obs(), a);
    double e = 0;
    for (int j = 0; j < POLICY_ACT_DIM; ++j) e = fmax(e, fabs(a[j] - policy_test_act()[j]));
    CHECK(e < POLICY_REF_TOL, "BENCH self-test vector error %.3g", e);
    /* NaN input is rejected without touching the output */
    float bad[POLICY_OBS_DIM];
    memcpy(bad, d, sizeof(bad));
    bad[17] = NAN;
    float keep[POLICY_ACT_DIM] = {42.0f};
    CHECK(!policy_forward(bad, keep) && keep[0] == 42.0f, "NaN not rejected");
    free(d);
}

static void test_golden_rollout(const char *dir) {
    printf("[obs] golden rollout (flat_v1, stand -> walk)\n");
    int h[4];
    size_t cnt;
    float *d = load(dir, "golden_rollout.bin", h, 4, &cnt);
    if (!d) return;
    const int steps = h[0], envs = h[1], J = h[2], od = h[3];
    CHECK(J == NUM_JOINTS && od == OBS_DIM, "J %d obs %d", J, od);
    const int row = 11 + 3 * J + od + J;
    CHECK(cnt == (size_t)steps * envs * row, "size");
    double obs_err = 0, act_err = 0, act_err_walk = 0;
    for (int e = 0; e < envs; ++e) {
        obs_history hist;
        obs_reset(&hist);
        for (int t = 0; t < steps; ++t) {
            const float *r = d + ((size_t)t * envs + e) * row;
            obs_input in;
            memcpy(in.ang_vel, r, 3 * sizeof(float));
            memcpy(in.gravity, r + 3, 3 * sizeof(float));
            in.heading_error = r[6];
            in.cmd_vx = r[7];
            in.gait_freq = r[8];
            in.gait_phase = r[9];
            in.clearance_cmd = r[10];
            for (int j = 0; j < J; ++j) {
                in.joint_pos_rel[j] = r[11 + j] - DEFAULT_POS[j];
                in.joint_vel[j] = r[11 + J + j];
                in.last_action[j] = r[11 + 2 * J + j];
            }
            float obs[OBS_DIM], a[NUM_JOINTS];
            obs_push(&hist, &in, obs);
            const float *want_obs = r + 11 + 3 * J;
            const float *want_act = want_obs + od;
            for (int i = 0; i < od; ++i) obs_err = fmax(obs_err, fabs(obs[i] - want_obs[i]));
            policy_forward(obs, a);
            for (int j = 0; j < J; ++j) {
                act_err = fmax(act_err, fabs(a[j] - want_act[j]));
                if (in.gait_freq > 0) act_err_walk = fmax(act_err_walk, fabs(a[j] - want_act[j]));
            }
        }
    }
    printf("  %d envs x %d steps: max obs error %.3g, max action error %.3g (walking %.3g, %s policy vs PyTorch fp32)\n",
           envs, steps, obs_err, act_err, act_err_walk, policy_kind());
    CHECK(obs_err < 2e-5, "observation mismatch %.3g", obs_err);
#ifdef POLICY_INT8
    CHECK(act_err < 0.1, "int8 action error %.3g", act_err);
#else
    CHECK(act_err < 1e-4, "action mismatch %.3g", act_err);
#endif
    free(d);
}

static void test_protocol(void) {
    printf("[feetech] packets\n");
    uint8_t b[64];
    size_t n = ft_build_read(b, 1, 56, 15);
    const uint8_t want_read[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x0F, 0xB1};
    CHECK(n == 8 && !memcmp(b, want_read, 8), "read packet");
    const uint8_t ping[] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB}; /* teammate's README: PING id 1 */
    uint8_t s = 0;
    for (int i = 2; i < 5; ++i) s = (uint8_t)(s + ping[i]);
    CHECK((uint8_t)~s == ping[5], "checksum rule");
    uint8_t lo, hi;
    ft_encode_signed(-129, &lo, &hi);
    CHECK(ft_decode_signed(lo, hi) == -129 && hi == 0x80, "signed position -129");
    ft_encode_signed(3967, &lo, &hi);
    CHECK(ft_decode_signed(lo, hi) == 3967, "signed position 3967");
    const uint8_t ids[3] = {1, 2, 3};
    const int32_t goals[3] = {100, -5, 4000};
    n = ft_build_goal_sync(b, ids, goals, 3);
    CHECK(n == 7 + 9 + 1 && b[2] == 0xFE && b[3] == 13 && b[4] == 0x83 && b[5] == 42 && b[6] == 2 && b[7] == 1 &&
              b[8] == 100 && b[11] == 5 && b[12] == 0x80, "sync write layout");
    /* status parse with echo in front */
    uint8_t tx[8];
    size_t tl = ft_build_read(tx, 7, 56, 2);
    uint8_t rx[32];
    memcpy(rx, tx, tl);
    uint8_t st[] = {0xFF, 0xFF, 7, 4, 0, 0x26, 0x01, 0};
    uint8_t sum = 0;
    for (int i = 2; i < 7; ++i) sum = (uint8_t)(sum + st[i]);
    st[7] = (uint8_t)~sum;
    memcpy(rx + tl, st, sizeof(st));
    uint8_t data[2], err = 9;
    CHECK(ft_parse_status(rx, tl + sizeof(st), tx, tl, 7, 2, data, &err) == 1 && err == 0 && data[0] == 0x26,
          "parse after echo");
    CHECK(ft_parse_status(rx, tl + sizeof(st) - 1, tx, tl, 7, 2, data, &err) == 0, "incomplete packet");
    rx[tl + 5] ^= 1;
    CHECK(ft_parse_status(rx, tl + sizeof(st), tx, tl, 7, 2, data, &err) == 0, "bad checksum accepted");
    uint8_t sr[16];
    n = ft_build_sync_read(sr, 56, 15, ids, 3);
    CHECK(n == 11 && sr[3] == 7 && sr[4] == 0x82 && sr[5] == 56 && sr[6] == 15 && sr[9] == 3, "sync read layout");
}

static void test_joints(void) {
    printf("[joints] counts <-> radians, turn alignment\n");
    joint_map m;
    joints_init(&m);
    int32_t c[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; ++j) c[j] = joints_rad_to_count(&m, j, DEFAULT_POS[j]);
    for (int j = 0; j < NUM_JOINTS; ++j)
        CHECK(fabsf(joints_count_to_rad(&m, j, c[j]) - DEFAULT_POS[j]) < 0.002f, "round trip joint %d", j);
    /* the teammate's ID2 case: stored zero 3967, power-up reading 38 (one turn lower than stored) */
    int32_t now[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; ++j) now[j] = SERVO_ZERO[j] + 4096 * ((j % 3) - 1) + 10;
    int bad;
    CHECK(joints_align_turns(&m, now, 0.17f, &bad), "alignment failed at %d", bad);
    for (int j = 0; j < NUM_JOINTS; ++j)
        CHECK(fabsf(joints_count_to_rad(&m, j, now[j])) < 0.02f, "aligned angle joint %d", j);
    now[2] = m.zero[2] + 2048; /* half a turn away: outside every joint range */
    CHECK(!joints_align_turns(&m, now, 0.17f, &bad) && bad == 2, "out-of-range pose not rejected");
    joints_init(&m);
    CHECK(joints_rad_to_count(&m, 0, 10.0f) == joints_rad_to_count(&m, 0, RANGE_UPPER[0] + RANGE_TOL_RAD), "target clamp");
    CHECK(joints_rad_to_count(&m, 0, NAN) == joints_rad_to_count(&m, 0, RANGE_LOWER[0] - RANGE_TOL_RAD), "NaN target");
}

static void test_attitude(void) {
    printf("[attitude] levelling, gyro integration\n");
    attitude a;
    attitude_init(&a);
    /* body pitched nose-down by 10 deg about +y: specific force (up) in body = (-sin, 0, cos) with pitch +10 */
    const float th = 10.0f * 3.14159265f / 180.0f;
    const float acc[3] = {-sinf(th), 0.0f, cosf(th)}, w0[3] = {0, 0, 0};
    attitude_update(&a, w0, acc, 0.02f);
    float g[3];
    attitude_gravity(&a, g);
    CHECK(fabsf(g[0] - sinf(th)) < 1e-4f && fabsf(g[2] + cosf(th)) < 1e-4f, "levelled gravity %.4f %.4f %.4f", g[0], g[1], g[2]);
    /* start level, then hold a 10 deg roll in the accelerometer: the filter converges within ~5 s */
    attitude_init(&a);
    const float up[3] = {0, 0, 1};
    attitude_update(&a, w0, up, 0.02f);
    const float ph = 10.0f * 3.14159265f / 180.0f, rolled[3] = {0.0f, sinf(ph), cosf(ph)};
    for (int k = 0; k < 250; ++k) attitude_update(&a, w0, rolled, 0.02f);
    attitude_gravity(&a, g);
    CHECK(fabsf(g[1] + sinf(ph)) < 0.01f, "roll convergence g_y %.4f (want %.4f)", g[1], -sinf(ph));
    /* yaw rate 0.5 rad/s for 2 s -> heading 1 rad; accelerometer cannot correct yaw */
    attitude_init(&a);
    attitude_update(&a, w0, up, 0.02f);
    const float wz[3] = {0, 0, 0.5f};
    for (int k = 0; k < 100; ++k) attitude_update(&a, wz, up, 0.02f);
    CHECK(fabsf(attitude_heading(&a) - 1.0f) < 0.01f, "heading %.4f", attitude_heading(&a));
    /* gyro bias is removed */
    attitude_init(&a);
    a.bias[2] = 0.5f;
    attitude_update(&a, w0, up, 0.02f);
    for (int k = 0; k < 100; ++k) attitude_update(&a, wz, up, 0.02f);
    CHECK(fabsf(attitude_heading(&a)) < 1e-3f, "bias not removed: heading %.4f", attitude_heading(&a));
    /* pitch rate integrates with the right sign: +y rotation tips the nose down -> gravity x becomes positive */
    attitude_init(&a);
    a.kp = a.ki = 0.0f;
    attitude_update(&a, w0, up, 0.02f);
    const float wy[3] = {0, 0.5f, 0};
    for (int k = 0; k < 10; ++k) attitude_update(&a, wy, up, 0.02f);
    attitude_gravity(&a, g);
    CHECK(fabsf(g[0] - sinf(0.1f)) < 1e-3f, "pitch integration g_x %.4f (want %.4f)", g[0], sinf(0.1f));
}

static void sensors_at(ctl_sensors *s, const float *q) {
    memset(s, 0, sizeof(*s));
    s->ok = true;
    memcpy(s->q, q, sizeof(s->q));
    s->gravity[2] = -1.0f;
    s->v_min = 7.6f;
    s->temp_max = 35;
}

static void test_controller(void) {
    printf("[controller] state machine\n");
    controller c;
    ctl_init(&c);
    c.p.heading_clip = 0.0f; /* plain heading correction; the limit and turning are in test_heading */
    c.p.vx_ramp_ticks = 0;   /* the soft start is in test_soft_start */
    const char *why = "";
    ctl_output out;
    ctl_sensors s;
    float q[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; ++j) q[j] = DEFAULT_POS[j] + 0.2f * ((j & 1) ? 1 : -1);
    q[2] = 0.3f; /* keep the knee in range */
    sensors_at(&s, q);
    CHECK(!ctl_cmd_walk(&c, 0.1f, 1.6f, 0.0f, false, &why), "WALK from OFF accepted");
    CHECK(ctl_cmd_init(&c, &why), "INIT rejected: %s", why);
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_INIT && out.torque, "INIT not entered");
    CHECK(fabsf(out.target[0] - q[0]) < 1e-4f, "INIT must start at the current pose");
    int k = 0;
    while (c.state == ST_INIT && k++ < 2000) {
        for (int j = 0; j < NUM_JOINTS; ++j) s.q[j] = out.target[j]; /* perfect tracking */
        ctl_step(&c, &s, 0.02f, &out);
    }
    CHECK(c.state == ST_STAND, "INIT did not finish (%s)", ctl_state_name(c.state));
    printf("  INIT took %.2f s (planned %.2f s)\n", k * 0.02f, c.init_T);
    for (int j = 0; j < NUM_JOINTS; ++j) CHECK(fabsf(out.target[j] - DEFAULT_POS[j]) < 1e-5f, "stand target %d", j);
    CHECK(!out.policy_ran, "policy ran while standing");
    /* command inside the exported model's training range (robot_config.h) */
    const float TVX = 0.5f * (CMD_VX_MIN + CMD_VX_MAX), TF = 0.5f * (GAIT_FREQ_MIN + GAIT_FREQ_MAX);
    CHECK(!ctl_cmd_walk(&c, CMD_VX_MAX + 0.05f, TF, 0.0f, false, &why), "vx above range accepted");
    CHECK(!ctl_cmd_walk(&c, TVX, GAIT_FREQ_MAX + 0.5f, 0.0f, false, &why), "freq above range accepted");
    CHECK(!ctl_cmd_walk(&c, TVX, GAIT_FREQ_MIN - 0.1f, 0.0f, false, &why), "freq below range accepted");
    CHECK(!ctl_cmd_walk(&c, TVX, TF, CLEARANCE_MAX + 0.01f, false, &why), "clearance above range accepted");
    c.p.walk_start_deg_s = 60.0f;
    c.p.walk_start_ticks = 25;
    c.p.walk_rate_ramp_ticks = 15;
    c.p.walk_target_deg_s = 300.0f;
    CHECK(ctl_cmd_walk(&c, TVX, TF, 0.0f, false, &why), "WALK rejected: %s", why);
    sensors_at(&s, DEFAULT_POS);
    s.heading = 3.05f;
    float previous_action[NUM_JOINTS] = {0};
    for (k = 0; k < 45; ++k) {
        const float t = fminf(fmaxf((k - 25) / 15.0f, 0.0f), 1.0f);
        const float rate = 60.0f + 240.0f * t * t * (3.0f - 2.0f * t);
        const float max_step = rate * CONTROL_DT_S * (3.14159265358979f / 180.0f);
        if (k == 1) s.heading = -3.05f;
        ctl_step(&c, &s, 0.02f, &out);
        CHECK(c.state == ST_WALK && out.policy_ran && out.torque, "WALK tick %d", k);
        const float expected_heading_error = k == 0 ? 0.0f : 6.10f - 2.0f * 3.14159265358979f;
        CHECK(fabsf(c.obs[8] - expected_heading_error) < 1e-6f, "wrapped heading observation, tick %d", k);
        if (k == 0) {
            /* The newest frame carries the WALK command; earlier frames are still STAND. */
            CHECK(c.obs[6] == TVX && c.obs[7] == TF && c.obs[OBS_FRAME_DIM + 6] == 0.0f, "history at the hand-over");
        }
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const float clipped = fminf(fmaxf(c.raw_action[j], -ACTION_CLIP), ACTION_CLIP);
            const float raw = fminf(fmaxf(DEFAULT_POS[j] + ACTION_SCALE * clipped, JOINT_LOWER[j]), JOINT_UPPER[j]);
            const float expected = s.q[j] + fminf(fmaxf(raw - s.q[j], -max_step), max_step);
            CHECK(fabsf(c.obs[9 + 2 * NUM_JOINTS + j] - previous_action[j]) < 1e-6f,
                  "previous policy action in the observation, tick %d joint %d", k, j);
            CHECK(fabsf(c.last_action[j] - clipped) < 1e-6f, "clipped policy action, tick %d joint %d", k, j);
            CHECK(fabsf(out.raw_target[j] - raw) < 1e-6f, "raw target, tick %d joint %d", k, j);
            CHECK(fabsf(out.target[j] - expected) < 1e-6f, "rate-limited target, tick %d joint %d", k, j);
            previous_action[j] = clipped;
            s.q[j] = out.target[j];  /* perfect tracking for the next tick */
        }
    }
    CHECK(fabsf(c.phase - fmodf(45 * 0.02f * TF, 1.0f)) < 1e-4f, "gait clock %.4f", c.phase);
    /* tilt > 40 deg -> FAULT, torque off */
    s.gravity[0] = sinf(0.8f);
    s.gravity[2] = -cosf(0.8f);
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_FAULT && c.fault == FAULT_TILT && !out.torque, "tilt fault (%s)", ctl_fault_name(c.fault));
    CHECK(!ctl_cmd_init(&c, &why), "INIT from FAULT accepted");
    ctl_cmd_stop(&c);
    sensors_at(&s, DEFAULT_POS);
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_OFF && !out.torque, "STOP did not clear the fault");
    /* sensor dropouts: three consecutive failures fault */
    ctl_cmd_init(&c, &why);
    ctl_step(&c, &s, 0.02f, &out);
    s.ok = false;
    for (k = 0; k < 3; ++k) ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_FAULT && c.fault == FAULT_SENSOR, "sensor fault (%s)", ctl_fault_name(c.fault));
    /* voltage */
    ctl_cmd_stop(&c);
    sensors_at(&s, DEFAULT_POS);
    ctl_step(&c, &s, 0.02f, &out);
    ctl_cmd_init(&c, &why);
    s.v_min = 6.2f;
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_FAULT && c.fault == FAULT_VOLTAGE && !out.torque, "voltage fault");
    /* tracking: a joint stuck 30 deg away for 3 periods */
    ctl_cmd_stop(&c);
    sensors_at(&s, DEFAULT_POS);
    ctl_step(&c, &s, 0.02f, &out);
    ctl_cmd_init(&c, &why);
    for (k = 0; k < 200 && c.state != ST_STAND; ++k) ctl_step(&c, &s, 0.02f, &out);
    s.q[3] += 0.55f;
    for (k = 0; k < 3; ++k) ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_FAULT && c.fault == FAULT_TRACKING && c.fault_joint == 3, "tracking fault (%s)",
          ctl_fault_name(c.fault));
    /* WALK -> STAND ramps from the last walking targets */
    ctl_cmd_stop(&c);
    sensors_at(&s, DEFAULT_POS);
    ctl_step(&c, &s, 0.02f, &out);
    ctl_cmd_init(&c, &why);
    for (k = 0; k < 200 && c.state != ST_STAND; ++k) ctl_step(&c, &s, 0.02f, &out);
    CHECK(ctl_cmd_walk(&c, TVX, TF, 0.0f, true, &why), "zero-heading WALK rejected: %s", why);
    s.heading = 0.6f;
    s.ang_vel[2] = 0.4f;
    for (k = 0; k < 5; ++k) {
        if (k == 1) s.heading = -0.25f;
        ctl_step(&c, &s, 0.02f, &out);
        CHECK(c.state == ST_WALK && out.policy_ran && c.obs[8] == 0.0f, "zero heading observation, tick %d", k);
        CHECK(c.target_heading == 0.6f && c.obs[2] == 0.4f, "keep measured yaw rate and target heading, tick %d", k);
        for (int j = 0; j < NUM_JOINTS; ++j) s.q[j] = out.target[j];
    }
    float last[NUM_JOINTS];
    memcpy(last, out.target, sizeof(last));
    CHECK(ctl_cmd_stand(&c, &why), "STAND rejected: %s", why);
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_STAND && !out.policy_ran, "STAND not entered");
    for (int j = 0; j < NUM_JOINTS; ++j) CHECK(fabsf(out.target[j] - last[j]) < 0.02f, "STAND jumped at joint %d", j);
    CHECK(ctl_cmd_walk(&c, TVX, TF, 0.0f, false, &why), "ordinary WALK rejected after zero-heading test: %s", why);
    ctl_step(&c, &s, 0.02f, &out);
    memcpy(s.q, out.target, sizeof(s.q));
    s.heading = -0.5f;
    ctl_step(&c, &s, 0.02f, &out);
    CHECK(c.state == ST_WALK && fabsf(c.obs[8] - 0.25f) < 1e-6f, "ordinary WALK restores heading correction");
}

static void test_runlog(void) {
    printf("[runlog] ring order and scaling\n");
    static runlog l;
    runlog_clear(&l);
    for (uint32_t t = 1; t <= 3; ++t) runlog_push(&l)->t_ms = t;
    CHECK(l.count == 3 && runlog_get(&l, 0)->t_ms == 1 && runlog_get(&l, 2)->t_ms == 3, "partly filled");
    for (uint32_t t = 4; t <= 12; ++t) runlog_push(&l)->t_ms = t;
    CHECK(l.count == 5 && runlog_get(&l, 0)->t_ms == 8 && runlog_get(&l, 4)->t_ms == 12, "wrapped: oldest first");
    CHECK(runlog_i16(-0.12345f, 1e4f) == -1234 || runlog_i16(-0.12345f, 1e4f) == -1235, "scale");
    CHECK(runlog_i16(50.0f, 1e4f) == 32767 && runlog_i16(NAN, 1e4f) == -32767, "limits");
}

static void test_heading(void) {
    printf("[controller] heading commands\n");
    controller c;
    ctl_sensors s;
    ctl_output o;
    const char *why = "";
    const int vx = 6, he = 8; /* obs frame: ang_vel 3, gravity 3, cmd_vx, gait_freq, heading_error */
    ctl_init(&c);
    c.p.heading_clip = 0.5f;
    c.p.turn_ramp_ticks = 0;
    c.p.vx_ramp_ticks = 0;
    c.p.track_ticks = 1000; /* the joints stand still here, whatever the model asks for */
    sensors_at(&s, DEFAULT_POS);
    CHECK(!ctl_cmd_heading(&c, 1.0f, false, 0.0f, &why), "heading refused outside WALK");
    c.state = ST_STAND;
    s.heading = 3.0f; /* close to the +-pi wrap */
    CHECK(ctl_cmd_walk(&c, CMD_VX_MAX, GAIT_FREQ_MIN, 0.0f, false, &why), "walk");
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.state == ST_WALK && fabsf(c.obs[he]) < 1e-6f && fabsf(c.obs[vx] - CMD_VX_MAX) < 1e-6f, "straight walk");
    CHECK(ctl_cmd_heading(&c, 1.5707963f, false, s.heading, &why), "HEAD 90");
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.turning && c.obs[vx] == 0.0f && fabsf(c.obs[he] - 0.5f) < 1e-6f, "turn left in place with the limited error");
    s.heading = wrap_angle(3.0f + 1.5707963f - 0.26f); /* 15 deg left to turn: still in place (hysteresis) */
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.turning && c.obs[vx] == 0.0f && fabsf(c.obs[he] - 0.26f) < 1e-4f, "hysteresis");
    s.heading = wrap_angle(3.0f + 1.5707963f - 0.10f);
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(!c.turning && fabsf(c.obs[vx] - CMD_VX_MAX) < 1e-6f, "walk on");
    CHECK(ctl_cmd_heading(&c, -0.7f, true, s.heading, &why), "TURN -40");
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.turning && fabsf(c.obs[he] + 0.5f) < 1e-6f, "turn right");
    CHECK(!ctl_cmd_heading(&c, 4.0f, false, 0.0f, &why), "angle range");
    c.p.turn_ramp_ticks = 50; /* first second of WALK: the error grows in slowly */
    c.ticks_in_state = 10;
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.turning && fabsf(c.obs[he] + 0.1f) < 0.011f, "turn limited right after the start");
    c.p.heading_clip = 0.0f; /* models without turning (g2r and older): refused, observation as before */
    CHECK(!ctl_cmd_heading(&c, 1.0f, false, 0.0f, &why), "refused for models that cannot turn");
    c.turning = false;
    s.heading = wrap_angle(c.target_heading - 0.9f);
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(fabsf(c.obs[he] - 0.9f) < 1e-4f && fabsf(c.obs[vx] - CMD_VX_MAX) < 1e-6f, "unchanged without the limit");
}

static void test_soft_start(void) {
    puts("[controller] soft start and standing level inside WALK");
    controller c;
    ctl_sensors s;
    ctl_output o;
    const char *why = "";
    const int vx = 6, freq = 7;
    ctl_init(&c);
    CHECK(c.p.vx_ramp_ticks == (HEADING_ERROR_CLIP > 0.0f ? 50u : 0u), "soft start only for models that turn");
    c.p.heading_clip = 0.5f;
    c.p.vx_ramp_ticks = 50;
    c.p.track_ticks = 1000000;
    sensors_at(&s, DEFAULT_POS);
    c.state = ST_STAND;
    ctl_walk_still(&c, true);
    CHECK(!c.still, "still only while walking");
    CHECK(ctl_cmd_walk(&c, CMD_VX_MAX, GAIT_FREQ_MIN, 0.0f, false, &why), "full speed WALK");
    float before = -1.0f;
    for (int k = 0; k < 60; ++k) {
        ctl_step(&c, &s, CONTROL_DT_S, &o);
        CHECK(fabsf(c.obs[vx] - CMD_VX_MAX * fminf(k / 50.0f, 1.0f)) < 1e-6f && c.obs[vx] >= before, "speed grows over 1 s, tick %d", k);
        before = c.obs[vx];
    }
    CHECK(ctl_cmd_set(&c, 0.0f, GAIT_FREQ_MIN, &why), "speed 0");
    ctl_walk_still(&c, true);
    for (int k = 0; k < 26; ++k) ctl_step(&c, &s, CONTROL_DT_S, &o);
    const float phase = c.phase;
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.state == ST_WALK && o.torque && c.obs[freq] == 0.0f && c.phase == phase, "the gait clock stops");
    for (int j = 0; j < 4; ++j) CHECK(fabsf((o.target[j] - DEFAULT_POS[j]) - (o.target[j + 4] - DEFAULT_POS[j + 4])) < 1e-5f, "left and right leg level, joint %d", j);
    CHECK(fabsf(o.target[2] - DEFAULT_POS[2] - 0.4537856f) < 1e-4f, "crouch of 26 deg at the knee");
    CHECK(fabsf(c.last_action[2] * ACTION_SCALE - 0.4537856f) < 1e-4f, "the policy sees the applied target");
    ctl_walk_still(&c, false);
    CHECK(ctl_cmd_set(&c, CMD_VX_MAX, GAIT_FREQ_MIN, &why), "push again");
    ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.obs[vx] == 0.0f && c.obs[freq] == GAIT_FREQ_MIN && fabsf(o.target[2] - DEFAULT_POS[2] - 0.4537856f) < 0.02f, "restart from the crouch, speed from 0");
    for (int k = 0; k < 50; ++k) ctl_step(&c, &s, CONTROL_DT_S, &o);
    CHECK(c.still_w == 0.0f && fabsf(c.obs[vx] - CMD_VX_MAX) < 1e-6f, "back to the policy after 1 s");
}

static void test_user_keys(void) {
    puts("[controller] user key sequence and debounce");
    const uint64_t delay = 3000000;
    ctl_keys keys = {0};
    CHECK(ctl_keys_step(&keys, ST_OFF, false, true, 100000, delay) == KEY_NONE, "held at boot");
    CHECK(ctl_keys_step(&keys, ST_OFF, false, true, 150000, delay) == KEY_NONE, "held at boot never arms");
    ctl_keys_step(&keys, ST_OFF, false, false, 200000, delay);
    ctl_keys_step(&keys, ST_OFF, false, false, 240000, delay);
    ctl_keys_step(&keys, ST_OFF, false, true, 300000, delay);
    ctl_keys_step(&keys, ST_OFF, false, false, 319000, delay);
    ctl_keys_step(&keys, ST_OFF, false, true, 330000, delay);
    CHECK(ctl_keys_step(&keys, ST_OFF, false, true, 360000, delay) == KEY_NONE, "bounce does not start INIT");
    CHECK(ctl_keys_step(&keys, ST_OFF, false, true, 370000, delay) == KEY_PREPARE, "first press prepares");
    CHECK(ctl_keys_step(&keys, ST_STAND, false, true, 600000, delay) == KEY_NONE, "hold does not start countdown");
    ctl_keys_step(&keys, ST_STAND, false, false, 650000, delay);
    ctl_keys_step(&keys, ST_STAND, false, false, 690000, delay);
    ctl_keys_step(&keys, ST_STAND, false, true, 750000, delay);
    CHECK(ctl_keys_step(&keys, ST_STAND, false, true, 790000, delay) == KEY_COUNTDOWN, "second press starts countdown");
    ctl_keys_step(&keys, ST_STAND, false, false, 810000, delay);
    CHECK(ctl_keys_step(&keys, ST_STAND, false, false, 3789999, delay) == KEY_NONE, "no WALK before three seconds");
    CHECK(ctl_keys_step(&keys, ST_STAND, false, false, 3790000, delay) == KEY_WALK, "WALK at three seconds");
    ctl_keys_step(&keys, ST_WALK, false, true, 4000000, delay);
    CHECK(ctl_keys_step(&keys, ST_WALK, false, true, 4040000, delay) == KEY_STAND, "third press keeps torque in STAND");
    ctl_keys_step(&keys, ST_STAND, false, false, 4100000, delay);
    ctl_keys_step(&keys, ST_STAND, false, false, 4140000, delay);
    ctl_keys_step(&keys, ST_STAND, false, true, 4200000, delay);
    CHECK(ctl_keys_step(&keys, ST_STAND, false, true, 4240000, delay) == KEY_STOP, "fourth press releases torque");

    keys = (ctl_keys){.released = true, .walk_at_us = 5000000};
    CHECK(ctl_keys_step(&keys, ST_STAND, false, true, 4990000, delay) == KEY_NONE, "press at deadline defers WALK");
    CHECK(ctl_keys_step(&keys, ST_STAND, false, true, 5030000, delay) == KEY_CANCEL, "press cancels countdown");
    keys = (ctl_keys){.walk_at_us = 6000000};
    CHECK(ctl_keys_step(&keys, ST_STAND, true, false, 5900000, delay) == KEY_NONE && !keys.walk_at_us,
          "USB commands cancel countdown");
    keys.walk_at_us = 6000000;
    CHECK(ctl_keys_step(&keys, ST_FAULT, false, false, 6000000, delay) == KEY_NONE && !keys.walk_at_us,
          "a fault prevents deferred WALK");
}

static void test_xbox(void) {
    puts("[xbox] BLE report, start modes, heading and loss fail-safe");
    const uint8_t button_report[] = {1, 0x36, 0x7e, 0xff, 0x85, 0x70, 0x7b, 1, 0x7d, 0, 0, 0, 0, 0, 1, 0, 0};
    const uint8_t left_report[] = {1, 0, 0, 0x69, 0x8a, 0x70, 0x7b, 1, 0x7d, 0, 0, 0, 0, 0, 0, 0, 0};
    xbox_input input;
    CHECK(xbox_decode(button_report, sizeof(button_report), &input) && input.buttons == XBOX_A && xbox_input_neutral(&input),
          "captured A report and centered stick");
    CHECK(xbox_decode(left_report, sizeof(left_report), &input) && input.right == -1.0f && input.buttons == 0,
          "captured left stick report");
    CHECK(!xbox_decode(left_report, sizeof(left_report) - 1, &input), "unrecognized layouts are ignored");

    xbox_start_key key = {0};
    xbox_start_key_step(&key, true, 0);
    CHECK(xbox_start_key_step(&key, true, 2500) == XBOX_KEY_NONE, "key held at boot does not pair");
    xbox_start_key_step(&key, false, 2510);
    CHECK(xbox_start_key_step(&key, false, 2560) == XBOX_KEY_NONE, "boot release does not prepare");
    xbox_start_key_step(&key, true, 2600);
    CHECK(xbox_start_key_step(&key, true, 2650) == XBOX_KEY_NONE, "press alone does not prepare");
    xbox_start_key_step(&key, false, 2660);
    CHECK(xbox_start_key_step(&key, false, 2700) == XBOX_KEY_SHORT, "short press prepares on release");
    xbox_start_key_step(&key, true, 2750);
    xbox_start_key_step(&key, true, 2800);
    CHECK(xbox_start_key_step(&key, true, 4800) == XBOX_KEY_PAIR, "long press opens pairing");
    xbox_start_key_step(&key, false, 4850);
    CHECK(xbox_start_key_step(&key, false, 4900) == XBOX_KEY_NONE, "long press release does not prepare");

    xbox_control remote = {0};
    xbox_sample pad = {.connected = true, .have_report = true, .link_generation = 1, .pressed = XBOX_A};
    CHECK(xbox_control_step(&remote, &pad, ST_OFF, false, true, 20, 3000) == XBOX_NONE, "no INIT with A held through connect");
    pad.pressed = 0;
    xbox_control_step(&remote, &pad, ST_OFF, false, true, 40, 3000);
    CHECK(xbox_control_step(&remote, &pad, ST_OFF, false, true, 1200, 3000) == XBOX_NONE && remote.armed,
          "a connected idle pad stays armed");
    pad.report_ms = 1220;
    pad.pressed = XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_OFF, false, true, 1220, 3000) == XBOX_PREPARE,
          "first A after a pause requests preparation");
    pad.pressed = 0;
    xbox_control_step(&remote, &pad, ST_INIT, true, false, 1300, 3000);
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 2800, 3000) == XBOX_NONE && remote.armed,
          "reports can pause while INIT finishes");
    pad.report_ms = 3000;
    pad.pressed = XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 3020, 3000) == XBOX_COUNTDOWN, "second A counts down");
    pad.input.buttons = XBOX_A;
    pad.report_ms = 3200;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 3220, 3000) == XBOX_NONE && remote.countdown_ms == 3020,
          "another A leaves the original countdown in place");
    pad.pressed = 0;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 6019, 3000) == XBOX_NONE, "three seconds required");
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 6020, 3000) == XBOX_WALK,
          "walk with a centered stick at the deadline even if reports paused or A was held");
    pad.input.buttons = 0;
    pad.report_ms = 6040;
    pad.pressed = XBOX_B;
    CHECK(xbox_control_step(&remote, &pad, ST_WALK, true, false, 6040, 3000) == XBOX_STAND, "B requests STAND");
    pad.pressed = XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 6080, 3000) == XBOX_COUNTDOWN, "A can restart after B");
    pad.pressed = XBOX_B;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 6100, 3000) == XBOX_STAND && !remote.countdown,
          "B during countdown cancels WALK");
    pad.pressed = XBOX_X | XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 6120, 3000) == XBOX_STOP, "X overrides A and releases torque");
    pad.pressed = 0;

    controller ctl;
    ctl_sensors sensors;
    ctl_output output;
    const char *why = "";
    ctl_init(&ctl);
    ctl.p.heading_clip = 0.5f;
    ctl.p.vx_ramp_ticks = 50;
    ctl.p.track_ticks = 1000000;
    sensors_at(&sensors, DEFAULT_POS);
    ctl.state = ST_STAND;
    CHECK(ctl_cmd_walk(&ctl, 0.0f, GAIT_FREQ_MIN, 0, false, &why), "start with zero forward speed");
    ctl_step(&ctl, &sensors, CONTROL_DT_S, &output);
    const float deg = 0.01745329252f;
#define DRIVE(stick, ticks) for (int k = 0; k < (ticks); ++k) { \
        xbox_steer(&remote, &ctl, &(stick), sensors.heading, CMD_VX_MAX); ctl_step(&ctl, &sensors, CONTROL_DT_S, &output); }
    const xbox_input centre = {0}, ahead = {.forward = 1.0f}, ahead_left = {.right = -1.0f, .forward = 1.0f}, back = {.forward = -1.0f},
                     back_right = {.right = 0.3f, .forward = -0.95f};
    xbox_steer(&remote, &ctl, &input, 0.0f, CMD_VX_MAX);
    CHECK(ctl.cmd_vx == 0.0f && ctl.target_heading == ctl.walk_heading0, "no steering during first second");
    ctl.t_state = 1.0f;
    ctl.step_ticks = 50;
    sensors.heading = 1.0f;
    DRIVE(input, 1)
    CHECK(remote.moving && ctl.turning && ctl.vx_now == 0.0f && fabsf(ctl.target_heading - 1.0f - 28.6f * deg) < 1e-4f, "left turns left in place");
    sensors.heading = 2.0f;
    DRIVE(input, 1)
    CHECK(fabsf(ctl.target_heading - 2.0f - 28.6f * deg) < 1e-4f, "the target stays ahead while held");
    DRIVE(centre, 1)
    CHECK(!remote.moving && !ctl.turning && fabsf(ctl.target_heading - 2.0f) < 1e-5f, "release holds the present heading");
    DRIVE(ahead_left, 1)
    CHECK(!ctl.turning && ctl.vx_now == CMD_VX_MAX && fabsf(ctl.target_heading - 2.0f - 18.0f * deg) < 1e-4f, "forward and left walks a curve");
    DRIVE(ahead, 1)
    CHECK(ctl.vx_now == CMD_VX_MAX && fabsf(ctl.target_heading - 2.0f) < 1e-5f, "forward walks straight");
    DRIVE(centre, 49)
    CHECK(!ctl.still && ctl.cmd_vx == 0.0f, "keeps stepping for 1 s after the release");
    DRIVE(centre, 2)
    CHECK(ctl.still && ctl.state == ST_WALK && output.torque, "then stands still with torque");
    DRIVE(ahead, 1)
    CHECK(!ctl.still && ctl.vx_now == 0.0f, "a push steps again");
    DRIVE(ahead, 25)
    CHECK(fabsf(ctl.vx_now - 0.5f * CMD_VX_MAX) < 1e-5f, "at half speed after half a second");
    DRIVE(ahead, 30)
    DRIVE(back, 1)
    CHECK(ctl.turning && fabsf(ctl.target_heading - 2.0f - 28.6f * deg) < 1e-4f, "back turns around to the left");
    sensors.heading = wrap_angle(2.0f + 175.0f * deg);
    DRIVE(back, 1)
    CHECK(!ctl.turning && ctl.vx_now == CMD_VX_MAX && fabsf(wrap_angle(ctl.target_heading - 2.0f - 180.0f * deg)) < 1e-3f, "and walks that way");
    DRIVE(centre, 1)
    const float from = sensors.heading;
    DRIVE(back_right, 1)
    CHECK(wrap_angle(ctl.target_heading - from) < -20.0f * deg, "leaning right turns right");
    DRIVE(centre, 1)

    CHECK(xbox_control_step(&remote, &pad, ST_WALK, true, false, 6900, 3000) == XBOX_NONE && remote.armed,
          "idle report gap with no direction command does not stop WALK");
    pad.report_ms = 7000;
    pad.input = ahead;
    DRIVE(ahead, 1)
    pad.link_timeout_ms = 720;
    CHECK(xbox_input_live(&pad, 60000) && xbox_control_step(&remote, &pad, ST_WALK, true, false, 60000, 3000) == XBOX_NONE && remote.armed,
          "a held stick stays valid while the radio watches the link");
    pad.link_timeout_ms = 5000;
    CHECK(!xbox_input_live(&pad, 7750), "not with a slow link timeout");
    pad.link_timeout_ms = 0;
    CHECK(xbox_control_step(&remote, &pad, ST_WALK, true, false, 7750, 3000) == XBOX_STALE,
          "without a link timeout stale input stops directional motion");
    CHECK(ctl_cmd_stand(&ctl, &why), "loss requests the usual standing ramp");
    ctl_step(&ctl, &sensors, CONTROL_DT_S, &output);
    CHECK(ctl.state == ST_STAND && output.torque, "loss preserves torque in STAND");

    pad.report_ms = 7800;
    pad.link_generation++;
    pad.input = (xbox_input){0};
    pad.pressed = XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 7800, 3000) == XBOX_LOST,
          "a new link between polling ticks reports the loss and does not accept A");
    pad.pressed = 0;
    xbox_control_step(&remote, &pad, ST_STAND, true, false, 7820, 3000);
    pad.pressed = XBOX_A;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 7840, 3000) == XBOX_COUNTDOWN, "restart requires new A");
    pad.connected = false;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 7860, 3000) == XBOX_LOST && !remote.countdown,
          "physical disconnect cancels countdown");
}

/* Follows the targets perfectly unless the test changes the sensors. Returns the largest target step [deg per period]. */
static float play(controller *ctl, ctl_sensors *s, ctl_output *o, int ticks) {
    float worst = 0.0f, before[NUM_JOINTS];
    for (int k = 0; k < ticks; ++k) {
        memcpy(before, ctl->last_target, sizeof(before));
        ctl_step(ctl, s, CONTROL_DT_S, o);
        for (int j = 0; j < NUM_JOINTS; ++j) worst = fmaxf(worst, fabsf(o->target[j] - before[j]) * 57.29578f);
        memcpy(s->q, o->target, sizeof(s->q));
    }
    return worst;
}

static bool at_pose(const ctl_output *o, const float *pose_deg) {
    for (int j = 0; j < NUM_JOINTS; ++j) if (fabsf(o->target[j] - DEFAULT_POS[j] - pose_deg[j] * 0.01745329252f) > 1e-3f) return false;
    return true;
}

static void test_tricks(void) {
    puts("[tricks] buttons, standing calmly first, cancel, end pose, target speed");
    uint8_t report[17] = {1, 0xff, 0x7f, 0xff, 0x7f};
    xbox_input input;
    const struct { uint8_t hat, buttons; uint16_t want; } codes[] = {{0, 0x10, XBOX_Y}, {0, 0x40, 0}, {0, 0x80, XBOX_RB}, {1, 0, 0},
        {3, 0, XBOX_RIGHT}, {5, 0, 0}, {7, 0, XBOX_LEFT}, {2, 0, 0}, {15, 0, 0}, {0, 0x24, 0}};
    for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
        report[13] = codes[i].hat;
        report[14] = codes[i].buttons;
        CHECK(xbox_decode(report, sizeof(report), &input) && input.buttons == codes[i].want, "trick button bits");
    }

    const float stance[NUM_JOINTS] = {0}, crouch[NUM_JOINTS] = {0, -13, 26, -13, 0, -13, 26, -13, 0, 12};
    controller ctl;
    ctl_sensors s;
    ctl_output o;
    const char *why = "";
    for (int id = TRICK_NONE + 1; id < TRICK_COUNT; ++id) {
        ctl_init(&ctl);
        sensors_at(&s, DEFAULT_POS);
        ctl.state = ST_STAND;
        CHECK(!ctl_cmd_trick(&ctl, id, &why), "refused right after reaching the stance");
        play(&ctl, &s, &o, 80);
        CHECK(ctl_cmd_trick(&ctl, id, &why), "accepted after standing calmly");
        CHECK(!ctl_cmd_trick(&ctl, id, &why) && !ctl_cmd_walk(&ctl, 0.0f, GAIT_FREQ_MIN, 0.0f, false, &why), "not the same trick again and no WALK meanwhile");
        ctl.p.trick_lean_deg = 90.0f; /* the test robot does not lean with the trick */
        const float step = play(&ctl, &s, &o, 1000);
        CHECK(ctl.trick.id == TRICK_NONE && ctl.state == ST_STAND && at_pose(&o, stance), "ends in the stance");
        CHECK(step < 200.0f * CONTROL_DT_S, "targets stay below 200 deg/s");
        printf("  %-9s fastest target %.0f deg/s\n", trick_name(id), step / CONTROL_DT_S);
    }

    /* what must hold for the last half second */
    ctl_init(&ctl);
    sensors_at(&s, DEFAULT_POS);
    ctl.state = ST_STAND;
    play(&ctl, &s, &o, 80);
    s.ang_vel[2] = 0.7f; ctl_step(&ctl, &s, CONTROL_DT_S, &o); s.ang_vel[2] = 0.0f;
    CHECK(ctl_cmd_trick(&ctl, TRICK_BOW, &why), "one noisy gyro sample does not matter");
    ctl.trick.id = TRICK_NONE;
#define REFUSED(change, undo, text) change; for (int k = 0; k < 15; ++k) ctl_step(&ctl, &s, CONTROL_DT_S, &o); undo; \
    CHECK(!ctl_cmd_trick(&ctl, TRICK_BOW, &why) && !strcmp(why, text), text); \
    play(&ctl, &s, &o, 20); CHECK(!ctl_cmd_trick(&ctl, TRICK_BOW, &why), "still refused 0.4 s later"); play(&ctl, &s, &o, 20);
    REFUSED(s.ang_vel[2] = 0.5f, s.ang_vel[2] = 0.0f, "still moving")
    REFUSED(s.gravity[1] = 0.25f; s.gravity[2] = -0.968f, s.gravity[1] = 0.0f; s.gravity[2] = -1.0f, "leaning")
    REFUSED(s.gravity[0] = 0.13f, s.gravity[0] = 0.0f, "leaning")
    s.gravity[0] = -0.13f; play(&ctl, &s, &o, 20);
    CHECK(ctl_cmd_trick(&ctl, TRICK_BOW, &why), "7.5 deg backward is accepted, forward is not");
    ctl.trick.id = TRICK_NONE; s.gravity[0] = 0.0f; play(&ctl, &s, &o, 20);
    REFUSED(s.v_min = ctl.p.v_min_stop + 0.9f, s.v_min = 8.0f, "battery too low")
    REFUSED(s.q[2] += 0.2f, s.q[2] -= 0.2f, "a joint is off its target")

    /* leaning much more than asked for: back to the stance, torque stays on */
    CHECK(ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why), "accepted again");
    play(&ctl, &s, &o, 60);
    s.gravity[0] = 0.26f; s.gravity[2] = -0.966f;
    play(&ctl, &s, &o, 1);
    CHECK(!ctl.trick.cancelled, "one sample does not break it off");
    play(&ctl, &s, &o, 6);
    CHECK(ctl.trick.cancelled && ctl.state == ST_STAND, "an unexpected lean breaks the trick off");
    const float back = play(&ctl, &s, &o, 100);
    CHECK(ctl.trick.id == TRICK_NONE && at_pose(&o, stance) && o.torque && back < 200.0f * CONTROL_DT_S, "and returns to the stance");

    s.gravity[0] = 0.0f; s.gravity[2] = -1.0f;
    play(&ctl, &s, &o, 60);
    CHECK(ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why), "after standing calmly again");
    play(&ctl, &s, &o, 60);
    s.gravity[0] = 0.26f; s.gravity[2] = -0.966f;
    play(&ctl, &s, &o, 8);
    CHECK(ctl.trick.cancelled && !ctl_cmd_trick(&ctl, TRICK_BOW, &why) && !strcmp(why, "leaned too much"), "no switching after leaning too much");
    s.gravity[0] = 0.0f; s.gravity[2] = -1.0f;

    /* another button during a trick: crouch, calm for a moment, the other trick; at any moment and to any trick */
    float fastest = 0.0f, longest = 0.0f;
    for (int from = TRICK_NONE + 1; from < TRICK_COUNT; ++from) for (int to = TRICK_NONE + 1; to < TRICK_COUNT; ++to) for (int at = 1; at < 700; at += 23) {
        if (from == to) continue;
        ctl_init(&ctl);
        ctl.p.trick_lean_deg = 90.0f; /* the test robot does not lean with the trick */
        sensors_at(&s, DEFAULT_POS);
        ctl.state = ST_STAND;
        play(&ctl, &s, &o, 80);
        CHECK(ctl_cmd_trick(&ctl, from, &why), "first trick");
        fastest = fmaxf(fastest, play(&ctl, &s, &o, at));
        if (!ctl.trick.id) continue; /* was over already */
        CHECK(ctl_cmd_trick(&ctl, to, &why) && ctl.trick.id == to && ctl.trick.key < 0, "switches");
        int ticks = 0;
        bool crouched = false;
        for (; ctl.trick.key < 0 && ticks < 200; ++ticks) {
            fastest = fmaxf(fastest, play(&ctl, &s, &o, 1));
            crouched |= at_pose(&o, crouch);
        }
        longest = fmaxf(longest, (float)ticks * CONTROL_DT_S);
        CHECK(crouched && ctl.trick.id == to && ctl.trick.key == 0, "through the crouch");
        fastest = fmaxf(fastest, play(&ctl, &s, &o, 1000));
        CHECK(!ctl.trick.id && at_pose(&o, stance), "ends in the stance");
    }
    CHECK(fastest < 200.0f * CONTROL_DT_S && longest < 1.6f, "switching speed and time");
    printf("  switching: at most %.2f s until the other trick begins, fastest target %.0f deg/s\n", longest, fastest / CONTROL_DT_S);

    /* the crouch leans a little more than the stance: no reason to give up */
    play(&ctl, &s, &o, 40);
    CHECK(ctl_cmd_trick(&ctl, TRICK_DANCE, &why), "dance");
    play(&ctl, &s, &o, 90);
    CHECK(ctl_cmd_trick(&ctl, TRICK_BOW, &why), "bow instead");
    while (!trick_waiting(&ctl.trick)) play(&ctl, &s, &o, 1);
    ctl.p.trick_lean_deg = 8.0f;
    s.gravity[0] = 0.12f; s.gravity[2] = -0.9928f;
    play(&ctl, &s, &o, 12);
    CHECK(ctl.trick.id == TRICK_BOW && ctl.trick.key == 0 && !ctl.trick_broken, "leaning 7 deg forward, less than the 8 deg that break it off");
    s.gravity[0] = 0.0f; s.gravity[2] = -1.0f;
    ctl.p.trick_lean_deg = 90.0f;
    ctl_trick_cancel(&ctl);
    play(&ctl, &s, &o, 100);

    /* swaying in between: waits, then gives up; B and yet another button on the way */
    play(&ctl, &s, &o, 40);
    CHECK(ctl_cmd_trick(&ctl, TRICK_DANCE, &why), "dance");
    play(&ctl, &s, &o, 90);
    CHECK(ctl_cmd_trick(&ctl, TRICK_BOW, &why), "bow instead");
    s.ang_vel[0] = 0.5f;
    play(&ctl, &s, &o, 100);
    CHECK(ctl.trick.id == TRICK_BOW && ctl.trick.key < 0 && at_pose(&o, crouch), "waits in the crouch while the robot sways");
    play(&ctl, &s, &o, 150);
    CHECK(!ctl.trick.id && at_pose(&o, stance), "gives up and stands");
    s.ang_vel[0] = 0.0f;
    play(&ctl, &s, &o, 40);
    CHECK(ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why), "lean");
    play(&ctl, &s, &o, 90);
    ctl_trick_cancel(&ctl);
    play(&ctl, &s, &o, 10);
    CHECK(ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why) && !ctl.trick.cancelled, "B, then the same button again");
    const float left = ctl.trick.T - ctl.trick.t;
    play(&ctl, &s, &o, 10);
    CHECK(ctl_cmd_trick(&ctl, TRICK_DANCE, &why) && fabsf(ctl.trick.T - ctl.trick.t - left + 10 * CONTROL_DT_S) < 1e-4f, "a new choice on the way does not start the way again");
    ctl_trick_cancel(&ctl);
    play(&ctl, &s, &o, 100);
    CHECK(!ctl.trick.id && at_pose(&o, stance), "B leaves the switch, too");

    /* inside WALK after the stick was released; a push breaks the trick off, STOP does so at once */
    xbox_control remote = {0};
    ctl_init(&ctl);
    ctl.p.heading_clip = 0.5f;
    ctl.p.trick_lean_deg = 90.0f; /* the test robot does not lean with the trick */
    sensors_at(&s, DEFAULT_POS);
    ctl.state = ST_STAND;
    CHECK(ctl_cmd_walk(&ctl, 0.0f, GAIT_FREQ_MIN, 0.0f, false, &why), "walk");
    const xbox_input centre = {0}, ahead = {.forward = 1.0f};
#define STEER(stick, ticks) for (int k = 0; k < (ticks); ++k) { xbox_steer(&remote, &ctl, &(stick), s.heading, CMD_VX_MAX); play(&ctl, &s, &o, 1); }
    STEER(centre, 60)
    CHECK(!ctl.still && !ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why) && !strcmp(why, "not standing still"), "refused while stepping");
    STEER(centre, 150)
    CHECK(ctl.still && at_pose(&o, crouch) && ctl_cmd_trick(&ctl, TRICK_LEAN_LEFT, &why), "accepted once it stands still");
    STEER(centre, 100)
    CHECK(ctl.trick.id == TRICK_LEAN_LEFT && !ctl.trick.cancelled && ctl.still && ctl.vx_now == 0.0f, "goes on without a push");
    s.heading = 0.6f;
    STEER(ahead, 1)
    CHECK(ctl.trick.cancelled && ctl.still, "a push breaks it off");
    while (ctl.trick.id) { STEER(ahead, 1) CHECK(ctl.still && ctl.vx_now == 0.0f, "the stick waits until the robot is back in the crouch"); }
    CHECK(at_pose(&o, crouch), "in the crouch");
    STEER(ahead, 3)
    CHECK(ctl.trick.id == TRICK_NONE && !ctl.still && !ctl.turning && fabsf(ctl.target_heading - 0.6f) < 1e-4f, "then the stick works again, in the present direction");
    STEER(centre, 200)
    CHECK(ctl_cmd_trick(&ctl, TRICK_DANCE, &why), "a second trick");
    STEER(centre, 50)
    CHECK(ctl_cmd_stand(&ctl, &why), "STAND at any time");
    CHECK(play(&ctl, &s, &o, 60) < 200.0f * CONTROL_DT_S && ctl.state == ST_STAND && ctl.trick.id == TRICK_NONE && at_pose(&o, stance), "leaves the trick for the stance");
    play(&ctl, &s, &o, 40);
    CHECK(ctl_cmd_trick(&ctl, TRICK_BOW, &why), "a third trick");
    play(&ctl, &s, &o, 30);
    ctl_cmd_stop(&ctl);
    play(&ctl, &s, &o, 1);
    CHECK(ctl.state == ST_OFF && !o.torque && ctl.trick.id == TRICK_NONE, "STOP ends everything at once");
    CHECK(xbox_control_step(&remote, &(xbox_sample){.connected = true, .have_report = true}, ST_STAND, true, false, 10, 3000) == XBOX_NONE, "arm");
    xbox_sample pad = {.connected = true, .have_report = true, .report_ms = 20, .pressed = XBOX_RB};
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 20, 3000) == XBOX_TRICK && remote.trick == TRICK_DANCE, "RB asks for the dance");
    pad.pressed = XBOX_RB | XBOX_Y;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, true, false, 40, 3000) == XBOX_NONE, "two buttons at once do nothing");
    pad.pressed = XBOX_RB;
    CHECK(xbox_control_step(&remote, &pad, ST_STAND, false, false, 60, 3000) == XBOX_NONE, "nothing when the pad does not own the robot");
    pad.input.forward = 1.0f;
    CHECK(xbox_control_step(&remote, &pad, ST_WALK, true, false, 80, 3000) == XBOX_NONE, "nothing while the stick is pushed");
}

int main(int argc, char **argv) {
    if (argc < 2 || argc > 3 || (argc == 3 && strcmp(argv[2], "--skip-golden-rollout"))) {
        printf("usage: test_host <export_dir> [--skip-golden-rollout]\n");
        return 2;
    }
    printf("policy %s, calibration verified %d\n", policy_kind(), CALIB_VERIFIED);
    test_protocol();
    test_joints();
    test_attitude();
    test_golden_mlp(argv[1]);
    if (argc == 2) test_golden_rollout(argv[1]);
    else puts("[obs] golden rollout skipped (export has no rollout data)");
    test_controller();
    test_heading();
    test_soft_start();
    test_runlog();
    test_user_keys();
    test_xbox();
    test_tricks();
    printf(failures ? "FAILED: %d check(s)\n" : "ALL PASSED\n", failures);
    return failures ? 1 : 0;
}
