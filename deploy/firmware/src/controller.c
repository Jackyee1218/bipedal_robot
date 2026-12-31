#include "controller.h"

#include <math.h>
#include <string.h>

#include "attitude.h"
#include "policy.h"

#define DEG (3.14159265358979f / 180.0f)
#ifndef WALK_START_MAX_DEG_S
#define WALK_START_MAX_DEG_S 0
#endif
#ifndef WALK_START_TICKS
#define WALK_START_TICKS 25
#endif
#ifndef WALK_RATE_RAMP_TICKS
#define WALK_RATE_RAMP_TICKS 0
#endif
#ifndef WALK_MAX_DEG_S
#define WALK_MAX_DEG_S 0
#endif

/* level crouch relative to DEFAULT_POS [deg]: the start pose of the g2r / g2t training (simulation/env/scenarios.py _STAND_G2R) */
static const float STILL_DEG[NUM_JOINTS] = {0, -13, 26, -13, 0, -13, 26, -13, 0, 12};

void ctl_default_params(ctl_params *p) {
    p->init_peak_deg_s = 10.0f;
    p->init_min_s = 2.0f;
    p->stand_ramp_s = 0.5f;
    p->walk_start_deg_s = WALK_START_MAX_DEG_S;
    p->walk_start_ticks = WALK_START_TICKS;
    p->walk_rate_ramp_ticks = WALK_RATE_RAMP_TICKS;
    p->walk_target_deg_s = WALK_MAX_DEG_S;
    p->tilt_limit_deg = 40.0f;
    p->v_min_stop = 6.5f;
    p->temp_stop = 60;
    p->track_limit_deg = 25.0f;
    p->track_ticks = 3;
    p->range_tol_deg = 10.0f;
    p->sensor_fail_ticks = 3;
    p->cmd_vx_max = CMD_VX_MAX;  /* training range of the exported model (robot_config.h) */
    p->freq_min = GAIT_FREQ_MIN;
    p->freq_max = GAIT_FREQ_MAX;
    p->heading_clip = HEADING_ERROR_CLIP;
    p->turn_ramp_ticks = 50;
    p->vx_ramp_ticks = HEADING_ERROR_CLIP > 0.0f ? 50 : 0;
    p->still_in_s = 0.5f;
    p->still_out_s = 1.0f;
    p->turn_start_deg = 20.0f;
    p->turn_done_deg = 10.0f;
    p->calm_s = 0.5f;
    p->calm_filter_s = 0.1f;
    p->calm_gyro_deg_s = 20.0f;
    p->calm_tilt_deg = 10.0f;
    p->calm_track_deg = 8.0f;
    p->calm_forward_deg = 6.0f;
    p->trick_v_margin = 1.0f;
    p->trick_temp_margin = 5;
    p->trick_lean_deg = 8.0f;
    p->switch_calm_s = 0.2f;
    p->switch_wait_s = 2.0f;
}

void ctl_init(controller *c) {
    memset(c, 0, sizeof(*c));
    ctl_default_params(&c->p);
    c->state = ST_OFF;
    c->fault_joint = -1;
    c->ramp_s = c->p.stand_ramp_s;
    obs_reset(&c->hist);
}

const char *ctl_state_name(ctl_state s) {
    static const char *n[] = {"OFF", "INIT", "STAND", "WALK", "FAULT"};
    return (unsigned)s < 5 ? n[s] : "?";
}

const char *ctl_fault_name(ctl_fault f) {
    static const char *n[] = {"NONE", "SENSOR", "TILT", "VOLTAGE", "TEMP", "TRACKING", "JOINT_RANGE",
                              "POLICY", "OVERRUN", "HOST", "SERVO_STATUS"};
    return (unsigned)f < sizeof(n) / sizeof(n[0]) ? n[f] : "?";
}

bool ctl_cmd_init(controller *c, const char **why) {
    if (c->state != ST_OFF) { *why = "INIT only from OFF (STOP clears a FAULT)"; return false; }
#if !CALIB_VERIFIED
#ifndef ALLOW_UNVERIFIED_CALIB
    *why = "calibration not verified (deploy/calibration/robot_v2.json)";
    return false;
#endif
#endif
    c->pending_init = true;
    return true;
}

static bool check_cmd(const controller *c, float vx, float freq, const char **why) {
    if (!(vx >= 0.0f && vx <= c->p.cmd_vx_max)) { *why = "vx outside 0..CMD_VX_MAX of this model (STATUS shows it)"; return false; }
    if (!(freq >= c->p.freq_min && freq <= c->p.freq_max)) { *why = "freq outside GAIT_FREQ_MIN..MAX of this model (STATUS shows it)"; return false; }
    return true;
}

bool ctl_cmd_walk(controller *c, float vx, float freq, float clearance, bool zero_heading_error, const char **why) {
    if (c->state != ST_STAND) { *why = "WALK only from STAND"; return false; }
    if (c->trick.id) { *why = "a trick is running"; return false; }
    if (!check_cmd(c, vx, freq, why)) return false;
    if (!(clearance >= 0.0f && clearance <= CLEARANCE_MAX)) { *why = "clearance outside 0..CLEARANCE_MAX"; return false; }
    c->pend_vx = vx; c->pend_freq = freq; c->pend_clr = clearance;
    c->walk_zero_heading_error = zero_heading_error;
    c->pending_walk = true;
    return true;
}

bool ctl_cmd_set(controller *c, float vx, float freq, const char **why) {
    if (c->state != ST_WALK) { *why = "SET only while walking"; return false; }
    if (!check_cmd(c, vx, freq, why)) return false;
    c->cmd_vx = vx;
    c->gait_freq = freq;
    return true;
}

bool ctl_cmd_heading(controller *c, float angle, bool relative, float current_heading, const char **why) {
    if (!(c->p.heading_clip > 0.0f)) { *why = "this model was not trained to turn"; return false; }
    if (c->state != ST_WALK) { *why = "heading commands only while walking"; return false; }
    if (c->walk_zero_heading_error) { *why = "WALK runs with ZERO_HEADING"; return false; }
    if (!(fabsf(angle) <= 180.0f * DEG + 1e-3f)) { *why = "angle outside -180..180 deg"; return false; }
    c->target_heading = wrap_angle((relative ? current_heading : c->walk_heading0) + angle);
    return true;
}

void ctl_walk_still(controller *c, bool still) { c->still = still && c->state == ST_WALK; }

float ctl_soft(const controller *c) {
    return c->step_ticks < c->p.vx_ramp_ticks ? (float)c->step_ticks / (float)c->p.vx_ramp_ticks : 1.0f;
}

bool ctl_cmd_stand(controller *c, const char **why) {
    if (c->state != ST_WALK) { *why = "STAND only from WALK"; return false; }
    c->pending_stand = true;
    return true;
}

void ctl_cmd_stop(controller *c) { c->pending_stop = true; }

static void lean(const float *gravity, float *pitch_roll) {
    pitch_roll[0] = asinf(fminf(fmaxf(gravity[0], -1.0f), 1.0f));
    pitch_roll[1] = atan2f(-gravity[1], -gravity[2]);
}

/* Why the robot is not standing calmly right now, NULL = it is. */
static const char *restless(const controller *c, const ctl_sensors *s) {
    const ctl_params *p = &c->p;
    const bool between = trick_waiting(&c->trick); /* two tricks: play_trick still compares the lean with the one at the start */
    if (c->trick.id && !between) return "a trick is running";
    if (!(c->state == ST_STAND && c->t_state > c->ramp_s) && !(c->state == ST_WALK && c->still && c->still_w >= 1.0f)) return "not standing still";
    if (!s->ok) return "sensor";
    if (c->pending_walk || c->pending_stand || c->pending_stop) return "another command is waiting";
    if (s->v_min < p->v_min_stop + p->trick_v_margin) return "battery too low";
    if (s->temp_max > p->temp_stop - p->trick_temp_margin) return "servo too hot";
    for (int i = 0; i < 3; ++i) if (fabsf(c->calm_w[i]) > p->calm_gyro_deg_s * DEG) return "still moving";
    if (!between && (c->calm_g[2] > -cosf(p->calm_tilt_deg * DEG) || c->calm_g[0] > sinf(p->calm_forward_deg * DEG))) return "leaning";
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (!c->have_target || fabsf(s->q[j] - c->last_target[j]) > p->calm_track_deg * DEG) return "a joint is off its target";
    }
    return NULL;
}

bool ctl_cmd_trick(controller *c, int id, const char **why) {
    if (id <= TRICK_NONE || id >= TRICK_COUNT) { *why = "unknown trick"; return false; }
    float now[NUM_JOINTS], crouch[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; ++j) {
        now[j] = c->last_target[j] - DEFAULT_POS[j];
        crouch[j] = STILL_DEG[j] * DEG;
    }
    if (c->trick.id) {
        if (c->trick_broken) { *why = "leaned too much"; return false; }
        if (id == c->trick.id && !c->trick.cancelled) { *why = "already doing it"; return false; }
        trick_switch(&c->trick, id, now);
        return true;
    }
    if (c->calm_time < c->p.calm_s) { *why = c->calm_why ? c->calm_why : "not standing still"; return false; }
    static const float stance[NUM_JOINTS];
    trick_start(&c->trick, id, now, crouch, c->state == ST_WALK ? crouch : stance);
    lean(c->calm_g, c->trick_lean0);
    c->trick_lean_due[0] = c->trick_lean_due[1] = 0.0f;
    c->trick_broken = false;
    return true;
}

void ctl_trick_cancel(controller *c) {
    float now[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; ++j) now[j] = c->last_target[j] - DEFAULT_POS[j];
    trick_cancel(&c->trick, now);
}

/* Targets of the running trick; breaks it off when the trunk leans much more than the trick asks for. */
static void play_trick(controller *c, const ctl_sensors *s, float dt, float *target) {
    if (s->ok) {
        float now[2];
        lean(c->calm_g, now);
        for (int k = 0; k < 2; ++k) { /* the expected lean is averaged like the measured one, so both lag equally */
            c->trick_lean_due[k] += dt / (c->p.calm_filter_s + dt) * (c->trick.lean[k] - c->trick_lean_due[k]);
            if (fabsf(now[k] - c->trick_lean0[k] - c->trick_lean_due[k]) > c->p.trick_lean_deg * DEG) {
                ctl_trick_cancel(c);
                c->trick_broken = true;
            }
        }
    }
    if (trick_waiting(&c->trick)) { /* between two tricks */
        if (c->calm_time >= c->p.switch_calm_s) trick_go(&c->trick);
        else if (c->trick.t >= c->trick.T + c->p.switch_wait_s) ctl_trick_cancel(c);
    }
    float pose[NUM_JOINTS];
    trick_step(&c->trick, fminf(dt, CONTROL_DT_S), pose);
    for (int j = 0; j < NUM_JOINTS; ++j) target[j] = fminf(fmaxf(DEFAULT_POS[j] + pose[j], JOINT_LOWER[j]), JOINT_UPPER[j]);
}

ctl_key_action ctl_keys_step(ctl_keys *keys, ctl_state state, bool command_pending, bool pressed,
                             uint64_t now_us, uint64_t countdown_us) {
    if (pressed != keys->raw_pressed) {
        keys->raw_pressed = pressed;
        keys->changed_at_us = now_us;
    }
    bool new_press = false;
    if (now_us - keys->changed_at_us >= 40000u) {
        new_press = pressed && !keys->stable_pressed && keys->released;
        keys->stable_pressed = pressed;
        if (!pressed) keys->released = true;
    }

    if (state == ST_OFF || state == ST_FAULT) keys->stopped_walking = false;
    if (state == ST_STAND && keys->previous_state == ST_WALK) keys->stopped_walking = true;
    keys->previous_state = state;
    if (state != ST_STAND || command_pending) keys->walk_at_us = 0;
    if (command_pending) return KEY_NONE;

    if (new_press) {
        switch (state) {
        case ST_OFF: return KEY_PREPARE;
        case ST_WALK: return KEY_STAND;
        case ST_INIT:
        case ST_FAULT: return KEY_STOP;
        case ST_STAND:
            if (keys->walk_at_us) {
                keys->walk_at_us = 0;
                keys->stopped_walking = true;
                return KEY_CANCEL;
            }
            if (keys->stopped_walking) return KEY_STOP;
            keys->walk_at_us = now_us + countdown_us;
            return KEY_COUNTDOWN;
        }
    }
    if (keys->walk_at_us && now_us >= keys->walk_at_us && !pressed && !keys->stable_pressed) {
        keys->walk_at_us = 0;
        return KEY_WALK;
    }
    return KEY_NONE;
}

static void enter(controller *c, ctl_state s) {
    c->trick.id = TRICK_NONE;
    c->calm_time = 0.0f;
    c->state = s;
    c->ticks_in_state = 0;
    c->t_state = 0.0f;
}

static void fault(controller *c, ctl_fault f, int joint) {
    if (c->state == ST_OFF || c->state == ST_FAULT) return;
    c->fault = f;
    c->fault_joint = joint;
    enter(c, ST_FAULT);
}

void ctl_host_fault(controller *c, ctl_fault f) { fault(c, f, -1); }

static float smoothstep(float x) {
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    return x * x * (3.0f - 2.0f * x);
}

static float walk_rate_limit(const controller *c) {
    const ctl_params *p = &c->p;
    if (c->ticks_in_state < p->walk_start_ticks) return p->walk_start_deg_s;
    const uint32_t elapsed = c->ticks_in_state - p->walk_start_ticks;
    /* Zero represents an unlimited rate, so it cannot be interpolated. */
    if (elapsed >= p->walk_rate_ramp_ticks || p->walk_start_deg_s <= 0.0f || p->walk_target_deg_s <= 0.0f) {
        return p->walk_target_deg_s;
    }
    const float blend = smoothstep((float)elapsed / (float)p->walk_rate_ramp_ticks);
    return p->walk_start_deg_s + blend * (p->walk_target_deg_s - p->walk_start_deg_s);
}

/* stand / walk observation of this period (also used to keep the history warm while standing) */
static void build_obs(controller *c, const ctl_sensors *s, bool walking) {
    obs_input in;
    memcpy(in.ang_vel, s->ang_vel, sizeof(in.ang_vel));
    memcpy(in.gravity, s->gravity, sizeof(in.gravity));
    float heading_error = walking && !c->walk_zero_heading_error ? wrap_angle(c->target_heading - s->heading) : 0.0f;
    if (c->p.heading_clip > 0.0f) {
        const float limit = (c->turning ? c->p.turn_done_deg : c->p.turn_start_deg) * DEG;
        c->turning = walking && fabsf(heading_error) > limit;
        const float clip = c->p.heading_clip * (c->ticks_in_state < c->p.turn_ramp_ticks ? (float)c->ticks_in_state / (float)c->p.turn_ramp_ticks : 1.0f);
        heading_error = fminf(fmaxf(heading_error, -clip), clip);
    }
    in.cmd_vx = c->vx_now = walking && !c->turning && !c->still ? c->cmd_vx * ctl_soft(c) : 0.0f;
    in.gait_freq = walking && !c->still ? c->gait_freq : 0.0f;
    in.heading_error = heading_error;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        in.joint_pos_rel[j] = s->q[j] - DEFAULT_POS[j];
        in.joint_vel[j] = s->qd[j];
        in.last_action[j] = walking ? c->last_action[j] : 0.0f;
    }
    in.gait_phase = walking ? c->phase : 0.0f;
    in.clearance_cmd = walking ? c->clearance : 0.0f;
    obs_push(&c->hist, &in, c->obs);
}

static void safety(controller *c, const ctl_sensors *s) {
    if (c->state == ST_OFF || c->state == ST_FAULT) return;
    if (!s->ok) {
        if (++c->sensor_bad >= c->p.sensor_fail_ticks) fault(c, FAULT_SENSOR, -1);
        return;
    }
    c->sensor_bad = 0;
    if (s->gravity[2] > -cosf(c->p.tilt_limit_deg * DEG)) { fault(c, FAULT_TILT, -1); return; }
    if (s->v_min < c->p.v_min_stop) { fault(c, FAULT_VOLTAGE, -1); return; }
    if (s->temp_max >= c->p.temp_stop) { fault(c, FAULT_TEMP, -1); return; }
    if (s->status_or) { fault(c, FAULT_SERVO_STATUS, -1); return; }
    const float tol = c->p.range_tol_deg * DEG;
    bool bad_track = false;
    int track_joint = -1;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (s->q[j] < RANGE_LOWER[j] - tol || s->q[j] > RANGE_UPPER[j] + tol) { fault(c, FAULT_JOINT_RANGE, j); return; }
        if (c->have_target && fabsf(s->q[j] - c->last_target[j]) > c->p.track_limit_deg * DEG) {
            bad_track = true;
            track_joint = j;
        }
    }
    c->track_bad = bad_track ? c->track_bad + 1 : 0;
    if (c->track_bad >= c->p.track_ticks) fault(c, FAULT_TRACKING, track_joint);
}

void ctl_step(controller *c, const ctl_sensors *s, float dt, ctl_output *out) {
    memset(out, 0, sizeof(*out));

    /* commands */
    if (c->pending_stop) {
        c->pending_stop = c->pending_init = c->pending_walk = c->pending_stand = false;
        enter(c, ST_OFF);
        c->fault = FAULT_NONE;
        c->fault_joint = -1;
        c->have_target = false;
    }
    if (c->pending_init && c->state == ST_OFF && s->ok) {
        c->pending_init = false;
        float far = 0.0f;
        for (int j = 0; j < NUM_JOINTS; ++j) {
            c->init_from[j] = s->q[j];
            far = fmaxf(far, fabsf(DEFAULT_POS[j] - s->q[j]));
        }
        /* smoothstep peak speed = 1.5 x distance / T */
        c->init_T = fmaxf(c->p.init_min_s, 1.5f * far / (c->p.init_peak_deg_s * DEG));
        c->track_bad = c->sensor_bad = 0;
        c->have_target = false;
        obs_reset(&c->hist);
        enter(c, ST_INIT);
    }
    if (c->pending_walk && c->state == ST_STAND) {
        c->pending_walk = false;
        c->cmd_vx = c->pend_vx;
        c->gait_freq = c->pend_freq;
        c->clearance = c->pend_clr;
        c->phase = 0.0f;
        c->target_heading = c->walk_heading0 = s->heading;
        c->turning = c->still = false;
        c->still_w = 0.0f;
        c->step_ticks = 0;
        memset(c->last_action, 0, sizeof(c->last_action));
        enter(c, ST_WALK);
    }
    if (c->pending_stand && c->state == ST_WALK) {
        c->pending_stand = false;
        memcpy(c->ramp_from, c->last_target, sizeof(c->ramp_from));
        c->ramp_s = c->trick.id ? 1.0f : c->p.stand_ramp_s;
        enter(c, ST_STAND);
    }

    safety(c, s);
    if (s->ok) {
        const float a = dt / (c->p.calm_filter_s + dt);
        for (int i = 0; i < 3; ++i) {
            if (isfinite(s->ang_vel[i])) c->calm_w[i] += a * (s->ang_vel[i] - c->calm_w[i]);
            if (isfinite(s->gravity[i])) c->calm_g[i] += a * (s->gravity[i] - c->calm_g[i]);
        }
    }
    const char *why = restless(c, s);
    if (why) c->calm_why = why;
    c->calm_time = why ? 0.0f : c->calm_time + dt;

    switch (c->state) {
    case ST_OFF:
    case ST_FAULT:
        out->torque = false;
        c->have_target = false;
        break;
    case ST_INIT: {
        const float x = smoothstep(c->t_state / c->init_T);
        for (int j = 0; j < NUM_JOINTS; ++j) out->target[j] = c->init_from[j] + x * (DEFAULT_POS[j] - c->init_from[j]);
        out->torque = true;
        if (s->ok) build_obs(c, s, false);
        if (c->t_state >= c->init_T) {
            memcpy(c->ramp_from, DEFAULT_POS, sizeof(c->ramp_from));
            c->ramp_s = c->p.stand_ramp_s;
            enter(c, ST_STAND);
        }
        break;
    }
    case ST_STAND: {
        const float x = c->ramp_s > 0.0f ? smoothstep(c->t_state / c->ramp_s) : 1.0f;
        for (int j = 0; j < NUM_JOINTS; ++j) out->target[j] = c->ramp_from[j] + x * (DEFAULT_POS[j] - c->ramp_from[j]);
        if (c->trick.id) play_trick(c, s, dt, out->target);
        out->torque = true;
        if (s->ok) build_obs(c, s, false);
        break;
    }
    case ST_WALK: {
        out->torque = true;
        if (!s->ok) { /* hold the previous targets for this period; safety() faults after repeated failures */
            memcpy(out->target, c->last_target, sizeof(out->target));
            break;
        }
        build_obs(c, s, true);
        float a[NUM_JOINTS];
        if (!policy_forward(c->obs, a)) {
            fault(c, FAULT_POLICY, -1);
            out->torque = false;
            break;
        }
        memcpy(c->raw_action, a, sizeof(a));
        const float rate = walk_rate_limit(c);
        const float max_step = rate * DEG * fminf(dt, CONTROL_DT_S);
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const float ac = fminf(fmaxf(a[j], -ACTION_CLIP), ACTION_CLIP);
            c->last_action[j] = ac;
            /* policy targets stay inside the training limits (the servo-side clamp uses the wider RANGE_*) */
            out->raw_target[j] = fminf(fmaxf(DEFAULT_POS[j] + ACTION_SCALE * ac, JOINT_LOWER[j]), JOINT_UPPER[j]);
            out->target[j] = out->raw_target[j];
            if (rate > 0.0f) {
                const float previous = c->have_target ? c->last_target[j] : DEFAULT_POS[j];
                out->target[j] = fminf(fmaxf(out->raw_target[j], previous - max_step), previous + max_step);
            }
        }
        out->policy_ran = true;
        const float step = fminf(dt, CONTROL_DT_S);
        c->still_w += c->still ? step / c->p.still_in_s : -step / c->p.still_out_s;
        c->still_w = fminf(fmaxf(c->still_w, 0.0f), 1.0f);
        const float w = smoothstep(c->still_w);
        for (int j = 0; w > 0.0f && j < NUM_JOINTS; ++j) {
            out->target[j] += w * (DEFAULT_POS[j] + STILL_DEG[j] * DEG - out->target[j]);
            c->last_action[j] = (out->target[j] - DEFAULT_POS[j]) / ACTION_SCALE; /* as in training: the policy sees what was applied */
        }
        if (c->trick.id) {
            play_trick(c, s, dt, out->target);
            for (int j = 0; j < NUM_JOINTS; ++j) c->last_action[j] = (out->target[j] - DEFAULT_POS[j]) / ACTION_SCALE;
        }
        if (c->still) {
            c->step_ticks = 0;
        } else {
            ++c->step_ticks;
            c->phase = fmodf(c->phase + c->gait_freq * dt, 1.0f);
        }
        break;
    }
    }

    if (out->torque) {
        memcpy(c->last_target, out->target, sizeof(c->last_target));
        c->have_target = true;
    }
    ++c->ticks_in_state;
    c->t_state += dt;
}
