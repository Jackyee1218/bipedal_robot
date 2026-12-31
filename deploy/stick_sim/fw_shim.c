/* PC build of the board's control code for drive.py: the real controller.c, xbox_control.c and policy.c, plus the few lines of
 * main_rp2350.c that connect them (apply_xbox_action and its place in the loop; keep both in step). Also used by
 * deploy/tricks/eval_tricks.py for many robots at once (shim_step_many). */
#include <string.h>

#include "controller.h"
#include "xbox_control.h"

#define EXPORT __declspec(dllexport)
#define MAX_ROBOTS 2048
#define LINK_TIMEOUT_MS 720 /* what the board asks for when it connects to the pad */

typedef struct {
    float q[NUM_JOINTS], qd[NUM_JOINTS], ang_vel[3], gravity[3], heading;
    float right, forward;
    uint32_t buttons, new_report, now_ms, connected;
    float vx, freq, delay_s, v_min;
} shim_in;

typedef struct {
    float target[NUM_JOINTS];
    float lean[2]; /* trunk pitch, roll that the trick asks for [deg] */
    float cmd_vx, target_heading, walk_heading0, t_state, countdown_left;
    int32_t torque, state, fault, turning, moving, armed, owned, age_ms, action, still, trick, trick_key, trick_cancelled, refused,
        calm, /* a trick would be accepted now */
        trick_broken; /* leaned too much */
} shim_out;

typedef struct {
    controller ctl;
    xbox_control pad;
    xbox_sample sample;
    bool owned;
    const char *why; /* why the last trick was refused */
} robot;

static robot robots[MAX_ROBOTS];

EXPORT void shim_reset_one(int i) {
    memset(&robots[i], 0, sizeof(robots[i]));
    ctl_init(&robots[i].ctl);
    robots[i].why = "";
}

EXPORT void shim_reset(void) { shim_reset_one(0); }
EXPORT const char *shim_refusal(int i) { return robots[i].why; }
EXPORT const char *shim_trick_name(int id) { return trick_name(id); }

static void step(robot *r, const shim_in *in, shim_out *out) {
    const char *why = "";
    bool refused = false;
    if (r->sample.connected != (in->connected != 0)) { /* publish_link in xbox_ble_rp2350.c */
        const uint32_t generation = r->sample.link_generation + 1;
        r->sample = (xbox_sample){.connected = in->connected != 0, .link_generation = generation, .link_timeout_ms = in->connected ? LINK_TIMEOUT_MS : 0};
    }
    r->sample.radio_ready = true;
    r->sample.pressed = 0;
    if (in->connected && (in->new_report || !r->sample.have_report)) {
        if (r->sample.have_report) r->sample.pressed = (uint16_t)(in->buttons & ~(uint32_t)r->sample.input.buttons);
        r->sample.input = (xbox_input){.right = in->right, .forward = in->forward, .buttons = (uint16_t)in->buttons};
        r->sample.report_ms = in->now_ms;
        r->sample.have_report = true;
    }
    const uint32_t age = in->now_ms - r->sample.report_ms;

    ctl_sensors s = {.ok = true, .heading = in->heading, .v_min = in->v_min > 0.0f ? in->v_min : 8.0f, .temp_max = 30};
    memcpy(s.q, in->q, sizeof(s.q));
    memcpy(s.qd, in->qd, sizeof(s.qd));
    memcpy(s.ang_vel, in->ang_vel, sizeof(s.ang_vel));
    memcpy(s.gravity, in->gravity, sizeof(s.gravity));

    /* main loop of main_rp2350.c */
    const bool can_prepare = r->ctl.state == ST_OFF && !r->ctl.pending_init && !r->ctl.pending_stop;
    xbox_action a = xbox_control_step(&r->pad, &r->sample, r->ctl.state, r->owned, can_prepare, in->now_ms, (uint32_t)(1000.0f * in->delay_s));
    if (r->ctl.pending_stop || r->ctl.pending_stand) {
        r->pad.countdown = false;
        a = XBOX_NONE;
    }
    if (a == XBOX_PREPARE) r->owned = ctl_cmd_init(&r->ctl, &why);
    const bool fresh = xbox_input_live(&r->sample, in->now_ms);
    switch (a) {
    case XBOX_COUNTDOWN:
        if (r->ctl.trick.id) r->pad.countdown = false;
        break;
    case XBOX_TRICK:
        refused = !ctl_cmd_trick(&r->ctl, r->pad.trick, &why);
        if (refused) r->why = why;
        break;
    case XBOX_WALK:
        ctl_cmd_walk(&r->ctl, 0.0f, in->freq, 0.0f, false, &why);
        break;
    case XBOX_STOP:
        ctl_cmd_stop(&r->ctl);
        break;
    case XBOX_STAND:
    case XBOX_LOST:
    case XBOX_STALE:
        r->pad.countdown = false;
        if (r->ctl.trick.id && (a == XBOX_STAND || r->ctl.state == ST_STAND)) {
            ctl_trick_cancel(&r->ctl);
            break;
        }
        if (r->ctl.state == ST_WALK) ctl_cmd_stand(&r->ctl, &why);
        break;
    case XBOX_NONE:
        if (!r->owned) break;
        if (r->ctl.state == ST_WALK && !fresh && (r->pad.moving || r->ctl.turning)) {
            r->pad.armed = false;
            ctl_cmd_stand(&r->ctl, &why);
            a = XBOX_STALE;
        } else if (!r->ctl.pending_stop && !r->ctl.pending_stand) {
            xbox_steer(&r->pad, &r->ctl, &r->sample.input, in->heading, in->vx);
        }
        break;
    default:
        break;
    }
    ctl_output o;
    ctl_step(&r->ctl, &s, CONTROL_DT_S, &o);
    if (r->ctl.state == ST_OFF || r->ctl.state == ST_FAULT) {
        if (!r->ctl.pending_init) r->owned = false;
        r->pad.countdown = false;
    }

    memcpy(out->target, o.target, sizeof(out->target));
    out->torque = o.torque;
    out->cmd_vx = r->ctl.state == ST_WALK ? r->ctl.vx_now : 0.0f;
    out->target_heading = r->ctl.target_heading;
    out->walk_heading0 = r->ctl.walk_heading0;
    out->t_state = r->ctl.t_state;
    out->countdown_left = r->pad.countdown ? in->delay_s - 0.001f * (float)(in->now_ms - r->pad.countdown_ms) : 0.0f;
    out->state = r->ctl.state;
    out->fault = r->ctl.fault;
    out->turning = r->ctl.turning;
    out->still = r->ctl.state == ST_WALK && r->ctl.still;
    out->moving = r->pad.moving;
    out->armed = r->pad.armed;
    out->owned = r->owned;
    out->age_ms = (int32_t)age;
    out->action = a;
    out->trick = r->ctl.trick.id;
    for (int k = 0; k < 2; ++k) out->lean[k] = r->ctl.trick.lean[k] * 57.29578f;
    out->trick_key = r->ctl.trick.key;
    out->trick_cancelled = r->ctl.trick.cancelled;
    out->refused = refused;
    out->trick_broken = r->ctl.trick.id && r->ctl.trick_broken;
    out->calm = r->ctl.calm_time >= r->ctl.p.calm_s;
}

EXPORT void shim_step(const shim_in *in, shim_out *out) { step(&robots[0], in, out); }

EXPORT void shim_step_many(const shim_in *in, shim_out *out, int n) {
    /* one thread only: policy.c works in static buffers */
    for (int i = 0; i < n; ++i) step(&robots[i], &in[i], &out[i]);
}
