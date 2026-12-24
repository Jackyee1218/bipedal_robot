/* PC build of the board's control code for drive.py: the real controller.c, xbox_control.c and policy.c, plus the few lines of
 * main_rp2350.c that connect them (apply_xbox_action and its place in the loop; keep both in step). */
#include <string.h>

#include "controller.h"
#include "xbox_control.h"

#define EXPORT __declspec(dllexport)
#define LINK_TIMEOUT_MS 720 /* what the board asks for when it connects to the pad */

typedef struct {
    float q[NUM_JOINTS], qd[NUM_JOINTS], ang_vel[3], gravity[3], heading;
    float right, forward;
    uint32_t buttons, new_report, now_ms, connected;
    float vx, freq, delay_s;
} shim_in;

typedef struct {
    float target[NUM_JOINTS];
    float cmd_vx, target_heading, walk_heading0, t_state, countdown_left;
    int32_t torque, state, fault, turning, moving, armed, owned, age_ms, action, still;
} shim_out;

static controller ctl;
static xbox_control pad;
static xbox_sample sample;
static bool owned;

EXPORT void shim_reset(void) {
    ctl_init(&ctl);
    memset(&pad, 0, sizeof(pad));
    memset(&sample, 0, sizeof(sample));
    owned = false;
}

EXPORT void shim_step(const shim_in *in, shim_out *out) {
    const char *why = "";
    if (sample.connected != (in->connected != 0)) { /* publish_link in xbox_ble_rp2350.c */
        const uint32_t generation = sample.link_generation + 1;
        sample = (xbox_sample){.connected = in->connected != 0, .link_generation = generation, .link_timeout_ms = in->connected ? LINK_TIMEOUT_MS : 0};
    }
    sample.radio_ready = true;
    sample.pressed = 0;
    if (in->connected && (in->new_report || !sample.have_report)) {
        if (sample.have_report) sample.pressed = (uint8_t)(in->buttons & ~(uint32_t)sample.input.buttons);
        sample.input = (xbox_input){.right = in->right, .forward = in->forward, .buttons = (uint8_t)in->buttons};
        sample.report_ms = in->now_ms;
        sample.have_report = true;
    }
    const uint32_t age = in->now_ms - sample.report_ms;

    ctl_sensors s = {.ok = true, .heading = in->heading, .v_min = 8.0f, .temp_max = 30};
    memcpy(s.q, in->q, sizeof(s.q));
    memcpy(s.qd, in->qd, sizeof(s.qd));
    memcpy(s.ang_vel, in->ang_vel, sizeof(s.ang_vel));
    memcpy(s.gravity, in->gravity, sizeof(s.gravity));

    /* main loop of main_rp2350.c */
    const bool can_prepare = ctl.state == ST_OFF && !ctl.pending_init && !ctl.pending_stop;
    xbox_action a = xbox_control_step(&pad, &sample, ctl.state, owned, can_prepare, in->now_ms, (uint32_t)(1000.0f * in->delay_s));
    if (ctl.pending_stop || ctl.pending_stand) {
        pad.countdown = false;
        a = XBOX_NONE;
    }
    if (a == XBOX_PREPARE) owned = ctl_cmd_init(&ctl, &why);
    const bool fresh = xbox_input_live(&sample, in->now_ms);
    switch (a) {
    case XBOX_WALK:
        ctl_cmd_walk(&ctl, 0.0f, in->freq, 0.0f, false, &why);
        break;
    case XBOX_STOP:
        ctl_cmd_stop(&ctl);
        break;
    case XBOX_STAND:
    case XBOX_LOST:
    case XBOX_STALE:
        pad.countdown = false;
        if (ctl.state == ST_WALK) ctl_cmd_stand(&ctl, &why);
        break;
    case XBOX_NONE:
        if (!owned) break;
        if (ctl.state == ST_WALK && !fresh && (pad.moving || ctl.turning)) {
            pad.armed = false;
            ctl_cmd_stand(&ctl, &why);
            a = XBOX_STALE;
        } else if (!ctl.pending_stop && !ctl.pending_stand) {
            xbox_steer(&pad, &ctl, &sample.input, in->heading, in->vx);
        }
        break;
    default:
        break;
    }
    ctl_output o;
    ctl_step(&ctl, &s, CONTROL_DT_S, &o);
    if (ctl.state == ST_OFF || ctl.state == ST_FAULT) {
        if (!ctl.pending_init) owned = false;
        pad.countdown = false;
    }

    memcpy(out->target, o.target, sizeof(out->target));
    out->torque = o.torque;
    out->cmd_vx = ctl.state == ST_WALK ? ctl.vx_now : 0.0f;
    out->target_heading = ctl.target_heading;
    out->walk_heading0 = ctl.walk_heading0;
    out->t_state = ctl.t_state;
    out->countdown_left = pad.countdown ? in->delay_s - 0.001f * (float)(in->now_ms - pad.countdown_ms) : 0.0f;
    out->state = ctl.state;
    out->fault = ctl.fault;
    out->turning = ctl.turning;
    out->still = ctl.state == ST_WALK && ctl.still;
    out->moving = pad.moving;
    out->armed = pad.armed;
    out->owned = owned;
    out->age_ms = (int32_t)age;
    out->action = a;
}
