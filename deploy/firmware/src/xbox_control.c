#include "xbox_control.h"

#include <math.h>

#define DEG (3.14159265358979f / 180.0f)

static float axis(const uint8_t *bytes) {
    const uint16_t value = (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
    return (float)value / 32767.5f - 1.0f;
}

bool xbox_decode(const uint8_t *report, size_t length, xbox_input *input) {
    /* Series X|S 045e:0b13, Report ID 1. BTstack prepends the ID to the 16-byte HOGP value. */
    if (length != 17 || report[0] != 1) return false;
    *input = (xbox_input){.right = axis(report + 1), .forward = -axis(report + 3),
                          .buttons = report[14] & (XBOX_A | XBOX_B | XBOX_X)};
#ifdef XBOX_TRICKS
    /* D-pad: 0 = centred, 1 = up, then clockwise in steps of 45 deg; only straight right and left count */
    input->buttons |= (uint16_t)((report[14] & (XBOX_Y | XBOX_RB)) | (report[13] == 3 ? XBOX_RIGHT : report[13] == 7 ? XBOX_LEFT : 0));
#endif
    return true;
}

/* 0 unless exactly one trick button is pressed. */
static int trick_of(uint16_t pressed) {
    switch (pressed) {
    case XBOX_Y: return TRICK_BOW;
    case XBOX_RB: return TRICK_DANCE;
    case XBOX_LEFT: return TRICK_LEAN_LEFT;
    case XBOX_RIGHT: return TRICK_LEAN_RIGHT;
    default: return TRICK_NONE;
    }
}

bool xbox_input_live(const xbox_sample *sample, uint32_t now_ms) {
    if (!sample->connected || !sample->have_report) return false;
    const bool link_watched = sample->link_timeout_ms > 0 && sample->link_timeout_ms <= XBOX_LINK_TRUST_MS;
    return link_watched || now_ms - sample->report_ms < XBOX_INPUT_TIMEOUT_MS;
}

bool xbox_input_neutral(const xbox_input *input) {
    return input->right * input->right + input->forward * input->forward < 0.35f * 0.35f;
}

xbox_key_action xbox_start_key_step(xbox_start_key *key, bool pressed, uint32_t now_ms) {
    if (pressed != key->raw) {
        key->raw = pressed;
        key->changed_ms = now_ms;
    }
    if (now_ms - key->changed_ms < 40u) return XBOX_KEY_NONE;
    if (pressed != key->stable) {
        key->stable = pressed;
        if (pressed) key->pressed_ms = now_ms;
        else {
            const bool short_press = key->released && !key->held;
            key->released = true;
            key->held = false;
            return short_press ? XBOX_KEY_SHORT : XBOX_KEY_NONE;
        }
    }
    if (!pressed) key->released = true;
    if (pressed && key->released && !key->held && now_ms - key->pressed_ms >= 2000u) {
        key->held = true;
        return XBOX_KEY_PAIR;
    }
    return XBOX_KEY_NONE;
}

xbox_action xbox_control_step(xbox_control *control, const xbox_sample *sample, ctl_state state,
                              bool owned, bool can_prepare, uint32_t now_ms, uint32_t delay_ms) {
    const bool fresh = xbox_input_live(sample, now_ms);
    const bool changed_link = sample->link_generation != control->generation;
    const bool lost = control->linked && (!sample->connected || changed_link);
    control->generation = sample->link_generation;
    control->linked = sample->connected;
    if (!sample->connected || changed_link) {
        control->armed = false;
        control->countdown = false;
        control->moving = false;
        return lost && owned ? XBOX_LOST : XBOX_NONE;
    }
    if (!owned || state != ST_STAND) control->countdown = false;
    if (state != ST_WALK) control->moving = false;
    if (owned && control->moving && !fresh) {
        control->armed = false;
        control->moving = false;
        return XBOX_STALE;
    }

    const bool neutral = xbox_input_neutral(&sample->input);
    // A connected, idle pad may not report until the next press. Do not disarm it during that gap.
    const uint16_t pressed = fresh ? sample->pressed : 0;
    if (!control->armed) {
        if (fresh && neutral && !sample->input.buttons && !pressed) control->armed = true;
        return XBOX_NONE;
    }
    if (owned && (pressed & XBOX_X)) {
        control->countdown = false;
        return XBOX_STOP;
    }
    if (owned && (pressed & XBOX_B)) {
        control->countdown = false;
        return XBOX_STAND;
    }
    if (neutral && (pressed & XBOX_A)) {
        if (can_prepare && state == ST_OFF) return XBOX_PREPARE;
        if (owned && state == ST_STAND && !control->countdown) {
            control->countdown_ms = now_ms;
            control->countdown = true;
            return XBOX_COUNTDOWN;
        }
    }
    if (owned && neutral && !control->countdown && (state == ST_STAND || state == ST_WALK) && trick_of(pressed)) {
        control->trick = trick_of(pressed);
        return XBOX_TRICK;
    }
    if (control->countdown && now_ms - control->countdown_ms >= delay_ms) {
        control->countdown = false;
        // Repeated A presses cannot queue another WALK or cancel one already scheduled.
        return neutral ? XBOX_WALK : XBOX_CANCEL;
    }
    return XBOX_NONE;
}

void xbox_steer(xbox_control *control, controller *ctl, const xbox_input *input, float heading, float vx) {
    if (ctl->state != ST_WALK || ctl->t_state < 1.0f) {
        control->holding = true;
        control->back_side = control->idle_s = 0.0f;
        return;
    }
    const char *why = "";
    if (ctl->trick.id) { /* a push breaks the trick off and works once the robot is back in the crouch */
        if (!xbox_input_neutral(input)) ctl_trick_cancel(ctl);
        ctl_cmd_heading(ctl, 0.0f, true, heading, &why); /* a trick may turn the robot a little: keep the new heading */
        control->moving = control->holding = false;
        control->back_side = 0.0f;
        control->idle_s = 1.0f;
        return;
    }
    const float dead = 0.30f, side = fabsf(input->right), soft = ctl_soft(ctl);
    const bool walk = input->forward > dead;
    const bool back = control->back_side != 0.0f ? input->forward < -0.20f && -input->forward > 0.6f * side
                                                 : input->forward < -dead && -input->forward > side;
    control->moving = walk || back || side > dead;
    if (back) {
        const float pi = 180.0f * DEG, ahead = 28.6f * DEG; /* ahead: the trained limit of the heading error */
        if (control->back_side == 0.0f) { /* the direction is fixed when the stick is pulled; the side it leans to picks the turn */
            control->back_side = input->right > 0.1f ? -1.0f : 1.0f;
            control->back_target = heading + pi;
        }
        const float left = remainderf(control->back_target - heading, 2.0f * pi);
        const bool far = fabsf(left) > 0.5f * pi || left * control->back_side > ahead;
        ctl_cmd_heading(ctl, far ? control->back_side * ahead * soft : left, true, heading, &why);
        ctl_cmd_set(ctl, far && soft < 1.0f ? 0.0f : vx, ctl->gait_freq, &why); /* the controller keeps speed 0 until the turn is done */
        control->holding = false;
    } else {
        control->back_side = 0.0f;
        if (side > dead) { /* the target stays a fixed angle ahead of the robot */
            const float k = fminf((side - dead) / (1.0f - dead), 1.0f);
            /* walking: below the 20 deg at which the controller stops to turn; otherwise above it, up to the trained limit */
            const float angle = (walk ? 5.0f + 13.0f * k : 22.0f + 6.6f * k) * DEG * soft;
            ctl_cmd_heading(ctl, input->right > 0.0f ? -angle : angle, true, heading, &why);
            control->holding = false;
        } else if (!control->holding) {
            ctl_cmd_heading(ctl, 0.0f, true, heading, &why);
            control->holding = true;
        }
        ctl_cmd_set(ctl, walk ? vx : 0.0f, ctl->gait_freq, &why); /* the controller applies the soft start */
    }
    control->idle_s = control->moving || ctl->turning ? 0.0f : control->idle_s + CONTROL_DT_S;
    ctl_walk_still(ctl, control->idle_s >= 1.0f);
}
