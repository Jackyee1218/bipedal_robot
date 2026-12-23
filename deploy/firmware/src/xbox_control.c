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
    return true;
}

bool xbox_input_live(const xbox_sample *sample, uint32_t now_ms) {
    return sample->connected && sample->have_report && now_ms - sample->report_ms < XBOX_INPUT_TIMEOUT_MS;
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
    const uint8_t pressed = fresh ? sample->pressed : 0;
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
    if (control->countdown && now_ms - control->countdown_ms >= delay_ms) {
        control->countdown = false;
        // Repeated A presses cannot queue another WALK or cancel one already scheduled.
        return neutral ? XBOX_WALK : XBOX_CANCEL;
    }
    return XBOX_NONE;
}

void xbox_steer(xbox_control *control, controller *ctl, const xbox_input *input, float vx) {
    if (ctl->state != ST_WALK || ctl->t_state < 1.0f) return;
    const float dead_zone = control->moving ? 0.40f : 0.50f;
    const bool moving = input->right * input->right + input->forward * input->forward > dead_zone * dead_zone;
    const char *why = "";
    if (moving) {
        const float heading = atan2f(-input->right, input->forward);
        const float offset = remainderf(ctl->walk_heading0 + heading - ctl->target_heading, 360.0f * DEG);
        if (fabsf(offset) > 10.5f * DEG)
            ctl_cmd_heading(ctl, roundf(heading / (15.0f * DEG)) * (15.0f * DEG), false, 0.0f, &why);
    }
    if (moving != control->moving) ctl_cmd_set(ctl, moving ? vx : 0.0f, ctl->gait_freq, &why);
    control->moving = moving;
}
