#ifndef BIPED_XBOX_CONTROL_H
#define BIPED_XBOX_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "controller.h"

enum { XBOX_A = 0x01, XBOX_B = 0x02, XBOX_X = 0x08 };
enum { XBOX_INPUT_TIMEOUT_MS = 750 };

typedef struct {
    float right, forward;
    uint8_t buttons;
} xbox_input;

typedef struct {
    xbox_input input;
    uint32_t report_ms, link_generation;
    uint8_t pressed;
    bool radio_ready, pairing, connected, have_report;
} xbox_sample;

typedef enum {
    XBOX_NONE, XBOX_PREPARE, XBOX_COUNTDOWN, XBOX_WALK, XBOX_CANCEL, XBOX_STAND, XBOX_LOST, XBOX_STALE, XBOX_STOP
} xbox_action;

typedef struct {
    uint32_t generation, countdown_ms;
    bool armed, linked, countdown, moving;
} xbox_control;

typedef struct {
    uint32_t changed_ms, pressed_ms;
    bool raw, stable, released, held;
} xbox_start_key;

typedef enum { XBOX_KEY_NONE, XBOX_KEY_SHORT, XBOX_KEY_PAIR } xbox_key_action;

bool xbox_decode(const uint8_t *report, size_t length, xbox_input *input);
bool xbox_input_neutral(const xbox_input *input);
bool xbox_input_live(const xbox_sample *sample, uint32_t now_ms);
xbox_key_action xbox_start_key_step(xbox_start_key *key, bool pressed, uint32_t now_ms);
xbox_action xbox_control_step(xbox_control *control, const xbox_sample *sample, ctl_state state,
                              bool owned, bool can_prepare, uint32_t now_ms, uint32_t delay_ms);
void xbox_steer(xbox_control *control, controller *ctl, const xbox_input *input, float vx);

#endif
