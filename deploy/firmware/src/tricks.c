#include "tricks.h"

#include <math.h>
#include <string.h>

#include "tricks_table.h"

#define DEG (3.14159265358979f / 180.0f)
#define PEAK_DEG_S 60.0f /* moves into the crouch and back: fastest joint */
#define SETTLE_S 0.4f    /* holds the last pose, so that the robot is at rest when the stick works again */

const char *trick_name(int id) { return id > TRICK_NONE && id < TRICK_COUNT ? TRICKS[id].name : "NONE"; }

static void move(trick_player *p, const float *now, const float *to, float pitch, float roll, float T) {
    memcpy(p->from, now, sizeof(p->from));
    memcpy(p->to, to, sizeof(p->to));
    memcpy(p->lean_from, p->lean, sizeof(p->lean_from));
    p->lean_to[0] = pitch * DEG;
    p->lean_to[1] = roll * DEG;
    p->t = 0.0f;
    p->T = T;
}

static float travel_time(const float *a, const float *b, float at_least) {
    float far = 0.0f;
    for (int j = 0; j < NUM_JOINTS; ++j) far = fmaxf(far, fabsf(a[j] - b[j]));
    return fmaxf(at_least, 1.5f * far / (PEAK_DEG_S * DEG)); /* smoothstep peak = 1.5 x distance / T */
}

void trick_start(trick_player *p, int id, const float *now, const float *crouch, const float *end) {
    memset(p, 0, sizeof(*p));
    p->id = id;
    p->key = -1;
    memcpy(p->end, end, sizeof(p->end));
    move(p, now, crouch, 0.0f, 0.0f, travel_time(now, crouch, 0.02f));
}

void trick_cancel(trick_player *p, const float *now) {
    if (p->id == TRICK_NONE || p->cancelled || p->key >= TRICKS[p->id].count) return;
    p->cancelled = true;
    p->key = TRICKS[p->id].count;
    move(p, now, p->end, 0.0f, 0.0f, travel_time(now, p->end, 0.6f));
}

void trick_step(trick_player *p, float dt, float *pose) {
    if (p->id == TRICK_NONE) return;
    const trick_def *trick = &TRICKS[p->id];
    p->t += dt;
    const float x = fminf(p->t / p->T, 1.0f), s = x * x * (3.0f - 2.0f * x);
    for (int j = 0; j < NUM_JOINTS; ++j) pose[j] = p->from[j] + s * (p->to[j] - p->from[j]);
    for (int k = 0; k < 2; ++k) p->lean[k] = p->lean_from[k] + s * (p->lean_to[k] - p->lean_from[k]);
    if (x < 1.0f) return;
    if (++p->key < trick->count) {
        const trick_key *key = &trick->keys[p->key];
        float to[NUM_JOINTS];
        for (int j = 0; j < NUM_JOINTS; ++j) to[j] = 0.1f * DEG * (float)key->deg10[j];
        move(p, pose, to, key->pitch, key->roll, 0.001f * (float)key->ms);
    } else if (p->key == trick->count) {
        move(p, pose, p->end, 0.0f, 0.0f, travel_time(pose, p->end, 0.02f));
    } else if (p->key == trick->count + 1) {
        move(p, pose, p->end, 0.0f, 0.0f, SETTLE_S);
    } else {
        p->id = TRICK_NONE;
    }
}
