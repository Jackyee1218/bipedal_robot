#include "tricks.h"

#include <math.h>
#include <string.h>

#include "tricks_table.h"

#define DEG (3.14159265358979f / 180.0f)
#ifndef PEAK_DEG_S
#define PEAK_DEG_S 60.0f /* moves into the crouch and back: fastest joint */
#endif
#ifndef SWITCH_S
#define SWITCH_S 0.4f    /* shortest way back to the crouch before another trick */
#endif
#ifndef EASE_S
#define EASE_S 0.2f      /* a trick that is left in the middle of a move slows down within this time instead of stopping dead */
#endif
#define SETTLE_S 0.4f    /* holds the last pose, so that the robot is at rest when the stick works again */

const char *trick_name(int id) { return id > TRICK_NONE && id < TRICK_COUNT ? TRICKS[id].name : "NONE"; }

static void move(trick_player *p, const float *now, const float *to, float pitch, float roll, float T) {
    memcpy(p->from, now, sizeof(p->from));
    memcpy(p->to, to, sizeof(p->to));
    memcpy(p->lean_from, p->lean, sizeof(p->lean_from));
    p->lean_to[0] = pitch * DEG;
    p->lean_to[1] = roll * DEG;
    memset(p->brake, 0, sizeof(p->brake));
    memset(p->lean_brake, 0, sizeof(p->lean_brake));
    p->t = 0.0f;
    p->T = T;
}

static float travel_time(const float *a, const float *b, float at_least) {
    float far = 0.0f;
    for (int j = 0; j < NUM_JOINTS; ++j) far = fmaxf(far, fabsf(a[j] - b[j]));
    return fmaxf(at_least, 1.5f * far / (PEAK_DEG_S * DEG)); /* smoothstep peak = 1.5 x distance / T */
}

/* Like move, but from the middle of a trick: goes on with the present speed at first. */
static void leave(trick_player *p, const float *now, const float *to, float at_least) {
    move(p, now, to, 0.0f, 0.0f, travel_time(now, to, at_least));
    memcpy(p->brake, p->vel, sizeof(p->brake));
    memcpy(p->lean_brake, p->lean_vel, sizeof(p->lean_brake));
}

void trick_start(trick_player *p, int id, const float *now, const float *crouch, const float *end) {
    memset(p, 0, sizeof(*p));
    p->id = id;
    p->key = -1;
    memcpy(p->crouch, crouch, sizeof(p->crouch));
    memcpy(p->end, end, sizeof(p->end));
    memcpy(p->pose, now, sizeof(p->pose));
    move(p, now, crouch, 0.0f, 0.0f, travel_time(now, crouch, 0.02f));
}

void trick_cancel(trick_player *p, const float *now) {
    if (p->id == TRICK_NONE || p->cancelled || p->key >= TRICKS[p->id].count) return;
    p->cancelled = true;
    p->wait = false;
    p->key = TRICKS[p->id].count;
    leave(p, now, p->end, 0.6f);
}

void trick_switch(trick_player *p, int id, const float *now) {
    const bool on_the_way = p->key < 0; /* pressed again on the way into the crouch: only the choice changes */
    p->id = id;
    p->key = -1;
    p->cancelled = false;
    p->wait = true;
    if (!on_the_way) leave(p, now, p->crouch, SWITCH_S);
}

bool trick_waiting(const trick_player *p) { return p->id != TRICK_NONE && p->key < 0 && p->wait && p->t >= p->T; }

void trick_go(trick_player *p) { p->wait = false; }

void trick_step(trick_player *p, float dt, float *pose) {
    if (p->id == TRICK_NONE) return;
    const trick_def *trick = &TRICKS[p->id];
    p->t += dt;
    const float x = fminf(p->t / p->T, 1.0f), s = x * x * (3.0f - 2.0f * x);
    const float y = fminf(p->t / EASE_S, 1.0f), slide = p->t * (1.0f - y) * (1.0f - y); /* [s] slope 1 at first, 0 again at EASE_S */
    for (int j = 0; j < NUM_JOINTS; ++j) {
        pose[j] = p->from[j] + s * (p->to[j] - p->from[j]) + slide * p->brake[j];
        p->vel[j] = (pose[j] - p->pose[j]) / dt;
        p->pose[j] = pose[j];
    }
    for (int k = 0; k < 2; ++k) {
        const float before = p->lean[k];
        p->lean[k] = p->lean_from[k] + s * (p->lean_to[k] - p->lean_from[k]) + slide * p->lean_brake[k];
        p->lean_vel[k] = (p->lean[k] - before) / dt;
    }
    if (x < 1.0f || trick_waiting(p)) return;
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
