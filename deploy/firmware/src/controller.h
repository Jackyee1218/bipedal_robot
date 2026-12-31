/* Robot-level state machine (portable C; deploy/README.md step 4, decisions #24):
 *
 *   OFF --INIT--> INIT (slow smoothstep from the current pose to the default stance) --> STAND
 *   STAND: fixed stance (targets = DEFAULT_POS, i.e. action 0); the policy is NOT run, but the observation history
 *          keeps being filled (cmd 0, gait frequency 0, last action 0), exactly as in evaluation/load_analysis/
 *          stand_handover.py, which passed 100 % in simulation.
 *   STAND --WALK vx f--> WALK: the student policy drives all 10 joints, gait clock starts at 0, target heading =
 *          heading at the hand-over.
 *          Models that turn start softly (vx_ramp_ticks) and can stand still inside WALK (ctl_walk_still).
 *   WALK --STAND--> STAND (targets ramp to the stance over STAND_RAMP_S; not tested in simulation yet)
 *   any --STOP / fault--> OFF / FAULT: torque off (the robot is no longer held!)
 *
 * The caller (main_rp2350.c) owns all I/O: it fills ctl_sensors each control period, calls ctl_step, then applies
 * ctl_output (torque enable + goal positions). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "obs.h"
#include "robot_config.h"
#include "tricks.h"

/* Command ranges of the exported model (robot_config.h, from its training config.yaml). Exports made before
   2026-11-24 do not define them: fall back to the student v2ft range. */
#ifndef POLICY_NAME
#define POLICY_NAME "unknown"
#endif
#ifndef CMD_VX_MAX
#define CMD_VX_MIN 0.05f
#define CMD_VX_MAX 0.15f
#define GAIT_FREQ_MIN 1.2f
#define GAIT_FREQ_MAX 2.0f
#define CLEARANCE_MAX 0.035f
#endif

/* Limit of the heading error the policy sees [rad]; exported only for models trained to turn (robot v3 g2t). 0 = no limit and
   no heading commands: the model only holds the heading it started with. */
#ifndef HEADING_ERROR_CLIP
#define HEADING_ERROR_CLIP 0.0f
#endif

typedef enum { ST_OFF = 0, ST_INIT, ST_STAND, ST_WALK, ST_FAULT } ctl_state;

typedef enum {
    KEY_NONE, KEY_PREPARE, KEY_COUNTDOWN, KEY_CANCEL, KEY_WALK, KEY_STAND, KEY_STOP,
} ctl_key_action;

/* Zero-initialize at boot. A stable release is required before accepting the first press. */
typedef struct {
    ctl_state previous_state;
    uint64_t changed_at_us, walk_at_us;
    bool raw_pressed, stable_pressed, released, stopped_walking;
} ctl_keys;

typedef enum {
    FAULT_NONE = 0, FAULT_SENSOR, FAULT_TILT, FAULT_VOLTAGE, FAULT_TEMP, FAULT_TRACKING, FAULT_JOINT_RANGE,
    FAULT_POLICY, FAULT_OVERRUN, FAULT_HOST, FAULT_SERVO_STATUS,
} ctl_fault;

typedef struct {
    bool ok;                     /* every servo and the IMU answered this period */
    float q[NUM_JOINTS];         /* joint angles [rad], model convention */
    float qd[NUM_JOINTS];        /* joint velocities [rad/s] */
    float ang_vel[3];            /* body frame [rad/s], bias removed */
    float gravity[3];            /* body frame unit gravity */
    float heading;               /* [rad] */
    float v_min;                 /* lowest servo voltage [V] */
    int temp_max;                /* hottest servo [C] */
    uint8_t status_or;           /* OR of the servo status bytes */
} ctl_sensors;

typedef struct {
    bool torque;                 /* torque must be enabled on all servos */
    float target[NUM_JOINTS];    /* goal angles [rad] (valid when torque) */
    float raw_target[NUM_JOINTS]; /* policy goal angles [rad] before target rate limiting (valid when policy_ran) */
    bool policy_ran;
} ctl_output;

typedef struct {
    float init_peak_deg_s;       /* INIT smoothstep peak joint speed */
    float init_min_s;
    float stand_ramp_s;          /* WALK -> STAND blend */
    float walk_start_deg_s;      /* target rate limit at WALK entry, 0 disables it */
    uint32_t walk_start_ticks;
    uint32_t walk_rate_ramp_ticks; /* smooth transition between the two positive limits */
    float walk_target_deg_s;     /* target rate limit for the rest of WALK, 0 disables it */
    float tilt_limit_deg;        /* fall test, as in simulation (40 deg) */
    float v_min_stop;            /* [V] */
    int temp_stop;               /* [C] */
    float track_limit_deg;       /* |q - previous target| */
    int track_ticks;             /* consecutive periods over the limit */
    float range_tol_deg;         /* allowed excursion beyond the URDF joint limits */
    int sensor_fail_ticks;
    float cmd_vx_max, freq_min, freq_max;
    float heading_clip;          /* HEADING_ERROR_CLIP */
    uint32_t turn_ramp_ticks;    /* the limit grows from 0 to heading_clip over the first ticks of WALK: a large turn in the very first step made 36 % fall in simulation */
    uint32_t vx_ramp_ticks;      /* models that turn: the speed command grows from 0 over the first ticks of stepping (WALK entry and after ctl_walk_still). g2t8 at once: 4.5 % fell in simulation, over 1 s: 0.2 % */
    float still_in_s, still_out_s; /* ctl_walk_still: time to move to the level crouch and back to the policy */
    float turn_start_deg, turn_done_deg; /* march in place (speed 0) above turn_start until the error is below turn_done */
    /* tricks: accepted after the robot stood calmly for calm_s; every limit below must hold all that time.
     * Angular velocity and tilt are averaged over calm_filter_s, so that one noisy sample does not count as moving. */
    float calm_s, calm_filter_s, calm_gyro_deg_s, calm_tilt_deg, calm_track_deg;
    float calm_forward_deg;      /* forward lean: tighter, all falls after a trick started from robots that leaned forward */
    float trick_v_margin;        /* [V] above v_min_stop */
    int trick_temp_margin;       /* [C] below temp_stop */
    float trick_lean_deg;        /* a trick is broken off when the trunk leans this much more than the trick asks for */
    float switch_calm_s, switch_wait_s; /* switching to another trick: not moving for this long in the crouch in between, given up after the wait */
} ctl_params;

typedef struct {
    ctl_params p;
    ctl_state state;
    ctl_fault fault;
    int fault_joint;
    uint32_t ticks_in_state;
    float t_state;               /* [s] in the current state */
    float init_from[NUM_JOINTS], init_T;
    float ramp_from[NUM_JOINTS], ramp_s; /* start pose and length of the blend into STAND */
    float last_target[NUM_JOINTS];
    bool have_target;
    float last_action[NUM_JOINTS];
    float cmd_vx, gait_freq, clearance;
    float phase, target_heading;
    float walk_heading0;         /* heading at WALK entry, the zero of ctl_cmd_heading */
    bool turning;                /* turning in place towards target_heading: the policy gets speed 0 */
    bool still;                  /* WALK without stepping: gait clock stopped, level crouch (ctl_walk_still) */
    float still_w;               /* 0 = policy targets, 1 = level crouch */
    uint32_t step_ticks;         /* control periods since the robot started to step */
    float vx_now;                /* speed command the policy got this period */
    bool walk_zero_heading_error; /* option for the current WALK command */
    int track_bad, sensor_bad;
    obs_history hist;
    float obs[OBS_DIM];
    float raw_action[NUM_JOINTS];
    bool pending_init, pending_walk, pending_stand, pending_stop;
    float pend_vx, pend_freq, pend_clr;
    trick_player trick;          /* running trick, id 0 = none */
    float trick_lean0[2], trick_lean_due[2]; /* pitch, roll [rad]: measured at its start, averaged change it asks for */
    bool trick_broken;           /* leaned too much: no switching, the robot must stand calmly first */
    float calm_time;             /* [s] standing calmly without interruption */
    const char *calm_why;        /* what interrupted it last */
    float calm_w[3], calm_g[3];  /* averaged angular velocity [rad/s] and gravity direction */
} controller;

void ctl_default_params(ctl_params *p);
void ctl_init(controller *c);
/* Commands (applied at the next ctl_step). Return false with a reason if not allowed in the current state. */
bool ctl_cmd_init(controller *c, const char **why);
bool ctl_cmd_walk(controller *c, float vx, float freq, float clearance, bool zero_heading_error, const char **why);
bool ctl_cmd_set(controller *c, float vx, float freq, const char **why); /* change the command while walking */
/* New direction while walking [rad, left positive]: from the WALK entry heading, or from the current one (relative). Large
   changes are turned in place first, then the robot walks on at cmd_vx. Only for models with HEADING_ERROR_CLIP. */
bool ctl_cmd_heading(controller *c, float angle, bool relative, float current_heading, const char **why);
/* While walking: stop stepping and stand level under policy control, or step again. The caller first sets speed 0. */
void ctl_walk_still(controller *c, bool still);
/* 0..1: how far the soft start of the speed command has come. */
float ctl_soft(const controller *c);
bool ctl_cmd_stand(controller *c, const char **why);
/* Trick TRICK_* while standing: in STAND, or in WALK after ctl_walk_still. Refused (with the reason) unless the robot has been calm
   for p.calm_s. During a trick, asking for another one leaves it: into the crouch, calm for p.switch_calm_s, then the new one.
   While c->trick.id is set, WALK is refused; STAND and STOP work at any time. */
bool ctl_cmd_trick(controller *c, int id, const char **why);
void ctl_trick_cancel(controller *c); /* back to the standing pose within about a second */
void ctl_cmd_stop(controller *c);
ctl_key_action ctl_keys_step(ctl_keys *keys, ctl_state state, bool command_pending, bool pressed,
                             uint64_t now_us, uint64_t countdown_us);
void ctl_host_fault(controller *c, ctl_fault f); /* e.g. USB lost, loop overrun */
/* One control period. dt = actual period [s]. */
void ctl_step(controller *c, const ctl_sensors *s, float dt, ctl_output *out);
const char *ctl_state_name(ctl_state s);
const char *ctl_fault_name(ctl_fault f);
