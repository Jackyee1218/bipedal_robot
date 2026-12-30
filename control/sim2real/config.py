"""Hyper-parameters of the sim-to-real stage. Saved into every run's config.yaml.

Network, BC and evaluation settings are those of ``control/flat_pipeline/config.py`` (imported, not
copied); only what differs is defined here.
"""

from __future__ import annotations

import os
from dataclasses import asdict, dataclass, field


@dataclass
class TeacherCfg:
    """Privileged teacher: PPO on interface v2 (``policy`` = ``critic`` = 55-dim teacher observation)."""

    scenario: str = "dr_rough_gait_train_v1"
    init_checkpoint: str = "outputs/robot_v1/control/flat_pipeline/iter3_distill_20261001_132024/model.pt"
    """03 final model (44 inputs); its first layer is zero-padded to the 55 teacher inputs."""
    norm_stat_steps: int = 50
    """Control steps of the zero-action rollout used to estimate the normaliser statistics of the 11 new inputs."""
    num_envs: int = 4096
    max_iterations: int = 3000
    num_steps_per_env: int = 24
    save_interval: int = 200
    critic_hidden_dims: tuple[int, ...] = (512, 256, 128)
    critic_warmup_iters: int = 50
    init_std: float = 0.2
    override_std: float | None = None
    """Exploration std written into the actor after the checkpoint is loaded (the loaded std replaces ``init_std``: teachers
    v1-v5 and v2ft started from the std stored in their init checkpoint). Robot v3 uses 0.05, see
    ``control/flat_pipeline/log_robot_v3.md`` problem 10."""
    learning_rate: float = 3e-4
    schedule: str = "adaptive"
    desired_kl: float = 0.01
    entropy_coef: float = 0.002
    clip_param: float = 0.2
    gamma: float = 0.99
    lam: float = 0.95
    num_learning_epochs: int = 5
    num_mini_batches: int = 4
    value_loss_coef: float = 1.0
    max_grad_norm: float = 1.0
    push_interval_s: tuple[float, float] = (4.0, 8.0)
    push_speed: float = 0.25
    """User decision 2026-10-06: pushes up to 0.25 m/s."""
    reward_overrides: dict = field(default_factory=lambda: {
        # relaxed gait clock (user decision 2026-10-06): 2.0 in 03 locked the gait to one rhythm
        "gait_contact": 1.0,
        # swing apex vs the clearance command, per touchdown; ~3 touchdowns/s x 20 s x 0.02 s -> up to ~6 per episode
        "clearance": 5.0,
    })
    env_overrides: dict = field(default_factory=lambda: {
        # round 2 (user decision 2026-10-06): heading is observable through the IMU, 0.2 rad (11 deg) let bumps turn the
        # robot by > 10 deg; 0.1 m/s on the speed reward is as wide as the whole command range (14 % overspeed on flat)
        "sigma_heading": 0.1,
        "sigma_vx": 0.05,
    })
    """Env reward settings for training (teacher v1 used the 03 values: sigma_heading 0.2, sigma_vx 0.1)."""
    env_presets: dict = field(default_factory=dict)
    """Extra env overrides selected with ``--env_preset`` (robot v3 fine-tune of 2026-12-15; empty before)."""
    reward_presets: dict = field(default_factory=lambda: {
        # round 5 (user decision 2026-10-06): drop the unobservable, accumulating lateral position penalty (the largest
        # term, -26.7 per episode in teacher v4) and penalise the steady sideways drift the teacher can observe instead;
        # -1000 cost ~-19 per episode in the smoke test (training pushes make large filtered sideways velocities) and would
        # dominate like lateral_deviation did; -300 -> about -5.6 per episode in that state, -1.4 for a steady 0.015 m/s drift
        "obs_lateral": {"lateral_deviation": 0.0, "lateral_vel_avg": -300.0},
    })
    """Extra reward overrides selected with ``--reward_preset`` (teachers v1-v4 used none)."""
    symmetry: bool = False
    """Left-right mirror augmentation + mirror loss in PPO (``core/symmetry.py``; user decision 2026-10-06 against the
    step-to gait of teacher v3). Off for teachers v1-v3 (recorded runs), on from round 4 via ``--symmetry``."""
    mirror_loss_coeff: float = 1.0
    seed: int = 11


@dataclass
class StudentCfg:
    """Deployable student distilled from the teacher with DAgger (interface v2 ``student`` group, 5 x 42 inputs)."""

    scenario: str = "dr_rough_gait_train_v1"
    num_envs: int = 4096
    rounds: int = 120
    """Round 2 (user decision 2026-10-06): 40 -> 120."""
    steps_per_round: int = 100
    """Control steps of every rollout round (2 s); the env keeps running across rounds (episodes continue)."""
    beta_rounds: int = 6
    """The teacher acts with probability beta = 1 - round / beta_rounds (per env and round), then only the student."""
    buffer_steps: int = 4_000_000
    """Aggregated dataset size (oldest samples dropped first)."""
    buffer_device: str = "env"
    """Where the aggregated dataset lives: "env" (the simulation GPU, runs up to robot v2) or "cpu" (pinned host memory;
    robot v3 on the 8 GB desktop GPU, where the 3.4 GB buffer next to the rough-terrain env spilled into shared memory and
    made every round ~12x slower, log_robot_v3.md). Mini-batches are copied to the GPU, so the training is the same."""
    epochs_per_round: int = 2
    batch_size: int = 16384
    lr: float = 1e-3
    lr_min: float = 1e-4
    val_frac: float = 0.05
    push_interval_s: tuple[float, float] = (4.0, 8.0)
    push_speed: float = 0.25
    mirror_augment: bool = False
    """Also store the left-right mirror of every (student observation, teacher action) pair (round 4, ``--symmetry``)."""
    seed: int = 21


@dataclass
class Sim2RealCfg:
    teacher: TeacherCfg = field(default_factory=TeacherCfg)
    student: StudentCfg = field(default_factory=StudentCfg)

    def __post_init__(self):
        """Robot-version profile (``CUSTOM_BIPED_VERSION``, like ``flat_pipeline/config.py``); versions 1-2 keep the
        defaults above, so the recorded v1 / v2 runs stay reproducible."""
        if int(os.environ.get("CUSTOM_BIPED_VERSION", "1")) >= 3:
            apply_v3_profile(self)
            if os.environ.get("BIPED_GAIT", "") == "g2":
                apply_v3_g2_profile(self)

    def to_dict(self) -> dict:
        return asdict(self)


def apply_v3_profile(cfg: Sim2RealCfg) -> None:
    """Robot v3 (2026-12-14, decisions.md #40): a new teacher from the v3 flat model (backlog #31), the v3 command range
    and servo cap, and the v3 flat reward set (``flat_pipeline.config.apply_v3_profile``, applied by ``make_env``) kept
    as it is: the robot v1 sim-to-real overrides that were scaled for robot v1 are not applied on top of it."""
    t, s = cfg.teacher, cfg.student
    t.scenario = s.scenario = "dr_rough_gait_slow_train_v2"
    t.init_checkpoint = "outputs/robot_v3/control/flat_pipeline/iter3_distill_20261214_202609/model.pt"
    t.max_iterations = 1500
    # the v3 distilled actor collapsed in flat PPO at std 0.2 / lr 3e-4 (flat_pipeline/log_robot_v3.md problem 10)
    t.override_std = 0.05
    t.learning_rate = 3e-5
    # relaxed gait clock as for robot v1; the v3 clearance (+10, fixed 20 mm target) replaces the v1 clearance +5
    t.reward_overrides = {"gait_contact": 1.0}
    # v3 keeps sigma_vx 0.03 (0.05 is twice the v3 speed range); heading width as for robot v1
    t.env_overrides = {"sigma_heading": 0.1}
    # v3 already penalises the 3 s filtered lateral velocity (-20000); obs_lateral only drops the lateral position term
    t.reward_presets = {"obs_lateral": {"lateral_deviation": 0.0}}
    s.buffer_device = "cpu"
    # 2026-12-15 fine-tune (log_robot_v3.md): teacher v3 / student v3 walk at 0.85x (DR) and 0.5x (DR + rough) of the
    # command with no falls; exp(-(err/0.03)^2) still pays 0.64 at half of a 0.04 m/s command -> half the width
    t.env_presets = {"tight_vx": {"sigma_vx": 0.015},
                     # 2026-12-15 round 4: the sim2real teachers / students lift the swing foot only 1.6-6 mm (flat3 19.7 mm,
                     # decisions.md #37 wants a high lift); at 2 mm the 8 mm-wide clearance reward is ~0 and has no gradient
                     "tight_vx_lift": {"sigma_vx": 0.015, "gait_var.sigma_clearance": 0.015}}
    # clearance +10 paid at most ~4 per episode (track_vx ~28, gait_contact ~38): DR made a low swing worth more
    t.reward_presets["obs_lateral_lift"] = {"lateral_deviation": 0.0, "clearance": 40.0}
    # 2026-12-15 round 5 (user: retrain against the found deficits): the per-touchdown clearance +40 paid extra steps
    # (round-4 teacher stepped 2.35x the clock with a 7 mm apex). Replace it by the clock-scheduled swing_height profile
    # (per control step) and penalise a capture point outside the stance sole (cp_margin); speed width back to 0.03.
    # Weights from the measured magnitudes (log_robot_v3.md "round 5").
    # Measured per episode in the teacher env (logs/reward_scale_*.log, swing 2.0 / sigma 10 mm, cp -400): swing flat3
    # (20 mm) +17.1, round-2 student (1.6 mm) +11.4, round-4 teacher (shuffle, 7 mm) +16.5 -> sigma 7 mm, weight 3;
    # cp flat3 -62, round 2 -27, round 4 -50 (track_vx +22..24) -> -150 so that single support is not avoided.
    t.reward_presets["obs_lateral_swing_cp"] = {"lateral_deviation": 0.0, "clearance": 0.0, "swing_height": 3.0,
                                                "cp_margin": -150.0}
    t.env_presets["swing_cp"] = {"sigma_swing_height": 0.007}  # sigma_vx stays 0.03 (speed is secondary)
    # round 6 (continues round 5 on all bump levels): the round-5 student ran 11.7 % of the flat time above the rated torque
    # with |tau|max only 0.306 N m, too small an excess for the linear torque_over_rated term -> start it at 0.26 N m.
    t.env_presets["swing_cp_rough"] = {"sigma_swing_height": 0.007, "rated_torque": 0.26}


def apply_v3_g2_profile(cfg: Sim2RealCfg) -> None:
    """Robot v3 gait 2 (``BIPED_GAIT=g2``, decisions.md #42): the round-5 recipe (swing-height profile + capture-point
    margin) on the g2 command range and DR (``dr_rough_gait_fast_train_v3``: friction 0.15-1.0, tail tip 20-65 g, base CoM
    0-30 mm back, firmware ramp, last-action noise), starting from the g2 flat model. Swing apex target 10 mm (g2
    teacher). Runs go to ``outputs/robot_v3/control/sim2real/g2/``."""
    t, s = cfg.teacher, cfg.student
    # v3 DR (tip 20-65 g, shift 0-30 mm): 52-96 % falls; v4 with bumps: the teacher shuffled (log_robot_v3.md 2026-12-16)
    t.scenario = s.scenario = "dr_gait_fast_train_v4"
    t.init_checkpoint = V3_G2_FLAT_FINAL
    # g2 speed range is 0.05 m/s wide (v3: 0.025 -> 0.03), as in the g2 flat profile
    t.env_presets["swing_cp_g2"] = {"sigma_swing_height": 0.007, "swing_height_target": 0.010, "sigma_vx": 0.04}
    # 2026-12-16: with the round-5 preset the g2 flat model scored -40 per episode in the g2 teacher env (torque_over_rated
    # -1.42, cp_margin -0.82, feet_slip -0.80 vs track / alive / swing / gait +1.6 together): living cost more than falling,
    # so PPO shortened the episodes (429 -> 250 steps, falls 71 -> 91 %). The g2 gait balances dynamically (small sway by
    # request), so no capture-point penalty; slip is unavoidable at friction 0.15 and the fast gait runs above rated more
    # often -> both / 3-4. Estimated warm-up net per step about +0.6.
    t.reward_presets["g2"] = {"lateral_deviation": 0.0, "clearance": 0.0, "swing_height": 3.0, "cp_margin": 0.0,
                              "torque_over_rated": -10.0, "feet_slip": -10.0}
    # g2 teacher with preset g2 (teacher_g2_20261216_114507): 4.6 % falls on the curriculum but on flat ground it shuffled
    # (apex 8.4 -> 4.7 mm, slip 2.5 -> 16.9 mm/s, speed 0.73x, 9 % success): slip back to -30 and a stronger, narrower
    # swing-height reward (+5, sigma 5 mm via env preset swing_g2b). Warm-up net per step stays positive (~+0.3).
    t.reward_presets["g2b"] = {**t.reward_presets["g2"], "swing_height": 5.0, "feet_slip": -30.0}
    t.env_presets["swing_g2b"] = {"sigma_swing_height": 0.005, "swing_height_target": 0.010, "sigma_vx": 0.04}
    # g2d (2026-12-16): g2b plus the flat rounds-2/3 roll and tail terms (flat_pipeline V3_G2_REWARDS), for the small-bump teacher
    t.reward_presets["g2d"] = {**t.reward_presets["g2b"], "roll_excess": -20.0, "tail_motion": -10.0}
    t.env_presets["swing_g2d"] = {**t.env_presets["swing_g2b"], "feet_gap_target": 0.019, "tail_pitch_ref": 0.314}
    # g2r (2026-12-18, decisions.md #44): g2b on the measured mass layout / crouch start / pitch zero errors
    # (dr_gait_fast_train_v6) plus a torso pitch limit: g2c leaned 5.6-7 deg forward in sim and fell forward on the robot.
    # pitch_excess -20 (as roll_excess): g2c's 6 deg costs ~0.07 rad x 20 = 1.4 per s (~-28 per 20 s episode vs track_vx ~28).
    t.reward_presets["g2r"] = {**t.reward_presets["g2b"], "pitch_excess": -20.0}
    t.env_presets["swing_g2r"] = {**t.env_presets["swing_g2b"], "pitch_free": 0.035}
    # g2t (2026-12-22, decisions.md #45): g2r plus turning towards a commanded heading (dr_turn_fast_train_v1). heading_progress
    # +10 per rad: 20 deg/s pays 3.5 per s, about the size of the speed + swing terms. Lean limit 2 -> 1 deg: g2r leans 2.2 deg at
    # 0.10 m/s with the measured knee zero error and 3.1 / 4.3 deg at a 30 / 60 deg heading error (g2/long_walk).
    t.reward_presets["g2t"] = {**t.reward_presets["g2r"], "heading_progress": 10.0, "pitch_excess": -30.0}
    # g2t round 2: round 1 turned only 4 deg/s in place and 2.5 x faster to the left; exploration std was 0.03
    t.reward_presets["g2t2"] = {**t.reward_presets["g2t"], "heading_progress": 30.0}
    t.env_presets["swing_g2t"] = {**t.env_presets["swing_g2r"], "pitch_free": 0.0175}
    # g2t3 (2026-12-23): g2t2 tripped the 5.5 V stop in its first turn on the robot (yaw rate 137 deg/s, 7.1 -> 5.4 V). Turn progress
    # pays only up to 1 rad/s, faster yaw and a high summed torque cost.
    t.reward_presets["g2t3"] = {**t.reward_presets["g2t2"], "yaw_rate_excess": -15.0, "effort_peak": -40.0}
    t.env_presets["swing_g2t3"] = {**t.env_presets["swing_g2t"], "heading_progress_cap": 1.0}
    # g2t4 (2026-12-23): g2t3 halved the turning load but also the walking speed (0.45 x the command, g2t2 0.85). The two costs now
    # count only while turning (heading error > 8.6 deg) with slightly higher limits, and tracking the speed pays twice as much.
    t.reward_presets["g2t4"] = {**t.reward_presets["g2t3"], "track_vx": 3.0}
    t.env_presets["swing_g2t4"] = {**t.env_presets["swing_g2t3"], "turn_cost_min_error": 0.15, "yaw_rate_free": 1.1, "effort_peak_free": 1.4}
    # g2t5 (2026-12-23, scenario dr_stick_fast_train_v1): narrower speed reward, because 2 cm/s too slow at 0.10 m/s or 2 cm/s of drift
    # while stepping in place still earned 78 % of track_vx at sigma 0.04 (53 % at 0.025)
    t.env_presets["swing_g2t5"] = {**t.env_presets["swing_g2t4"], "sigma_vx": 0.025}
    # g2t6 (2026-12-23, from teacher_g2t5 model_499): g2t5 turned with 22 % less current but drifted 2.9 cm/s while stepping in place
    # (g2t4 2.0). Averaged speed error -60: 3 cm/s costs 1.8 per s, more than half of track_vx; stuck turn: 0.4 rad costs 1.2 per s.
    t.reward_presets["g2t6"] = {**t.reward_presets["g2t4"], "vx_avg_error": -60.0, "heading_error_abs": -3.0}
    # g2t7 (2026-12-24, reward g2t6, again from teacher_g2t5 model_499): g2t6 cured the drift (0.8 cm/s) but reached only 86 % of the 90 deg
    # turns, all failures above friction 0.6: the fixed torque limit. Limit now 1.4 N m up to friction 0.5, 1.96 at 1.2.
    t.env_presets["swing_g2t7"] = {**t.env_presets["swing_g2t4"], "effort_peak_friction_gain": 0.8}
    # g2t8 (2026-12-24, from teacher_g2t7 model_200): g2t7 fixed drift, speed and turning effort but walked with +-10 deg of torso roll
    # (g2t4 +-4.5) and fell in 1-4 % of the randomised tap / restart tests: the speed terms outweighed roll_excess -20. Now -80;
    # torque limit while turning up to 2.24 N m at friction 1.2, because 3 % of the turns still stopped short.
    t.reward_presets["g2t8"] = {**t.reward_presets["g2t6"], "roll_excess": -80.0}
    t.env_presets["swing_g2t8"] = {**t.env_presets["swing_g2t7"], "effort_peak_friction_gain": 1.2}
    # g2u (2026-12-30, scenario real_stick_train_v1, student fine-tuning with teacher_ppo.py --actor_obs student): steer-v1 shook on the
    # robot. cycle_change: g2t8 pays 1.25 per s, g2r 0.15 (counted 27 % of the time). In this harder scenario g2t8 earned -1.5 per s, so
    # falling early would have paid: alive 0.5 -> 5 and a fall costs 5 instead of 0.4 (with alive 3 the smoke run was still at -2 per s).
    t.reward_presets["g2u1"] = {**t.reward_presets["g2t8"], "cycle_change": -150.0, "target_accel": -60.0, "alive": 5.0,
                                "termination": -250.0}
    # g2u1 (300 iterations) walked evenly (irregular 2.3 -> 0.95 deg) but at 1.4 cm/s and hardly turned: in the harder scenario the torque
    # limit while turning, the slip and the evenness terms cost more than speed and turning paid. g2u2 on real_stick_train_v2 rebalances.
    t.reward_presets["g2u2"] = {**t.reward_presets["g2u1"], "cycle_change": -60.0, "target_accel": -20.0, "alive": 3.0, "track_vx": 4.0,
                                "heading_progress": 40.0, "effort_peak": -15.0, "feet_slip": -15.0}
    t.env_presets["swing_g2u2"] = {**t.env_presets["swing_g2t8"], "effort_peak_free": 1.6, "sigma_vx": 0.05}
    # g2u3 (from g2u2 model_299, real_stick_train_v3): speed 6.9 -> 5.3 cm/s was the only loss of g2u2 against g2t8
    t.reward_presets["g2u3"] = {**t.reward_presets["g2u2"], "vx_avg_error": -110.0, "cycle_change": -100.0}
    # g2u4 (real_stick_train_v4): g2u2 walks 5 cm/s in every condition, so the rewards chose it. Speed pays more, lean is free up to 2 deg.
    t.reward_presets["g2u4"] = {**t.reward_presets["g2u3"], "track_vx": 6.0}
    t.env_presets["swing_g2u4"] = {**t.env_presets["swing_g2u2"], "pitch_free": 0.035}
    # g2u6 (real_stick_train_v5): no pay for correcting heading errors below 6 deg (the robot swings at 1 Hz through that loop), and a
    # linear speed term: the 1 s average gave no clear credit, raising its weight did nothing (g2u2-g2u5 stay at 5-6 cm/s).
    t.reward_presets["g2u6"] = {**t.reward_presets["g2u4"], "vx_avg_error": -60.0, "vx_progress": 80.0}
    t.env_presets["swing_g2u6"] = {**t.env_presets["swing_g2u4"], "heading_progress_deadband": 0.105}
    # g2u7: g2u6 beats g2t8 in everything but the supply current (walking p99.5 1.69 A against 1.39 A in real_stick_v2, hip push after
    # touchdown), and turns 90 deg in 2.3 s, faster than needed.
    t.reward_presets["g2u7"] = {**t.reward_presets["g2u6"], "supply_current": -20.0, "heading_progress": 25.0, "termination": -400.0}
    # g2u8: g2u7 drew less but turned at 12 instead of 21 deg/s (stick, flat). Turning pays as before; the current counts from 0.25 A
    # (flat walking peaks at 0.4 A, g2t8 0.27 A) and target jumps cost more (the hip push after touchdown).
    t.reward_presets["g2u8"] = {**t.reward_presets["g2u7"], "heading_progress": 40.0, "supply_current": -25.0, "target_accel": -80.0}
    t.env_presets["swing_g2u8"] = {**t.env_presets["swing_g2u6"], "supply_current_free": 0.25}
    # g2u10: g2u6-g2u9 "marched" with both soles on the ground (clearance 0.0 mm; g2r 8.0, g2t8 3.7): standing still still earned
    # 35-40 % of swing_height and none of the penalties. On a plane they could therefore hardly turn. swing_lift pays every new mm
    # of a swing up to 7 mm, whenever it comes (a clocked version charged g2r two thirds of what shuffling cost: 90 ms of servo lag).
    t.reward_presets["g2u10"] = {**t.reward_presets["g2u8"], "swing_lift": 400.0}
    # g2u12: g2u11 lifts its feet but turned slower and slower (left 7, right 14 deg/s; g2t8 21/19): a slow turn earned the same
    # heading_progress and cost only 1.3/s. heading_error_far charges the time spent more than 6 deg off (use --mirror_coeff 10).
    t.reward_presets["g2u12"] = {**t.reward_presets["g2u10"], "heading_error_far": -12.0, "swing_lift": 300.0}
    # g2u13: on a grippy plane turning like g2t8 earned 5.5/s more than turning like g2u12, but only 1/s with the training noise of 0.08:
    # train with --std 0.05, pay more for turning, and ask for 5 mm of foot lift instead of 7 (fast turns keep the soles close to the ground).
    t.reward_presets["g2u13"] = {**t.reward_presets["g2u12"], "heading_progress": 60.0, "vx_progress": 100.0, "swing_lift": 400.0}
    t.env_presets["swing_g2u13"] = {**t.env_presets["swing_g2u8"], "swing_lift_target": 0.005}
    # g2u14: g2u13 turns 22 deg/s both ways and walks 7.4 cm/s; less 1 Hz tail swing (1.7 deg, g2u12 0.5) and less current on grippy planes
    # (turn peak 0.46 A, g2t8 0.32).
    t.reward_presets["g2u14"] = {**t.reward_presets["g2u13"], "cycle_change": -160.0, "supply_current": -40.0}
    # g2u15: replaying the shaking g2t8 log with the tail following the model's own targets: 1 Hz tail yaw g2t8 6.7 / 5.4, g2u14 3.3 / 2.5,
    # g2r 2.2 / 0.5 deg. The squared cycle_change is weak at a few degrees; tail_change is linear. More pay for speed (g2u14 lost 1 cm/s).
    t.reward_presets["g2u15"] = {**t.reward_presets["g2u14"], "tail_change": -50.0, "vx_progress": 130.0, "supply_current": -35.0}
    # g2u16: fewer falls when the body is shaken (scenario real_stick_train_v8), starting from the mean of g2u14 / g2u15 checkpoints.
    # Also less forward lean: they walk leaning 4 deg forward (g2t8 0.6), pitch_free 2 deg left most of it free.
    t.reward_presets["g2u16"] = {**t.reward_presets["g2u15"], "termination": -1000.0, "pitch_excess": -60.0,
                                    "feet_slip_straight": -60.0, "swing_lift": 400.0}
    # ... and their stance feet slide 9-11 mm per step on a plane (g2t8 2.9, g2r 1.1). Lift target back to 7 mm: with realistic errors
    # 10-13 % of the steps stayed under 3 mm (g2t8 58-88 %).
    t.env_presets["swing_g2u16"] = {**t.env_presets["swing_g2u13"], "pitch_free": 0.0175, "swing_lift_target": 0.007}
    # g2u17: g2u16 stopped turns in place 3-6 deg short (45 deg reached 56 %): feet_slip_straight also charged the last 8.6 deg of a turn.
    # Now it counts only with a forward command. Less current and more speed (g2u16: 1.04 A p99 and 5.9 cm/s, avg1415 0.92 A and 6.15).
    t.reward_presets["g2u17"] = {**t.reward_presets["g2u16"], "swing_lift": 300.0, "supply_current": -50.0, "vx_progress": 160.0}
    t.env_presets["swing_g2u17"] = {**t.env_presets["swing_g2u16"], "feet_slip_straight_min_cmd": 0.02}
    # g2u18: g2u17 was worse (45 deg reached 28 %, with the knees 3.5 deg off zero it stops > 10 deg short): the last 6 deg paid nothing and
    # current cost more. Turns now pay down to 3 deg. Starts from the mean of avg1415 / g2u16 / g2u17 (45 deg 74 %, current 0.91 A).
    t.reward_presets["g2u18"] = {**t.reward_presets["g2u17"], "swing_lift": 400.0, "supply_current": -40.0, "tail_change": -60.0}
    t.env_presets["swing_g2u18"] = {**t.env_presets["swing_g2u17"], "heading_progress_deadband": 0.05}
    # g2u19 (real_stick_train_v9, from the mean of g2u18): avg18 passed only 88 % of flat_fast_v4 (speed within 25 %; needed 95 %) and 63 % of
    # dr_fast_v5 (g2t8 100 / 93). It crouches until the ankles reach their 60 deg range for 40 % of the gait, so the hips swing 17 deg
    # instead of 26 and the steps are short; it also stands on the edge of its soles.
    t.reward_presets["g2u19"] = {**t.reward_presets["g2u18"], "joint_limits": -100.0, "sole_tilt": -50.0, "track_vx": 8.0, "vx_progress": 200.0}
    t.env_presets["swing_g2u19"] = {**t.env_presets["swing_g2u18"]}
    # g2u20 (real_stick_train_v10, from 0.3 g2t8 + 0.7 g2u19): the ankles are free again (39 -> 4 % of the gait) but g2u19 still walks 6.9 cm/s;
    # on a clean plane it earns as much as g2t8 (31 / 33 per s). The mix passes 100 % of flat_fast_v4 and 87 % of dr_fast_v5, with more
    # 1 Hz tail (1.0 deg) and falls (1.8 / 4.7 %) than g2u19 (0.5; 1.1 / 3.0): those terms go up again together with the speed.
    t.reward_presets["g2u20"] = {**t.reward_presets["g2u19"], "vx_progress": 240.0, "roll_excess": -120.0, "sole_tilt": -80.0, "tail_change": -80.0}
    t.env_presets["swing_g2u20"] = {**t.env_presets["swing_g2u19"]}
    # g2u21 (real_stick_train_v10, from the mean of g2u20 600-799): gate 100 / 94 %, 1 Hz tail 0.4 deg, but turns in place stop short again
    # (45 deg reached 49 %; the firmware walks on only below 10 deg). While turning, sole_tilt and tail_change cost 3.7 per s and resting 10 deg
    # off costs 1.5: the sole term now needs a forward command and the time spent off the target costs twice as much.
    t.reward_presets["g2u21"] = {**t.reward_presets["g2u20"], "heading_error_far": -24.0, "tail_change": -65.0}
    t.env_presets["swing_g2u21"] = {**t.env_presets["swing_g2u20"], "sole_tilt_min_cmd": 0.02}


V3_G2_FLAT_FINAL = "outputs/robot_v3/control/flat_pipeline/g2/iter1_distill_20261216_093146/model.pt"
"""Final g2 flat model: round-1 distillation (round-2 PPO drifted to more roll / tail, a narrower stance and 5 % push falls,
so rounds 2-3 were stopped; control/flat_pipeline/log_robot_v3.md)."""

