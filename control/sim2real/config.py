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


V3_G2_FLAT_FINAL = "outputs/robot_v3/control/flat_pipeline/g2/iter1_distill_20261216_093146/model.pt"
"""Final g2 flat model: round-1 distillation (round-2 PPO drifted to more roll / tail, a narrower stance and 5 % push falls,
so rounds 2-3 were stopped; control/flat_pipeline/log_robot_v3.md)."""

