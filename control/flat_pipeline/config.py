"""Hyper-parameters of the training pipeline (collect -> BC -> PPO -> filter -> distill), robot-agnostic.

Experiment 2 copy of ``archive/exp1_reference/training_pipeline/config.py``. Changes: robot ``custom_biped`` / ``exp2``,
teacher parameters of robot v1, absolute exploration noise for distillation rollouts (experiment 1 lesson),
lighter training pushes (0.1 m/s, user decision 2026-10-01), ``env_overrides`` for env settings shared by every
stage (gait-clock window measured on this teacher), and provisional filter thresholds (decided after the
iteration 1 statistics, user decision 2026-10-01).

Every stage script saves the config it used (``config.yaml``) into its run folder. The robot is
selected by ``PipelineCfg.robot`` and only reaches the code through ``core/robots``.
"""

from __future__ import annotations

import os
from dataclasses import asdict, dataclass, field


@dataclass
class ActorCfg:
    """MLP policy shared by BC and PPO (must match exactly so BC weights load into the rsl_rl actor)."""

    hidden_dims: tuple[int, ...] = (512, 256, 128)
    activation: str = "elu"
    obs_normalization: bool = True
    """rsl_rl ``EmpiricalNormalization``; BC sets it from the dataset statistics and PPO keeps it frozen."""
    init_std: float = 0.2
    """Action std written into the BC checkpoint = initial PPO exploration std [normalised action units;
    x ACTION_SCALE = 0.05 rad]. Small so that PPO does not destroy the cloned gait."""


@dataclass
class CollectCfg:
    """Teacher / policy rollouts saved as HDF5."""

    num_envs: int = 4096
    """One complete episode per env (about 4 M steps with 20 s episodes)."""
    episode_s: float = 20.0
    exec_noise_std: float = 0.05
    """Gaussian noise added to the *executed* action (normalised units) while the label stays the clean
    action (DART-style): the dataset then contains the teacher's corrections from slightly perturbed states.
    Measured on 256 episodes: noise 0 / 0.05 / 0.1 -> success 96 / 86 / 55 %, no falls in any case (the noise
    adds short foot bounces, i.e. extra steps, which raise the distance bound)."""
    teacher_params: str = "control/rule_based/params/robot_v1_cem1_best.json"
    """Gait parameters of the rule-based teacher, relative to the project root."""
    seed: int = 1


@dataclass
class BCCfg:
    epochs: int = 60
    batch_size: int = 8192
    lr: float = 1e-3
    lr_min: float = 1e-5
    """Cosine decay target."""
    weight_decay: float = 0.0
    val_frac: float = 0.1
    """Fraction of *episodes* held out for validation (split by episode, never by step)."""
    loss: str = "mse"
    eval_episodes: int = 100
    """Rollout check in simulation after training (same fixed evaluation set as every stage)."""
    seed: int = 2


@dataclass
class PPOCfg:
    """rsl_rl OnPolicyRunner settings (converted to ``RslRlOnPolicyRunnerCfg`` in ``ppo.py``)."""

    num_envs: int = 4096
    max_iterations: int = 1500
    num_steps_per_env: int = 24
    save_interval: int = 100
    critic_hidden_dims: tuple[int, ...] = (512, 256, 128)
    critic_warmup_iters: int = 50
    """Iterations with the actor frozen so the fresh critic can fit the returns of the cloned policy
    before the policy gradient starts (otherwise random advantages destroy the BC initialisation)."""
    init_std: float | None = None
    """Exploration std set on the loaded actor before training [normalised action units]; None keeps the std stored in
    the checkpoint (``ActorCfg.init_std`` = 0.2). Robot v3 uses 0.05 (= the DART / rollout noise): with 0.2 the
    distilled v3 policies fell in 88-98 % of the warm-up episodes and collapsed to 100 % falls right after the actor
    was unfrozen, so PPO relearned a gait almost from scratch (log_robot_v3.md, problem 10)."""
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
    push_speed: float = 0.1
    """Light pushes during training (user decision 2026-10-01: 0.1 m/s for the 0.7 kg robot; experiment 1
    used 0.2 m/s on 28 kg); evaluation has no pushes."""
    init_at_random_ep_len: bool = True
    seed: int = 3


@dataclass
class FilterCfg:
    """Self-distillation filter (thresholds decided with the user after the iteration 1 statistics). Per iteration values are
    indexed by iteration number - 1."""

    rollout_envs: int = 4096
    rollout_noise_std: float = 0.05
    """Executed action = mean + N(0, rollout_noise_std^2) in normalised units (absolute, same as the teacher's
    DART noise); the label is the policy mean. Experiment 1 scaled the noise by the policy std, which had
    shrunk to ~0.015 at the end of PPO, so its distillation data had almost no corrective examples."""
    max_lateral_m: tuple[float, ...] = (0.05, 0.05, 0.04)
    """Per iteration; the user decides each round's value after its ``--stats_only`` report (2026-10-01).
    Iteration 1: 0.05 m (45 % of the PPO rollouts pass; teacher 0.019 m on average, experiment 1 used 0.15 m).
    Iteration 2: 0.05 m (44 % pass). Iteration 3: 0.04 m (36 % pass; user 2026-10-01)."""
    max_heading_deg: float = 10.0
    max_speed_err_frac: float = 0.25
    max_torque_sat_frac: float = 0.05
    min_steps: int = 10
    distance_coef: float = 0.8
    top_frac_per_bin: float = 0.5
    """Keep the best fraction (by episode return) inside each command bin."""
    cmd_bins: int = 3
    prev_mix_frac: float = 0.2
    """Share of the previous round's data mixed into the distillation set."""
    stop_if_kept_below: float = 0.30
    """Stop and discuss with the user if fewer episodes survive (user rule)."""


@dataclass
class EvalCfg:
    """Fixed evaluation set used by every stage (same as the rule-based evaluation)."""

    episodes: int = 100
    episode_s: float = 20.0
    seed: int = 42
    push_speed: float = 0.15
    """Same as the rule-based push test of robot v1."""
    push_times_s: tuple[float, ...] = (5.0, 10.0, 15.0)
    video_speeds: tuple[float, ...] = (0.06, 0.10, 0.14)
    """Slow / medium / fast commands of the evaluation videos [m/s] (same as the rule-based videos)."""
    video_freq: float = 1.6
    gait_quality: bool = False
    """Add ``simulation/gait_quality.py`` metrics (foot gap, swing apex, sole tilt, servo margins) to ``stats.json``
    (robot v3 profile; off keeps the robot v1 stats)."""


@dataclass
class PipelineCfg:
    robot: str = "custom_biped"
    exp: str = "exp2"
    actor: ActorCfg = field(default_factory=ActorCfg)
    collect: CollectCfg = field(default_factory=CollectCfg)
    bc: BCCfg = field(default_factory=BCCfg)
    ppo: PPOCfg = field(default_factory=PPOCfg)
    filter: FilterCfg = field(default_factory=FilterCfg)
    eval: EvalCfg = field(default_factory=EvalCfg)
    scenario: str | None = None
    """Named scenario (``simulation/env/scenarios.py``) applied before ``env_overrides``; None = the 03 environment."""
    env_overrides: dict = field(default_factory=lambda: {
        # gait-clock reward window, measured on the robot v1 teacher (measure_gait.py, see README)
        "gait_swing_start": 0.05,  # iter0_gait_20261001_093020: P(air) > 0.5 for leg phase 0.05-0.50
        "gait_swing_frac": 0.45,
    })
    """``BipedWalkEnvCfg`` fields set for every stage (collect, BC eval, PPO, evaluation) so that rewards and
    episode statistics are identical everywhere."""
    reward_overrides: dict = field(default_factory=lambda: {
        # torque [N^2 m^2]: experiment 1 used -2e-4 for 10-80 N m joints; the v1 servos give ~100x smaller torques,
        # so -2e-4 cost the teacher only -0.0008 per episode. -0.7 restores the experiment 1 magnitude (teacher
        # about -2.8 per 20 s episode, experiment 1 teacher -2.7).
        "torque": -0.7,
        # lateral_deviation stays at -40: -400 (with sigma_heading 0.05) was tried on 2026-10-01 (iter1_ppo_lat) and made
        # things worse; the policy cannot observe its lateral offset, so a larger weight only adds return noise.
    })
    """``RewardWeightsCfg`` weights changed for this robot (logic unchanged; see the README table)."""

    def __post_init__(self):
        """Robot-version profile (``CUSTOM_BIPED_VERSION``, same switch as ``core/robots/custom_biped.py``); version 1
        keeps every default above, so the recorded robot v1 runs stay reproducible."""
        version = int(os.environ.get("CUSTOM_BIPED_VERSION", "1"))
        self.robot_version = version
        if version >= 3:
            apply_v3_profile(self)
            if os.environ.get("BIPED_GAIT", "") == "g2":
                apply_v3_g2_profile(self)

    def to_dict(self) -> dict:
        return asdict(self)


def apply_v3_profile(cfg: PipelineCfg) -> None:
    """Robot v3 (2026-12-14): lean teacher, command range of ``decisions.md`` #39, rewards that keep the teacher's gait
    qualities (20 mm swing apex, 20 mm foot gap, servo speed and torque margins). Values and their measurements: see the
    README section "robot v3"."""
    cfg.collect.teacher_params = "control/rule_based/params/robot_v3_lean1_best.json"
    cfg.ppo.init_std = 0.05
    cfg.ppo.learning_rate = 3e-5
    cfg.scenario = "flat_slow_v2"  # 0.9-1.1 Hz, 0.03-0.055 m/s, servo speed cap 5.2 rad/s
    cfg.env_overrides = {
        # gait-clock reward window measured on the v3 teacher (measure_gait.py, README "robot v3")
        "gait_swing_start": V3_GAIT_WINDOW[0],
        "gait_swing_frac": V3_GAIT_WINDOW[1],
        "clearance_target": 0.020,  # teacher apex 20 mm; reward only, not an input (decisions.md #37)
        # the robot v1 width 0.1 m/s is four times the whole v3 speed range (0.025 m/s): track_vx was ~28 / 30 per episode
        # whatever the speed error; teacher overshoot 0.006 m/s -> exp(-(0.006/0.03)^2) = 0.96
        "sigma_vx": 0.03,
        # PPO round 2 narrowed the stance to a 9.5 mm minimum sole gap (teacher 19.4, round 1 18.0) where the 10 mm target
        # costs nothing; the v3 hardware widened the stance on purpose (robot v2 feet collided).
        "feet_gap_target": 0.016,
        "lateral_vel_tau": 3.0,
    }
    cfg.reward_overrides = {**cfg.reward_overrides, **V3_REWARDS}
    cfg.eval.video_speeds = (0.03, 0.045, 0.055)
    cfg.eval.video_freq = 1.0
    cfg.eval.gait_quality = True


V3_GAIT_WINDOW: tuple[float, float] = (0.025, 0.375)
"""(gait_swing_start, gait_swing_frac) for robot v3: measure_gait.py on the lean teacher (iter0_gait_20261214_041513,
both feet 0.025-0.400 of their leg phase)."""
V3_REWARDS: dict = {
    # teacher (iter0_collect_20261214_041642, DART noise 0.05) per 20 s episode with these weights: clearance +3.66 of 4.0,
    # feet_gap 0, torque_over_rated -0.92, joint_vel_near_cap -0.16 (track_vx +27.9, gait_contact +38.0, torque -2.58).
    # Scale: feet touching for a whole episode costs -10 (same order as alive), a joint 0.1 N m over rated half the time -10.
    "clearance": 10.0,
    # feet_gap: -50 with a 10 mm target until round 2; round 3 uses a 16 mm target (env_overrides) and -500. Per episode
    # at 16 mm / -500 (iter9_collect_gapcheck_*): teacher -0.02, distill1 -0.10, distill2 (9.4 mm min gap) -5.0.
    "feet_gap": -500.0,
    # round 3 retry: the first round-3 PPO widened the stance (gap 9.4 -> 19.6 mm) but paid with lateral drift (p50 0.020 ->
    # 0.064 m) and 6 % of the time over rated torque; per episode it gave up lateral -0.9, heading -0.6, over-rated -0.6 to
    # save feet_gap 5.0. The policy cannot observe its lateral offset (see lateral_deviation above), so the drift is
    # penalised through the observable 1 s filtered lateral velocity (control/sim2real obs_lateral). Per episode at -6000
    # (iter9_collect_latcheck_*): teacher -2.75, distill2 -5.8, first ppo3 -9.7. torque_over_rated -10 -> -30: teacher -2.7,
    # distill2 -5.1, first ppo3 -10.6.
    "lateral_vel_avg": -20000.0,
    "torque_over_rated": -30.0,
    "joint_vel_near_cap": -5.0,
    # added after PPO round 2 (2026-12-14): it slid / rocked the stance feet (q_slip 36 mm/s vs teacher 6) to cut torso roll,
    # gaining ~1.2 (orientation +0.4, torque_over_rated +0.7). Per episode at -40: teacher -4.7, ppo1 -6.6, ppo2 -11.9.
    "feet_slip": -40.0,
}
"""Robot v3 reward weights on top of the robot v1 overrides; set from the teacher's per-episode magnitudes."""


def apply_v3_g2_profile(cfg: PipelineCfg) -> None:
    """Robot v3 gait 2 (``BIPED_GAIT=g2``, decisions.md #42, 2026-12-16): on top of the v3 profile, the g2 teacher, the
    1.5-2.0 Hz / 0.05-0.10 m/s command range with the measured mass layout, latency and firmware ramp (``flat_fast_v3``),
    its gait-clock window and swing apex. Runs go to ``outputs/robot_v3/control/flat_pipeline/g2/``."""
    cfg.collect.teacher_params = "control/rule_based/params/robot_v3_g2_best.json"
    cfg.scenario = "flat_fast_v3"
    cfg.env_overrides = {
        **cfg.env_overrides,
        "gait_swing_start": V3_G2_GAIT_WINDOW[0],
        "gait_swing_frac": V3_G2_GAIT_WINDOW[1],
        "clearance_target": 0.010,  # g2 teacher apex 10.1 mm (eval_g2_20261216_080726)
        # speed range 0.05 m/s wide (v3: 0.025 -> sigma 0.03)
        "sigma_vx": 0.04,
        # rounds 2-3 (2026-12-16): the first PPO round 2 narrowed the stance to 16.1 mm (teacher >= 20, round 1 19.9), right at
        # the v3 16 mm target where feet_gap costs nothing; the tail term measures around the teacher's 0.314 rad pitch offset
        "feet_gap_target": 0.019,
        "tail_pitch_ref": 0.314,
    }
    # rounds 2-3 (2026-12-16): the first PPO round 2 (iter2_ppo_20261216_*) grew the torso roll 3.9 -> 5.4 deg and the tail
    # swing 11.9 -> 14.5 deg against the small-sway / small-tail request; no reward term covered either. Weights from the
    # per-episode magnitudes (iter9_eval_calib_*, log_robot_v3.md g2).
    cfg.reward_overrides = {**cfg.reward_overrides, **V3_G2_REWARDS}
    cfg.eval.video_speeds = (0.05, 0.075, 0.10)
    cfg.eval.video_freq = 1.75


V3_G2_REWARDS: dict = {"roll_excess": -20.0, "tail_motion": -10.0}
"""Robot v3 gait 2 reward terms on top of ``V3_REWARDS`` (rounds 2-3)."""
V3_G2_GAIT_WINDOW: tuple[float, float] = (0.075, 0.35)
"""(gait_swing_start, gait_swing_frac) for robot v3 gait 2: measure_gait.py on the g2 teacher (g2/iter0_gait_20261216_081922,
both feet 0.075-0.425 of their leg phase)."""

