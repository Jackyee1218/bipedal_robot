"""Configuration of the straight-walking environment (robot-agnostic, robot chosen by name).

Ported from ``archive/exp1_reference/shared/env`` (experiment 1). Fields whose value depends on the robot's size default to
None and are filled from the robot module's ``ENV_DEFAULTS`` in ``__post_init__``; an explicit value set by a
script is kept."""

from __future__ import annotations

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnvCfg, ViewerCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils.configclass import configclass

from core import interface as itf
from core.robots import get_robot


@configclass
class RewardWeightsCfg:
    """Reward weights (initial values; tuned in the PPO phase). Each term is multiplied by ``step_dt``."""

    track_vx: float = 1.5
    """exp(-((v_fwd - cmd_vx) / sigma_vx)^2)"""
    track_heading: float = 0.5
    """exp(-(heading_error / sigma_heading)^2)"""
    lateral_vel: float = -1.0
    """v_lateral^2 [m^2/s^2]"""
    lateral_deviation: float = -40.0
    """lateral offset from the straight line^2 [m^2]; -10 -> -40 on 2026-09-23 (user decision): with -10 the
    iteration-2 PPO let slow commands drift sideways (median max offset 0.30 m, only ~2.5 reward lost per episode)."""
    orientation: float = -2.0
    """|projected_gravity_xy|^2"""
    base_height: float = -20.0
    """(com_z - nominal)^2 [m^2]"""
    alive: float = 0.5
    termination: float = -20.0
    """applied once per control step while terminated by a fall (i.e. once per fall)"""
    torque: float = -2.0e-4
    """sum tau^2 [N^2 m^2]"""
    action_rate: float = -0.01
    """sum (a_t - a_{t-1})^2"""
    joint_limits: float = -2.0
    """sum of soft joint limit violations [rad]"""
    feet_air_time: float = 1.0
    """sum over touchdowns of (air_time - target_air_time) [s]"""
    contact_force: float = -1.0e-3
    """sum max(|F_foot| - contact_force_limit, 0) [N]"""
    lateral_vel_avg: float = 0.0
    """(lateral velocity low-pass filtered with ``lateral_vel_tau``)^2 [m^2/s^2]: penalises a steady sideways drift but not
    the step-to-step sway; observable by the privileged teacher (control/sim2real round 5, replaces ``lateral_deviation``,
    which penalises an unobservable, accumulating position). 0 keeps the 03 reward."""
    clearance: float = 0.0
    """per touchdown exp(-((swing apex - commanded clearance) / sigma)^2); used only with ``gait_var.clearance_range``
    (control/sim2real). 0 keeps the 03 reward."""
    feet_gap: float = 0.0
    """max(feet_gap_target - lateral gap between the two soles, 0) [m] (robot v3: keep the teacher's stance width, the robot
    v2 student stepped onto its own foot). Only computed when weighted; 0 keeps the 03 reward."""
    feet_slip: float = 0.0
    """Sum over feet in contact of the sole-centre horizontal speed [m/s] (robot v3: PPO round 2 learned to slide / pivot the
    stance foot, 36 mm/s vs the teacher's 6 mm/s; only computed when weighted)."""
    torque_over_rated: float = 0.0
    """sum over joints of max(|tau| - rated_torque, 0) [N m] (robot v3: servo heating). Only computed when weighted."""
    joint_vel_near_cap: float = 0.0
    """sum over joints of max(|qd| / cap - 0.8, 0) (cap = ``dr.actuator_velocity_limit`` or the robot's velocity limit;
    robot v3: margin for a sagging supply). Only computed when weighted."""
    swing_height: float = 0.0
    """sum over feet inside their gait-clock swing window of exp(-((foot height over the other foot - h(s)) / sigma)^2),
    h(s) = ``swing_height_target`` * sin(pi s), s = progress through the window (robot v3 sim2real round 5, 2026-12-15:
    replaces the per-touchdown ``clearance``, which paid extra steps -> shuffling). Per control step, so extra steps do
    not pay. Only computed when weighted; 0 keeps the 03 reward."""
    cp_margin: float = 0.0
    """in single support, min(max(``cp_margin_target`` - margin, 0), 0.05) [m]; margin = lateral distance of the
    capture point xi = CoM + v_CoM sqrt(z/g) (whole body) inside the inner edge of the stance sole (as ``q_liftoff_margin``
    in simulation/gait_quality.py; robot v3 round 5: shift the weight over the stance foot before lifting). Only
    computed when weighted (negative weight = penalty)."""
    roll_excess: float = 0.0
    """max(|torso roll| - ``roll_free``, 0) [rad] (robot v3 gait 2, 2026-12-16: PPO round 2 grew the sway 3.9 -> 5.4 deg against the
    small-sway request; ``orientation`` also pays for the commanded pitch / roll it needs). Only computed when weighted."""
    pitch_excess: float = 0.0
    """max(|torso pitch| - ``pitch_free``, 0) [rad] (robot v3 g2r, 2026-12-18: g2c leaned 5.6-7 deg forward in sim and fell
    forward on the robot). Only computed when weighted."""
    yaw_rate_excess: float = 0.0
    """max(|body yaw rate| - ``yaw_rate_free``, 0) [rad/s] (robot v3 g2t3, 2026-12-23): g2t2 turned in bursts of 117 deg/s in
    simulation and 137 deg/s on the robot, whose supply dropped to 5.4 V in the first one. Only computed when weighted."""
    effort_peak: float = 0.0
    """max(sum over all joints of |tau| - ``effort_peak_free``, 0) [N m] (robot v3 g2t3, 2026-12-23): the servos share one battery,
    so simultaneous torque is what pulls the voltage down. Only computed when weighted."""
    vx_avg_error: float = 0.0
    """|low-pass(v_fwd - cmd_vx)|, time constant 1 s [m/s] (robot v3 g2t6, 2026-12-23): the speed swings by 2-3 cm/s within each step,
    so ``track_vx``, which sees single instants, hardly notices a mean that is 3 cm/s off. Only computed when weighted."""
    heading_error_abs: float = 0.0
    """min(|heading error|, 0.5) [rad] (robot v3 g2t6): keeps costing while a turn is stuck short of the target, where ``track_heading``
    is flat and ``heading_progress`` pays nothing. Only computed when weighted."""
    heading_progress: float = 0.0
    """Decrease of |heading error| to the current target per second [rad/s] (robot v3 g2t, 2026-12-22): the episode sum is the
    angle turned towards the target, so it has a constant gradient at large errors, where ``track_heading`` is flat, and
    swinging back and forth does not pay. Only computed when weighted."""
    tail_motion: float = 0.0
    """dyaw^2 + (dpitch - ``tail_pitch_ref``)^2 [rad^2], d = from the default pose (robot v3 gait 2: small tail swing; PPO round 2 grew it 11.9 -> 14.5 deg).
    Only computed when weighted."""
    cycle_change: float = 0.0
    """Joint targets that differ from the previous gait cycle under unchanged commands (``_target_evenness``; robot v3 g2u: steer-v1
    shook on the robot because it answered every small disturbance)."""
    tail_change: float = 0.0  # like cycle_change, but |change| [rad] of the two tail targets: still pushes when only a few degrees are left (robot v3 g2u15)
    target_accel: float = 0.0
    vx_progress: float = 0.0  # forward speed [m/s] while a speed is commanded and the 1 s average is below it; linear, so every step gets its own credit (robot v3 g2u6)
    supply_current: float = 0.0  # estimated battery current of all servos above supply_current_free [A] (robot v3 g2u7: under-voltage stops)
    swing_lift: float = 0.0  # new height gained by a swing foot this step [m/s], up to swing_lift_target per swing (robot v3 g2u10: g2u6-g2u9 stopped lifting the feet)
    heading_error_far: float = 0.0  # heading error beyond heading_progress_deadband [rad], up to 0.4: time pressure while turning (robot v3 g2u12)
    sole_tilt: float = 0.0
    """Sum over feet in contact of max(|sideways tilt of the sole| - ``sole_tilt_free``, 0) [rad] (robot v3 g2u19: g2u18 stood on the edge of
    its soles, 2.3 deg, and lifted the foot twice; g2t8 0.2 deg). Only computed when weighted."""
    feet_slip_straight: float = 0.0  # feet_slip while the heading error is below turn_cost_min_error: without hip yaw a turn has to slide the soles, straight walking does not (robot v3 g2u16)
    """Squared second difference of the joint targets (jerky commands)."""
    gait_contact: float = 2.0
    """mean over feet of [contact state == clock schedule] (in the air inside the foot's swing window of the
    gait clock, on the ground outside it); added 2026-09-22 (user decision) because PPO drifted away from
    the clock (0.5-1.8 touchdowns per clock step). Teacher 19.0 / 20 per 20 s episode, old PPO 17.2 (it gained
    +11.5 on track_vx), hence weight 2."""


@configclass
class DomainRandCfg:
    """Sim-to-real randomisation (control/sim2real). **Every field defaults to None = off**; with all fields off the env
    is bit-identical to the 03 environment (checked by the flat_v1 regression run). Values are set through the named
    scenarios in ``simulation/env/scenarios.py``, never edited in place once a scenario has been used."""

    action_delay_phys_steps: tuple[int, int] | None = None
    """Per-episode delay of the joint targets in physics steps (5 ms each), sampled uniformly (inclusive)."""
    kp_scale: tuple[float, float] | None = None
    """Per-episode scale of the actuator stiffness."""
    kd_scale: tuple[float, float] | None = None
    """Per-episode scale of the actuator damping."""
    effort_scale: tuple[float, float] | None = None
    """Per-episode scale of the actuator continuous effort limit."""
    foot_friction: tuple[float, float] | None = None
    """Static friction of the foot soles, sampled once per env at startup (64 buckets). When set, the ground uses
    the ``multiply`` combine mode with friction 1.0, so the effective friction equals the foot value."""
    mass_scale: tuple[float, float] | None = None
    """Mass scale of every robot link, once per env at startup (printed-part masses are estimates)."""
    base_com_offset: float | None = None
    """Uniform offset of the base CoM along x / y / z [m], once per env at startup."""
    obs_noise_ang_vel: float | None = None
    """Std of Gaussian noise on the base angular velocity observation [rad/s]."""
    obs_noise_gravity: float | None = None
    """Std of Gaussian noise on the projected gravity observation [-]."""
    obs_noise_joint_pos: float | None = None
    """Std of Gaussian noise on the joint position observation [rad]."""
    obs_noise_joint_vel: float | None = None
    """Std of Gaussian noise on the joint velocity observation [rad/s]."""
    obs_noise_last_action: float | None = None
    """Std of Gaussian noise on the last-action observation [action units]. Robot v3 gait 2 (2026-12-16): the field
    tests showed the tail pitch held high through the policy's own last action (log_robot_v3.md 12-16)."""
    heading_bias: float | None = None
    """Per-episode constant bias of the heading-error observation, uniform in +-value [rad] (IMU yaw offset)."""
    joint_offset: tuple[float, float] | None = None
    """Servo zero-point (calibration) error [rad]: per episode and joint, magnitude uniform in the range and a random
    sign. The servo reports q - offset and drives to target + offset, so the real pose differs from what the policy
    believes (evaluation/generalization stress_v3, 2026-10-15)."""
    joint_offset_pitch: tuple[float, float] | None = None
    """Extra servo zero-point error of the sagittal joints (hip pitch, knee, ankle pitch) [rad], per episode and joint,
    uniform in the range (signed: give e.g. (-0.05, 0.05)); added to ``joint_offset`` when both are set. Robot v3 g2r
    (2026-12-18): the robot stood ~3 deg nose-down at the default pose, most likely a 3-4 deg knee zero error."""
    imu_tilt: tuple[float, float] | None = None
    """IMU mounting tilt [rad]: per episode, angle uniform in the range about a random horizontal axis; rotates the
    observed gravity direction and angular velocity (stress_v3)."""
    action_drop_prob: float | None = None
    """Probability per control step that the servos miss the new targets and keep the previous ones (bus write
    failure). The policy still sees its new action as ``last_action`` (stress_v3)."""
    actuator_velocity_limit: float | None = None
    """Constant (not random) override of every actuator's ``velocity_limit`` [rad/s]: the DC-motor torque-speed curve
    reaches zero torque at this speed (robot v2 params: 9.6). Models a servo slowed by a sagging supply voltage
    (slow-gait training, 2026-11-23); applied to the articulation config by ``scenarios.apply_scenario``."""
    rough_terrain: dict | None = None
    """Uneven ground with a curriculum (``simulation/env/terrain.py``). Keys: ``amplitude`` (max bump height [m] at the
    hardest level), ``levels``, ``cols``, ``tile_size`` ((x, y) [m]), ``robots_per_tile``, ``horizontal_scale`` [m],
    ``init_level_max``, ``curriculum`` (bool: promote / demote robots between levels at reset). Replaces the flat plane
    and the row layout: robots start at the back of their tile (side by side, 1 tile column = ``robots_per_tile``)."""
    tail_tip_mass: tuple[float, float] | None = None
    """Mass of the tail tip [kg], once per env at startup, replacing the model's tip (``TAIL_TIP_MASS`` at
    ``TAIL_LENGTH`` behind the tail_pitch axis): the tail link loses the difference at the tip position (link CoM moved
    accordingly, inertia scaled with the mass). Robot v3 field tests ran 26-49 g instead of the 60 g model (2026-12-16)."""
    base_com_x_shift: tuple[float, float] | None = None
    """Shift of the base CoM along x [m], uniform once per env at startup (added to ``base_com_offset``). Robot v3: the
    battery and boards sit ~43 mm further back than the model (2026-12-16, about -20 mm of base CoM)."""
    foot_friction_low_mix: tuple[float, float, float] | None = None
    """``(fraction, lo, hi)``: after the ``foot_friction`` startup event, this fraction of the envs gets every foot shape
    re-set to one friction value per env, uniform in ``[lo, hi]`` (16 buckets), so slippery floors are trained more often
    than the uniform ``foot_friction`` range gives them (robot v3 g2 slippery training, 2026-12-17). Needs ``foot_friction``."""
    target_rate_limit: dict | None = None
    """Joint-target rate limit of the firmware (``deploy/firmware/src/controller.c``) after every reset, in control
    steps: ``slow_dps`` [deg/s] for ``slow_ticks``, a smoothstep over ``ramp_ticks`` to ``fast_dps``. The policy still
    sees its raw action as ``last_action`` (as on the robot)."""
    hardware: dict | None = None
    """Sensor delay, gear play, disturbance torques, ... of the real robot (``hardware_effects.py``, 2026-12-30)."""


@configclass
class GaitVariationCfg:
    """Gait diversity (control/sim2real phase 3, user decision 2026-10-06). **All off by default** (03 behaviour)."""

    resample_interval_s: tuple[float, float] | None = None
    """Resample speed and gait frequency mid-episode after this many seconds (start / stop / speed changes).
    When set, the gait clock is integrated (phase += f dt) so that frequency changes do not make the phase jump."""
    zero_speed_prob: float = 0.0
    """Probability that a sampled command is 0 m/s with the clock running (stepping in place)."""
    stand_prob: float = 0.0
    """Probability that a sampled command is "stand": 0 m/s and gait frequency 0 (clock frozen, both feet down)."""
    heading_step_prob: float = 0.0
    """Probability that a mid-episode command resample also sets a new target heading (robot v3 g2t, 2026-12-22: remote
    control); 0 (default) = the target never changes. Standing robots get their current heading as the target."""
    heading_step_range: float = 0.0
    """New target heading = current heading + uniform in +-range [rad]."""
    stick: dict | None = None
    """Random remote-control commands (robot v3, 2026-12-23): settings of ``simulation/env/stick_commands.py``; None = off."""
    clearance_range: tuple[float, float] | None = None
    """Commanded swing-foot apex height above the stance foot [m], sampled with each command (interface v2 only).
    Rewarded at touchdown by the ``clearance`` reward term."""
    sigma_clearance: float = 0.008
    """Width of the clearance reward exp(-((apex - cmd) / sigma)^2) [m]."""


@configclass
class BipedWalkEnvCfg(DirectRLEnvCfg):
    """Straight walking on flat ground with a forward-speed command and a fixed target heading."""

    robot_name: str = "custom_biped"

    # -- timing / spaces (see core/interface.py) --
    decimation: int = itf.DECIMATION
    episode_length_s: float = 20.0
    action_space: int = 10
    observation_space: int = 44
    state_space: int = 0

    sim: SimulationCfg = SimulationCfg(dt=itf.SIM_DT, render_interval=itf.DECIMATION)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(num_envs=1024, env_spacing=2.0, replicate_physics=True)
    terrain: TerrainImporterCfg = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="average",
            restitution_combine_mode="average",
            static_friction=1.0,
            dynamic_friction=1.0,
            restitution=0.0,
        ),
        debug_vis=False,
    )
    viewer: ViewerCfg = ViewerCfg(eye=(1.5, -2.5, 1.0), lookat=(0.0, 0.0, 0.2), resolution=(1280, 720))
    """eye / lookat are replaced by the robot's ``viewer_eye`` / ``viewer_lookat``."""
    eval_camera: bool = False
    """Spawn a follow camera for evaluation videos (needs ``--enable_cameras``); see
    :meth:`BipedWalkEnv.capture_frame`."""
    follow_cam_offset: tuple[float, float, float] | None = None
    """Camera position relative to the tracked robot's base CoM, in its target-heading frame
    (x forward, y left, z up) [m]."""
    follow_cam_target_drop: float | None = None
    """The follow camera looks at the base CoM lowered by this much [m]."""

    # filled in __post_init__ from the robot module
    robot: ArticulationCfg | None = None
    foot_sensors: list[ContactSensorCfg] | None = None
    """One contact sensor per foot, in the robot's FOOT_BODY_NAMES order."""

    # -- commands (sampled per episode) --
    cmd_vx_range: tuple[float, float] | None = None
    """Forward speed command [m/s]."""
    gait_freq_range: tuple[float, float] | None = None
    """Gait cycle frequency [Hz] (one cycle = two steps); drives the gait clock observation."""
    heading_offset_range: tuple[float, float] = (0.0, 0.0)
    """Target heading minus initial heading [rad]. Zero = walk straight ahead."""

    heading_error_clip: float | None = None
    """Limit of the heading-error observation [rad] (robot v3 g2t, 2026-12-22): a large commanded turn looks like a steady
    error of this size, so the policy never sees more than it was trained on (the firmware applies the same limit).
    Rewards and metrics use the full error. None (default) = no limit."""

    # -- initial state randomisation --
    init_yaw_range: tuple[float, float] = (0.0, 0.0)
    """Initial heading offset [rad] from world +X. Default 0: every robot starts facing its forward axis
    along world +X (user decision 2026-09-18)."""

    # -- spawn layout: robots side by side in rows, all walking toward +X --
    lateral_spacing: float | None = None
    """Distance between neighbouring robots in a row (world Y) [m]."""
    robots_per_row: int = 64
    row_spacing: float | None = None
    """Distance between rows (world X) [m]; must exceed the longest possible walk in one episode."""
    init_joint_noise: float = 0.05
    """Uniform noise on the action joint positions at reset [rad]."""
    init_phase_random: bool = False
    init_pose_offset: tuple | None = None
    """Start pose at reset as an offset from the default (action-zero) pose of the action joints [rad], scaled per episode by
    ``init_pose_mix``; None (default) = the default pose. The policy's last action starts at offset / ACTION_SCALE, as the
    firmware sets it at WALK entry from its stand pose (robot v3 g2r, 2026-12-18: start from a pose close to the gait)."""
    init_pose_mix: tuple[float, float] = (1.0, 1.0)
    """Per-episode scale of ``init_pose_offset``, uniform in the range."""
    init_root_dz: float = 0.0
    """Root height change at ``init_pose_mix`` 1 [m] (the crouch lowers the base; linear in the mix)."""
    """Start the gait clock at a random phase instead of 0."""
    settle_time: float = 0.1
    """Touchdowns during the first ``settle_time`` seconds (initial landing) are not counted as steps [s]."""
    min_step_air_time: float = 0.03
    """A touchdown counts as a step only after at least this long in the air [s] (>= 2 control steps);
    filters contact chatter of a sole rocking on its edge."""

    # -- disturbances (training only; evaluation uses the push test in simulation/rollout.py) --
    push_interval_s: tuple[float, float] | None = None
    """Time between random pushes [s], sampled per push; None disables pushes (default)."""
    push_speed: float = 0.2
    """Horizontal velocity kick of a push [m/s], random direction (user decision 2026-09-22: light pushes in PPO)."""

    # -- termination --
    fall_com_height: float | None = None
    """Episode ends when the base CoM drops below this height [m]."""
    fall_height_ref: str = "spawn"
    """What ``fall_com_height`` is measured from. "spawn" (default; every scenario before stress_v2): the fixed spawn
    height, correct on flat ground and small bumps but wrong on slopes / steps (walking 10 cm downhill counts as a fall).
    "feet": the ground under the robot, estimated as the lower foot body minus ``fall_foot_height`` (evaluation/generalization,
    2026-10-09)."""
    fall_foot_height: float = 0.026
    """Foot body origin above the ground while standing [m] (custom_biped v1, measured on flat_v1: 0.025-0.029)."""
    fall_tilt_deg: float = 40.0
    """Episode ends when the base tilts more than this [deg]."""

    # -- rewards --
    rewards: RewardWeightsCfg = RewardWeightsCfg()
    sigma_vx: float = 0.1
    sigma_heading: float = 0.2
    lateral_vel_tau: float = 1.0
    """Time constant of the low-pass filter of the ``lateral_vel_avg`` reward [s]."""
    target_air_time: float | None = None
    gait_swing_start: float = 0.075
    """Clock phase at which the left foot is expected to leave the ground (right foot: + 0.5) [cycles].
    Experiment 1 value (measured on its teacher); re-measure on the experiment 2 teacher before training."""
    gait_swing_frac: float = 0.2
    """Length of the expected swing window [cycles]."""
    contact_force_limit: float | None = None
    clearance_target: float | None = None
    """Fixed swing-apex target of the ``clearance`` reward [m] (robot v3, ``decisions.md`` #37: the clearance is not a policy
    input). None keeps the 03 behaviour; ``gait_var.clearance_range`` (sampled targets) takes precedence when set."""
    feet_gap_target: float = 0.010
    """[m] lateral sole gap below which the ``feet_gap`` term penalises."""
    swing_height_target: float = 0.020
    """[m] mid-swing foot height of the ``swing_height`` reward profile."""
    sigma_swing_height: float = 0.010
    """[m] width of the ``swing_height`` reward."""
    cp_margin_target: float = 0.005
    """[m] capture-point margin inside the stance sole below which the ``cp_margin`` term penalises."""
    roll_free: float = 0.07
    """[rad] torso roll that ``roll_excess`` lets through (4 deg; g2 teacher 2.7 deg, flat round 1 3.9 deg)."""
    yaw_rate_free: float = 0.9
    """[rad/s] body yaw rate that ``yaw_rate_excess`` lets through (52 deg/s)."""
    effort_peak_free: float = 1.3
    """[N m] summed joint torque that ``effort_peak`` lets through (g2t2 marching peaks at 1.1-1.2, turning at 2.1)."""
    effort_peak_friction_gain: float = 0.0
    """[N m] added to ``effort_peak_free`` per unit of foot friction above 0.5 (robot v3 g2t7): turning in place scrubs the soles, so
    a grippy floor needs more torque; with one fixed limit g2t6 stopped turning above friction 0.6. 0 (default) = off."""
    turn_cost_min_error: float = 0.0
    feet_slip_straight_min_cmd: float = -1.0  # m/s; feet_slip_straight counts only above this speed command (-1: always). Without it the last degrees of a turn in place cost too (robot v3 g2u17)
    """[rad] ``yaw_rate_excess`` and ``effort_peak`` count only while |heading error| is above this (robot v3 g2t4: without it the
    policy also walked at half speed to save torque); 0 (default) = always."""
    heading_progress_cap: float | None = None
    heading_progress_deadband: float = 0.0  # rad; heading errors below this pay no heading_progress (robot v3 g2u6: 1 Hz tail-heading swing)
    supply_current_free: float = 0.4  # A; ``supply_current`` lets this much through
    swing_lift_target: float = 0.007  # m; ``swing_lift`` pays the lowest sole corner over the lowest corner of the other foot up to here
    swing_lift_lag: float = 0.12  # gait cycles after the clocked swing window that still count (servo lag + delays, about 90 ms)
    servo_stall: tuple[float, float, float] = (2.0, 1.47, 11.8)  # stall current [A], stall torque [N m], no-load speed [rad/s] at 6 V (HD-1910)
    """Largest progress rate ``heading_progress`` pays for [rad/s]; None (default) = no limit, the faster the better."""
    pitch_free: float = 0.035
    sole_tilt_free: float = 0.0087
    sole_tilt_min_cmd: float = -1.0  # sole_tilt counts only above this speed command [m/s]; -1 = always (robot v3 g2u21: turns in place stopped short)
    """[rad] torso pitch that ``pitch_excess`` lets through (2 deg)."""
    tail_pitch_ref: float = 0.0
    """[rad] tail pitch offset from the default pose around which ``tail_motion`` measures (the g2 teacher holds 0.314)."""
    rated_torque: float = 0.294
    """[N m] continuous torque of the HD-1910-C001 servo (``torque_over_rated`` term)."""

    # -- sim-to-real randomisation (control/sim2real; all off by default) --
    scenario: str = "flat_v1"
    """Name of the scenario this config was built from (``simulation/env/scenarios.py``); recorded in every run config."""
    dr: DomainRandCfg = DomainRandCfg()
    gait_var: GaitVariationCfg = GaitVariationCfg()
    obs_version: int = 1
    """1 = the 44-dim v1 observation (02 / 03). 2 = ``core/interface_v2.py``: groups ``policy`` / ``critic`` =
    privileged teacher observation, ``student`` = deployable history (control/sim2real)."""

    # -- bookkeeping --
    record_episodes: bool = False
    """Keep per-episode metric summaries in ``env.completed_episodes`` (evaluation scripts only)."""

    def __post_init__(self):
        rb = get_robot(self.robot_name)
        for k, v in rb.ENV_DEFAULTS.items():
            if k in ("viewer_eye", "viewer_lookat"):
                setattr(self.viewer, k.split("_")[1], v)
            elif getattr(self, k) is None:
                setattr(self, k, v)
        self.robot = rb.make_articulation_cfg("/World/envs/env_.*/Robot")
        self.foot_sensors = [
            ContactSensorCfg(
                prim_path=f"/World/envs/env_.*/Robot/{path}", history_length=3, update_period=0.0, track_air_time=True
            )
            for path in rb.FOOT_PRIM_PATHS
        ]
        j = len(rb.ACTION_JOINT_NAMES)
        self.action_space = j
        self.observation_space = itf.ObsLayout(j).dim
