"""Named, versioned environment scenarios (control/sim2real, user rule 2026-10-06: never overwrite an old scene).

A scenario is a set of ``BipedWalkEnvCfg`` overrides. Rules:

* ``flat_v1`` is the 03 environment (no overrides) and must stay bit-identical to it; every change to
  ``simulation/env`` is checked by re-running the 03 final model on ``flat_v1`` (``control/sim2real/evaluate.py --compare``).
* Once a scenario has been used by a recorded run it is **frozen**: never edit its entry. To change anything, add a
  new entry with the next version suffix (``dr_v2``) and keep the old one.
* Every run records ``scenario`` (written into ``BipedWalkEnvCfg.scenario`` and the run config).

Ranges follow the user decisions of 2026-10-06 (control/sim2real/README.md): delay 0-40 ms, kp / kd +-30 %, effort +-20 %,
friction 0.4-1.2, mass +-15 %; actuator ranges are wide estimates until one HD-1910 has been measured.
"""

from __future__ import annotations

import numpy as np

_MODERATE_DR = {
    "action_delay_phys_steps": (0, 8),  # 0-40 ms in 5 ms physics steps
    "kp_scale": (0.7, 1.3),
    "kd_scale": (0.7, 1.3),
    "effort_scale": (0.8, 1.2),
    "foot_friction": (0.4, 1.2),
    "mass_scale": (0.85, 1.15),
    "base_com_offset": 0.01,
    "obs_noise_ang_vel": 0.1,
    "obs_noise_gravity": 0.03,
    "obs_noise_joint_pos": 0.01,
    "obs_noise_joint_vel": 0.3,
    "heading_bias": 0.035,  # +-2 deg
}

_LIGHT_DR = {
    "action_delay_phys_steps": (0, 4),  # 0-20 ms
    "kp_scale": (0.85, 1.15),
    "kd_scale": (0.85, 1.15),
    "effort_scale": (0.9, 1.1),
    "foot_friction": (0.6, 1.0),
    "mass_scale": (0.93, 1.07),
    "base_com_offset": 0.005,
    "obs_noise_ang_vel": 0.05,
    "obs_noise_gravity": 0.015,
    "obs_noise_joint_pos": 0.005,
    "obs_noise_joint_vel": 0.15,
    "heading_bias": 0.0175,  # +-1 deg
}

_ROUGH_TRAIN = {  # +-8 mm bumps at the hardest of 10 levels (user decision 2026-10-06), curriculum.
    # 16 x 10 tiles at 5 cm: 32 columns (~12 M triangles) failed PhysX mesh cooking (no ground collision).
    "amplitude": 0.008, "levels": 10, "cols": 16, "tile_size": (6.0, 8.0), "robots_per_tile": 8,
    "horizontal_scale": 0.05, "init_level_max": 2, "curriculum": True,
}
_ROUGH_TRAIN_V2 = {**_ROUGH_TRAIN, "init_level_max": 6}
"""Round 3 (user decision 2026-10-06): robots start on levels 0-6 so the harder levels get more samples."""
_ROUGH_EVAL = {  # evaluation: every robot on the hardest level (+-8 mm), no curriculum
    "amplitude": 0.008, "levels": 10, "cols": 16, "tile_size": (6.0, 8.0), "robots_per_tile": 8,
    "horizontal_scale": 0.05, "fixed_level": 9,
}

_GAIT_VAR = {  # user decision 2026-10-06: standing, stepping in place, start / stop, speed and clearance changes
    "resample_interval_s": (3.0, 6.0), "zero_speed_prob": 0.1, "stand_prob": 0.1, "clearance_range": (0.010, 0.035),
}

SCENARIOS: dict[str, dict] = {
    # 03 environment: flat ground, ideal actuators, no noise. Frozen 2026-10-06.
    "flat_v1": {},
    # flat ground, half of the moderate ranges (evaluation level "light")
    "dr_light_v1": {"dr": _LIGHT_DR},
    # flat ground, moderate ranges (user decision 2026-10-06), no terrain
    "dr_v1": {"dr": _MODERATE_DR},
    # uneven ground only (ideal actuators), hardest level, for evaluation
    "rough_eval_v1": {"dr": {"rough_terrain": _ROUGH_EVAL}},
    # moderate randomisation + uneven ground at the hardest level, for evaluation
    "dr_rough_eval_v1": {"dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_EVAL}},
    # training: moderate randomisation + uneven ground with a curriculum
    "dr_rough_train_v1": {"dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_TRAIN}},
    # flat ground, ideal actuators, changing commands (stand / in place / start-stop / clearance); evaluation of diversity
    "gait_eval_v1": {"gait_var": _GAIT_VAR},
    # training: moderate randomisation + curriculum terrain + changing commands (phases 1 + 3)
    "dr_rough_gait_train_v1": {"dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_TRAIN}, "gait_var": _GAIT_VAR},
    # training round 3: as v1, but initial terrain levels 0-6 (more samples on the harder levels)
    "dr_rough_gait_train_v2": {"dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_TRAIN_V2}, "gait_var": _GAIT_VAR},
}
"""Scenario name -> overrides. ``dr`` / ``gait_var`` entries go to ``BipedWalkEnvCfg.dr`` / ``.gait_var``, every other
key to the env config."""

# Slow gait (user decision 2026-11-23, robot v2): the 1.6 Hz gait asks the real servos for ~300-400 deg/s, more than
# they deliver on the current supply. Gait frequency 0.8-1.2 Hz, speed 0.03-0.08 m/s (<= 50 mm per step at 0.8 Hz; v2
# max step 67 mm), servo velocity limit 9.6 -> 5.2 rad/s (~300 deg/s, torque falls to 0 there), swing air-time target
# 0.15 -> 0.25 s. Training and evaluation scenarios share the same command range and slowed servos.
_SLOW_CMD = {"gait_freq_range": (0.8, 1.2), "cmd_vx_range": (0.03, 0.08), "target_air_time": 0.25}
_SLOW_SERVO = {"actuator_velocity_limit": 5.2}
SCENARIOS.update({
    "flat_slow_v1": {**_SLOW_CMD, "dr": _SLOW_SERVO},
    "dr_slow_v1": {**_SLOW_CMD, "dr": {**_MODERATE_DR, **_SLOW_SERVO}},
    "rough_eval_slow_v1": {**_SLOW_CMD, "dr": {"rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO}},
    "dr_rough_eval_slow_v1": {**_SLOW_CMD, "dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO}},
    "gait_eval_slow_v1": {**_SLOW_CMD, "dr": _SLOW_SERVO, "gait_var": _GAIT_VAR},
    "dr_rough_gait_slow_train_v1": {**_SLOW_CMD, "dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_TRAIN_V2, **_SLOW_SERVO},
                                    "gait_var": _GAIT_VAR},
})

# robot v3 command range (user decision 2026-12-14, decisions.md #39): 0.9-1.1 Hz, at most ~31 mm per step
_SLOW_CMD_V2 = {"gait_freq_range": (0.9, 1.1), "cmd_vx_range": (0.03, 0.055), "target_air_time": 0.25}
SCENARIOS.update({
    "flat_slow_v2": {**_SLOW_CMD_V2, "dr": _SLOW_SERVO},
})

# robot v3 sim-to-real (2026-12-14, decisions.md #40): the v2slow set on the v3 command range; the gait variation keeps
# standing, stepping in place and start / stop (user decision 2026-10-06) but not the clearance command (decisions.md
# #37: the swing apex is a fixed reward target, the clearance input stays 0 like on the real robot)
_GAIT_VAR_V2 = {"resample_interval_s": (3.0, 6.0), "zero_speed_prob": 0.1, "stand_prob": 0.1}
SCENARIOS.update({
    "dr_slow_v2": {**_SLOW_CMD_V2, "dr": {**_MODERATE_DR, **_SLOW_SERVO}},
    "rough_eval_slow_v2": {**_SLOW_CMD_V2, "dr": {"rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO}},
    "dr_rough_eval_slow_v2": {**_SLOW_CMD_V2, "dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO}},
    "gait_eval_slow_v2": {**_SLOW_CMD_V2, "dr": _SLOW_SERVO, "gait_var": _GAIT_VAR_V2},
    "dr_rough_gait_slow_train_v2": {**_SLOW_CMD_V2, "dr": {**_MODERATE_DR, "rough_terrain": _ROUGH_TRAIN_V2, **_SLOW_SERVO},
                                    "gait_var": _GAIT_VAR_V2},
    # robot v3 (2026-12-15): the curriculum promotes a robot only after 80% of the commanded distance, so the v3 teacher
    # (0.5x of the command on bumps) stayed on its start level 0-6 and hardly saw the evaluation level 9 (+-8 mm);
    # start on every level 0-9 instead (a fall still moves a robot down)
    "dr_rough_gait_slow_train_v3": {**_SLOW_CMD_V2, "dr": {**_MODERATE_DR, "rough_terrain": {**_ROUGH_TRAIN, "init_level_max": 9},
                                                           **_SLOW_SERVO}, "gait_var": _GAIT_VAR_V2},
    # evaluation only (2026-12-15): flat ground with the measured HD-1910 command latency (bench E1/E2: 20-35 ms,
    # deploy/actuator_bench) instead of the 0 ms of flat_slow_v2, which is the easy edge of the 0-40 ms training range
    "flat_delay_slow_v2": {**_SLOW_CMD_V2, "dr": {"action_delay_phys_steps": (4, 6), **_SLOW_SERVO}},
})

SINGLE_ITEM_PROBES: dict[str, dict] = {k: {"dr": {k: v}} for k, v in _MODERATE_DR.items()}
"""One moderate-range item at a time (diagnostic only, not a training scenario): which item hurts a policy most."""


def apply_scenario(env_cfg, name: str) -> None:
    """Set the overrides of scenario ``name`` (or ``probe:<item>``) on a ``BipedWalkEnvCfg`` in place."""
    if name.startswith("probe:"):
        overrides = SINGLE_ITEM_PROBES[name.split(":", 1)[1]]
    elif name.startswith("stress_v1/"):
        overrides = STRESS_V1[name.split("/", 1)[1]]
    elif name.startswith("stress_v2/"):
        overrides = STRESS_V2[name.split("/", 1)[1]]
    elif name.startswith("stress_v3/"):
        overrides = STRESS_V3[name.split("/", 1)[1]]
    elif name.startswith("stress_v4/"):
        overrides = STRESS_V4[name.split("/", 1)[1]]
    else:
        overrides = SCENARIOS[name]
    for k, v in overrides.items():
        if k.startswith("_"):  # runner-only keys (stress tests)
            continue
        if k in ("dr", "gait_var"):
            sub = getattr(env_cfg, k)
            for dk, dv in v.items():
                if not hasattr(sub, dk):
                    raise KeyError(f"unknown {k} field {dk!r}")
                setattr(sub, dk, dv)
        else:
            if not hasattr(env_cfg, k):
                raise KeyError(f"unknown env field {k!r}")
            setattr(env_cfg, k, v)
    if env_cfg.dr.actuator_velocity_limit is not None:  # off (None) in every scenario before the slow gait
        for act in env_cfg.robot.actuators.values():
            act.velocity_limit = env_cfg.dr.actuator_velocity_limit
    env_cfg.scenario = name


# ----------------------------------------------------------------------------------------------------------------------
# Stress tests v1 (evaluation/generalization, 2026-10-09): evaluation only, frozen once used. One factor at a time on top of flat_v1
# (flat ground, ideal actuators, no noise). Names "stress_v1/<id>"; metadata in STRESS_V1_META.
# ----------------------------------------------------------------------------------------------------------------------
_TILE = {"levels": 1, "cols": 13, "tile_size": (8.0, 8.0), "robots_per_tile": 8, "horizontal_scale": 0.05,
         "fixed_level": 0, "exact": True}
STRESS_V1: dict[str, dict] = {}
STRESS_V1_META: dict[str, dict] = {}
"""id -> {test, title, value, unit, in_training}; ``_push_speed`` / ``_video_cmd`` / ``_video_freq`` keys are for the runner."""


def _add(test: str, title: str, value, unit: str, in_training: bool, overrides: dict, tag: str):
    key = f"{test}_{tag}"
    STRESS_V1[key] = overrides
    STRESS_V1_META[key] = {"test": test, "title": title, "value": value, "unit": unit, "in_training": in_training}


for ms in (0, 10, 20, 30, 40, 60, 80, 100):
    _add("01_delay", "伺服延遲", ms, "ms", ms <= 40, {"dr": {"action_delay_phys_steps": (ms // 5, ms // 5)}}, f"{ms:03d}ms")
_add("02_bumps", "凸起高度", 0, "mm", True, {}, "00mm")
for mm in (4, 8, 10, 12, 16):
    _add("02_bumps", "凸起高度", mm, "mm", mm <= 8,
         {"dr": {"rough_terrain": {**_TILE, "amplitude": mm / 1000}}}, f"{mm:02d}mm")
for cm in (5, 10, 20):
    _add("03_bump_spacing", "凸起間距（高度 8 mm）", cm, "cm", cm == 10,
         {"dr": {"rough_terrain": {**_TILE, "amplitude": 0.008, "bump_spacing": cm / 100}}}, f"{cm:02d}cm")
for mu in (0.2, 0.3, 0.4, 0.8, 1.2, 1.5):
    _add("04_friction", "地面摩擦", mu, "-", 0.4 <= mu <= 1.2, {"dr": {"foot_friction": (mu, mu)}}, f"{mu:.1f}")
for pct in (50, 65, 80, 100):
    _add("05_motor", "馬達力量（扭矩上限）", pct, "%", pct >= 80, {"dr": {"effort_scale": (pct / 100, pct / 100)}}, f"{pct:03d}pct")
for kind in ("up", "down"):
    for deg in (3, 5, 8):
        _add("06_slope", f"斜坡（{'上' if kind == 'up' else '下'}坡）", deg if kind == "up" else -deg, "deg", False,
             {"dr": {"rough_terrain": {**_TILE, "amplitude": 0.0, "spawn_x": 0.0, "spawn_z_abs": 0.0,
                                       "profile": {"kind": f"ramp_{kind}", "slope_deg": float(deg), "flat_until": 0.3}}}},
             f"{kind}_{deg}deg")
for kind in ("up", "down"):
    for mm in (5, 10):
        _add("07_steps", f"台階（{'上' if kind == 'up' else '下'}）", mm if kind == "up" else -mm, "mm", False,
             {"dr": {"rough_terrain": {**_TILE, "amplitude": 0.0, "spawn_x": 0.0, "spawn_z_abs": 0.0, "slope_threshold": 0.15,
                                       "profile": {"kind": f"steps_{kind}", "step_height": mm / 1000, "step_length": 0.25,
                                                   "flat_until": 0.3}}}},
             f"{kind}_{mm:02d}mm")
for m in (1.0, 1.15, 1.3, 1.5):
    _add("08_mass", "整機質量", m, "x", m <= 1.15, {"dr": {"mass_scale": (m, m)}} if m != 1.0 else {}, f"{int(m * 100):03d}")
for v in (0.1, 0.15, 0.25, 0.35, 0.45):
    _add("09_push", "推擠強度", v, "m/s", v <= 0.25, {"_push_speed": v}, f"{int(v * 100):02d}cms")
for k in (1, 2, 3):
    _add("10_imu_noise", "IMU 雜訊倍數", k, "x", k == 1,
         {"dr": {"obs_noise_ang_vel": 0.1 * k, "obs_noise_gravity": 0.03 * k, "obs_noise_joint_pos": 0.01 * k,
                 "obs_noise_joint_vel": 0.3 * k}}, f"x{k}")
for d in (2, 5, 10):
    _add("11_heading_bias", "IMU 方向偏差（±）", d, "deg", d <= 2, {"dr": {"heading_bias": float(np.radians(d))}}, f"{d:02d}deg")
for v in (0.18, 0.22):
    _add("12_command", "速度指令", v, "m/s", False, {"cmd_vx_range": (v, v), "_video_cmd": v}, f"speed_{int(v * 100):02d}cms")
for f in (1.0, 2.3):
    _add("12_command", "步頻指令", f, "Hz", False, {"gait_freq_range": (f, f), "_video_freq": f}, f"freq_{int(f * 10):02d}")

# ----------------------------------------------------------------------------------------------------------------------
# Stress tests v2 (evaluation/generalization, 2026-10-09): stress_v1 measured the fall height from the fixed spawn height, so
# walking ~10 cm down a slope or steps counted as a fall (and a fall on an up-slope could be missed). v2 repeats the slope
# and step conditions (plus the flat baseline) with the fall height measured from the ground under the feet
# (``fall_height_ref="feet"``). Names "stress_v2/<id>" (same ids as v1). Frozen once used.
# ----------------------------------------------------------------------------------------------------------------------
STRESS_V2: dict[str, dict] = {k: {**v, "fall_height_ref": "feet"} for k, v in STRESS_V1.items()
                              if k == "02_bumps_00mm" or k.startswith(("06_", "07_"))}
STRESS_V2_META: dict[str, dict] = {k: STRESS_V1_META[k] for k in STRESS_V2}

# ----------------------------------------------------------------------------------------------------------------------
# Stress tests v3 (evaluation/generalization, 2026-10-15): real-robot errors the training never randomised, one factor
# at a time on top of flat_v1, plus one combined row. Names "stress_v3/<id>". Frozen once used.
#   13 servo zero-point (calibration) error: every joint offset by +-value (random sign) -> pose differs from belief
#   14 IMU mounting tilt: gravity / angular velocity seen in a frame tilted by value about a random horizontal axis
#   15 missed servo writes: probability per control step that the servos keep the previous targets
#   16 combined: joint offset 2 deg + IMU tilt 3 deg + 5% missed writes
# ----------------------------------------------------------------------------------------------------------------------
STRESS_V3: dict[str, dict] = {}
STRESS_V3_META: dict[str, dict] = {}


def _add3(test: str, title: str, value, unit: str, overrides: dict, tag: str):
    key = f"{test}_{tag}"
    STRESS_V3[key] = overrides
    STRESS_V3_META[key] = {"test": test, "title": title, "value": value, "unit": unit, "in_training": value == 0}


for d in (0, 1, 2, 3, 5):
    r = float(np.radians(d))
    _add3("13_joint_offset", "關節零點偏差（每個關節 ±）", d, "deg", {"dr": {"joint_offset": (r, r)}} if d else {}, f"{d}deg")
for d in (0, 2, 5, 8, 12):
    r = float(np.radians(d))
    _add3("14_imu_tilt", "IMU 安裝傾斜", d, "deg", {"dr": {"imu_tilt": (r, r)}} if d else {}, f"{d:02d}deg")
for p in (0, 5, 10, 20, 40):
    _add3("15_action_drop", "伺服指令遺失率", p, "%", {"dr": {"action_drop_prob": p / 100}} if p else {}, f"{p:02d}pct")
_add3("16_combined", "組合（零點 2°＋IMU 3°＋遺失 5%）", 1, "-",
      {"dr": {"joint_offset": (float(np.radians(2)), float(np.radians(2))), "imu_tilt": (float(np.radians(3)),) * 2,
              "action_drop_prob": 0.05}}, "typical")

# ----------------------------------------------------------------------------------------------------------------------
# Stress tests v4 (evaluation/generalization, 2026-11-23): slow gait for the real robot (the 1.6 Hz gait asks the
# servos for ~300-400 deg/s, too fast for the current power supply). Fixed gait frequency 1.2 (training minimum) /
# 1.0 / 0.8 Hz x fixed speed 0.05 / 0.10 m/s on flat_v1, plus the slow speed on dr_v1 (moderate randomisation;
# a combined condition by design). Names "stress_v4/<id>". Frozen once used.
# ----------------------------------------------------------------------------------------------------------------------
STRESS_V4: dict[str, dict] = {}
STRESS_V4_META: dict[str, dict] = {}


def _add4(test: str, title: str, freq: float, vx: float, base: dict, tag: str):
    key = f"{test}_{tag}"
    STRESS_V4[key] = {**base, "gait_freq_range": (freq, freq), "cmd_vx_range": (vx, vx), "_video_cmd": vx,
                      "_video_freq": freq}
    STRESS_V4_META[key] = {"test": test, "title": title, "value": freq, "unit": "Hz", "in_training": freq >= 1.2}


for _vx in (0.05, 0.10):
    for _f in (1.2, 1.0, 0.8):
        _add4(f"17_freq_flat_{int(_vx * 100):02d}cms", f"步頻（平地，{_vx:.2f} m/s）", _f, _vx, {},
              f"{int(_f * 10):02d}")
for _f in (1.2, 1.0, 0.8):
    _add4("18_freq_dr_05cms", "步頻（中等隨機化 dr_v1，0.05 m/s）", _f, 0.05, {"dr": _MODERATE_DR}, f"{int(_f * 10):02d}")

# robot v3 gait 2 (user 2026-12-16): faster cadence 1.5-2.0 Hz, small hip sway (v1-like alternation), higher leg lift,
# smaller tail swing; trained on the measured mass layout instead of the CAD model. Steps per side 12.5-33 mm (the v3
# range was 15-31 mm). Field findings behind it: control/sim2real/log_robot_v3.md 2026-12-16 (slippery floor mu ~0.2,
# tail tip 26-49 g instead of 60 g, battery / boards ~43 mm further back, firmware rate ramp at start).
_FAST_CMD_V3 = {"gait_freq_range": (1.5, 2.0), "cmd_vx_range": (0.05, 0.10), "target_air_time": 0.18}
_FW_RATE = {"slow_dps": 60.0, "slow_ticks": 25, "ramp_ticks": 15, "fast_dps": 300.0}
_REAL_MASS_NOMINAL = {"tail_tip_mass": (0.040, 0.050), "base_com_x_shift": (-0.022, -0.016), "mass_scale": (0.90, 0.94)}
_REAL_MASS_DR = {"tail_tip_mass": (0.020, 0.065), "base_com_x_shift": (-0.030, 0.0)}
_MODERATE_DR_V3 = {**_MODERATE_DR, "foot_friction": (0.15, 1.0), "mass_scale": (0.82, 1.05), **_REAL_MASS_DR,
                   "obs_noise_last_action": 0.2}  # measured 690 g vs 783 g model
SCENARIOS.update({
    # rule-based teacher search / flat pipeline: measured mass, latency, firmware ramp, everyday floor friction
    "flat_fast_v3": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, **_REAL_MASS_NOMINAL, "action_delay_phys_steps": (4, 6),
                                            "foot_friction": (0.25, 0.8), "target_rate_limit": _FW_RATE}},
    # sim-to-real training / evaluation on the gait 2 command range
    "dr_fast_v3": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V3, **_SLOW_SERVO, "target_rate_limit": _FW_RATE}},
    "dr_rough_eval_fast_v3": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V3, "rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO,
                                                    "target_rate_limit": _FW_RATE}},
    "gait_eval_fast_v3": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, **_REAL_MASS_NOMINAL, "target_rate_limit": _FW_RATE},
                          "gait_var": _GAIT_VAR_V2},
    "dr_rough_gait_fast_train_v3": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V3, "rough_terrain": _ROUGH_TRAIN_V2,
                                                         **_SLOW_SERVO, "target_rate_limit": _FW_RATE}, "gait_var": _GAIT_VAR_V2},
    # evaluation: the slippery hard floor of the 2026-12-15 field test (205910)
    "slippery_fast_v3": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, **_REAL_MASS_NOMINAL, "action_delay_phys_steps": (4, 6),
                                                "foot_friction": (0.18, 0.22), "target_rate_limit": _FW_RATE}},
})
SCENARIOS.update({
    # evaluation only (2026-12-16): the gait 2 slippery floor on the v3 command range, to compare the lean teacher
    "slippery_slow_v2": {**_SLOW_CMD_V2, "dr": {**_SLOW_SERVO, **_REAL_MASS_NOMINAL, "action_delay_phys_steps": (4, 6),
                                                "foot_friction": (0.18, 0.22), "target_rate_limit": _FW_RATE}},
    "flat_real_slow_v2": {**_SLOW_CMD_V2, "dr": {**_SLOW_SERVO, **_REAL_MASS_NOMINAL, "action_delay_phys_steps": (4, 6),
                                                 "foot_friction": (0.25, 0.8), "target_rate_limit": _FW_RATE}},
})
# diagnostic only (2026-12-16): one gait-2 training item at a time on the g2 command range (slow servo + firmware ramp)
G2_PROBES: dict[str, dict] = {}
for _k, _v in {**_MODERATE_DR_V3, "rough_terrain": _ROUGH_EVAL}.items():
    G2_PROBES[_k] = {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, "target_rate_limit": _FW_RATE, _k: _v}}
SCENARIOS.update({f"g2probe_{_k}": _v for _k, _v in G2_PROBES.items()})
_REAL_MASS_DR_B = {"tail_tip_mass": (0.025, 0.055), "base_com_x_shift": (-0.028, -0.010)}
"""Narrower mass layout (2026-12-16 probes): tip 20-65 g with an independent 0-30 mm base shift gave the g2 flat model 64 %
forward falls (CoM up to ~29 mm ahead of nominal, impossible on the robot: the battery sits behind); measured tips 26-49 g."""
SCENARIOS.update({
    "g2probe_mass_layout_b": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, "target_rate_limit": _FW_RATE, **_REAL_MASS_DR_B}},
    "g2probe_tip_light": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, "target_rate_limit": _FW_RATE, "tail_tip_mass": (0.025, 0.030),
                                                 "base_com_x_shift": (-0.020, -0.018)}},
    "g2probe_tip_heavy": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, "target_rate_limit": _FW_RATE, "tail_tip_mass": (0.055, 0.060),
                                                 "base_com_x_shift": (-0.020, -0.018)}},
})
_MODERATE_DR_V4 = {**_MODERATE_DR_V3, **_REAL_MASS_DR_B}
SCENARIOS.update({
    # gait 2 sim-to-real, second try (2026-12-16): as *_fast_v3 with the narrower mass layout (_REAL_MASS_DR_B)
    "dr_fast_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, **_SLOW_SERVO, "target_rate_limit": _FW_RATE}},
    "dr_rough_eval_fast_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, "rough_terrain": _ROUGH_EVAL, **_SLOW_SERVO,
                                                    "target_rate_limit": _FW_RATE}},
    "dr_rough_gait_fast_train_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, "rough_terrain": _ROUGH_TRAIN_V2, **_SLOW_SERVO,
                                                         "target_rate_limit": _FW_RATE}, "gait_var": _GAIT_VAR_V2},
})
SCENARIOS.update({
    # gait 2 sim-to-real, flat ground (2026-12-16): two teachers on the bump curriculum (levels up to ~6, about +-5 mm) gave up the
    # 10 mm-lift gait for a shuffle with more sway on flat ground (apex 4.7-5.5 mm, roll 6-9 deg, 80-94 steps per 20 s
    # against a 70-step clock); the robot walks on a flat floor or a soft pad, so g2 trains without bumps (rough = evaluation only)
    "dr_gait_fast_train_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, **_SLOW_SERVO, "target_rate_limit": _FW_RATE},
                              "gait_var": _GAIT_VAR_V2},
})

# Cross-version comparison set (2026-12-16, user request: flat, pushes, bumpy floor for robot v2 / v3 / v3 g2). Every model keeps
# its own command range (slow_v1 = robot v2 student v2slow, slow_v2 = robot v3, fast_v3 = v3 gait 2) but the conditions are the
# same for all: servo speed cap 5.2 rad/s, measured HD-1910 delay 20-30 ms (flat / rough), the push test of evaluate.py,
# +-8 mm bumps on the hardest level, moderate DR. Evaluation only.
_CMP_CMD = {"slow_v1": _SLOW_CMD, "slow_v2": _SLOW_CMD_V2, "fast_v3": _FAST_CMD_V3}
_CMP_DELAY = {"action_delay_phys_steps": (4, 6)}
for _k, _c in _CMP_CMD.items():
    SCENARIOS.update({
        f"cmp_flat_{_k}": {**_c, "dr": {**_SLOW_SERVO, **_CMP_DELAY}},
        f"cmp_rough_{_k}": {**_c, "dr": {**_SLOW_SERVO, **_CMP_DELAY, "rough_terrain": _ROUGH_EVAL}},
        f"cmp_dr_{_k}": {**_c, "dr": {**_MODERATE_DR, **_SLOW_SERVO}},
        f"cmp_dr_rough_{_k}": {**_c, "dr": {**_MODERATE_DR, **_SLOW_SERVO, "rough_terrain": _ROUGH_EVAL}},
    })

# Gait 2 with small bumps (2026-12-16): the flat-DR g2 student fell 79-84 % on the +-8 mm evaluation bumps, the two bump-trained
# teachers (levels up to +-8 mm) shuffled. Middle ground: the hardest training level is +-4 mm, start on levels 0-2.
_ROUGH_TRAIN_SMALL = {**_ROUGH_TRAIN, "amplitude": 0.004}
_ROUGH_EVAL_SMALL = {**_ROUGH_EVAL, "amplitude": 0.004}
SCENARIOS.update({
    "dr_rough4_gait_fast_train_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, "rough_terrain": _ROUGH_TRAIN_SMALL, **_SLOW_SERVO,
                                                            "target_rate_limit": _FW_RATE}, "gait_var": _GAIT_VAR_V2},
    "rough4_eval_fast_v3": {**_FAST_CMD_V3, "dr": {**_SLOW_SERVO, **_CMP_DELAY, "rough_terrain": _ROUGH_EVAL_SMALL}},
    "dr_rough4_eval_fast_v4": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, "rough_terrain": _ROUGH_EVAL_SMALL, **_SLOW_SERVO,
                                                      "target_rate_limit": _FW_RATE}},
})

# Deployment checks for gait 2 (2026-12-16, evaluation only): weak servos as on a sagging supply (the v3 field tests dropped to
# 6.2 V; servo torque and speed scale roughly with the voltage). flat_fast_v3 with the effort limit and the speed cap reduced:
# about 85 % (mild) and 70 % (severe) of the nominal 0.294 N m rated torque / 5.2 rad/s.
SCENARIOS.update({
    "weak_servo85_fast_v3": {**_FAST_CMD_V3, "dr": {**SCENARIOS["flat_fast_v3"]["dr"], "effort_scale": (0.83, 0.87),
                                                    "actuator_velocity_limit": 4.4}},
    "weak_servo70_fast_v3": {**_FAST_CMD_V3, "dr": {**SCENARIOS["flat_fast_v3"]["dr"], "effort_scale": (0.68, 0.72),
                                                    "actuator_velocity_limit": 3.6}},
})

# Gait 2 on slippery floors (2026-12-17): the g2 student kept its feet on mu ~0.2 (0 % falls) but walked at 0.68x the command;
# the v3 field tests ran on such a floor. Training: dr_gait_fast_train_v4 with 30 % of the envs re-set to mu 0.15-0.30
# (foot_friction_low_mix): with one bucket per foot shape the v4 mean foot friction was below 0.3 in only 6 % of the envs
# (v5: 33 %, below 0.2: 1 % -> 12 %; 512-env check 2026-12-17). Evaluation: a still lower floor (mu ~0.15).
SCENARIOS.update({
    "dr_gait_fast_train_v5": {**_FAST_CMD_V3, "dr": {**_MODERATE_DR_V4, **_SLOW_SERVO, "target_rate_limit": _FW_RATE,
                                                      "foot_friction_low_mix": (0.30, 0.15, 0.30)}, "gait_var": _GAIT_VAR_V2},
    "slippery15_fast_v3": {**_FAST_CMD_V3, "dr": {**SCENARIOS["slippery_fast_v3"]["dr"], "foot_friction": (0.14, 0.16)}},
})

# Gait 2 retrain "g2r" (2026-12-18, decisions.md #44; field measurements in deploy/test_log.md 12-18): the robot's whole-body CoM is
# 10-15 mm ahead of the ankle axis (pencil balance 30-35 mm behind the toe; the *_v3/v4 nominal was 3.8 mm behind), tail tip 32 g at
# 18-20 cm + ~10 g bracket (~28 g at the model's 250 mm), 690 g in all; the robot stood ~3 deg nose-down at the default pose (a knee
# zero ~3.5 deg less flexed than reported reproduces +3.6 deg / CoM +18.7 mm). With that layout plus 3 deg, g2c fell 56-97 % in sim
# as on the robot (issues/20261217_g2c_forward_com). New: start from an upright crouch close to the gait (g2/start_pose: hip -13,
# knee +26, ankle -13, tail pitch +12 deg from the default; standing there pitch -0.6 deg, CoM +8.5 mm, base 10 mm lower, static
# torque <= 0.08 N m) and train on random mixes between the default stance and it; pitch-joint zero errors +-3 deg.
_REAL_MASS_NOMINAL_B = {"tail_tip_mass": (0.026, 0.030), "base_com_x_shift": (-0.010, -0.006), "mass_scale": (0.90, 0.92)}
_REAL_MASS_DR_C = {"tail_tip_mass": (0.022, 0.034), "base_com_x_shift": (-0.016, 0.0)}  # whole-body CoM ~4-20 mm ahead
_STAND_G2R = {"init_pose_offset": tuple(float(np.radians(v)) for v in (0, -13, 26, -13, 0, -13, 26, -13, 0, 12)),
              "init_root_dz": -0.010}
_PITCH_ZERO = {"joint_offset_pitch": (-0.052, 0.052)}
_FLAT_REAL_V4 = {**_SLOW_SERVO, **_REAL_MASS_NOMINAL_B, "action_delay_phys_steps": (4, 6), "foot_friction": (0.25, 0.8),
                 "target_rate_limit": _FW_RATE}
SCENARIOS.update({
    "dr_gait_fast_train_v6": {**_FAST_CMD_V3, **_STAND_G2R, "init_pose_mix": (0.0, 1.0),
                              "dr": {**_MODERATE_DR_V3, **_REAL_MASS_DR_C, **_PITCH_ZERO, **_SLOW_SERVO, "target_rate_limit": _FW_RATE},
                              "gait_var": _GAIT_VAR_V2},
    # evaluation on the measured layout: start from the crouch (deploy stand pose) / from the default stance (old firmware, g2c)
    "flat_fast_v4": {**_FAST_CMD_V3, **_STAND_G2R, "dr": _FLAT_REAL_V4},
    "flat_fast_v4_default": {**_FAST_CMD_V3, "dr": _FLAT_REAL_V4},
    "slippery_fast_v4": {**_FAST_CMD_V3, **_STAND_G2R, "dr": {**_FLAT_REAL_V4, "foot_friction": (0.18, 0.22)}},
    "dr_fast_v5": {**_FAST_CMD_V3, **_STAND_G2R, "init_pose_mix": (0.0, 1.0),
                   "dr": {**_MODERATE_DR_V3, **_REAL_MASS_DR_C, **_PITCH_ZERO, **_SLOW_SERVO, "target_rate_limit": _FW_RATE}},
})

# Gait 2 with turning "g2t" (2026-12-22, decisions.md #45; user: remote control, march in place to turn, then walk on). g2r never saw
# a target-heading change: it turns <= 10 deg in 14 s (g2/turn_check) and leans forward more the larger the heading error
# (g2/long_walk). Training: dr_gait_fast_train_v6 with new target headings up to +-90 deg mid-episode, 30 % marching in place;
# the heading-error input is limited to +-0.5 rad (firmware does the same). The evaluation sets are v4 with the same limit.
_TURN = {"heading_error_clip": 0.5}
_GAIT_VAR_TURN = {**_GAIT_VAR_V2, "zero_speed_prob": 0.3, "heading_step_prob": 0.7, "heading_step_range": 1.57}
SCENARIOS.update({
    "dr_turn_fast_train_v1": {**SCENARIOS["dr_gait_fast_train_v6"], **_TURN, "gait_var": _GAIT_VAR_TURN},
    "flat_turn_fast_v1": {**SCENARIOS["flat_fast_v4"], **_TURN},
    "dr_turn_fast_v1": {**SCENARIOS["dr_fast_v5"], **_TURN},
})

# Robustness round "g2t5" (2026-12-23, user: remote-control car steering, stop and stand level after a release, gentle restarts):
# 70 % of the robots follow a random stick (stick_commands.py), IMU mounting tilt up to 4 deg (never trained before, 7-8 deg roll
# read on the robot), friction up to 1.2 (g2t4 stalls in about 6 % of the 90 deg turns, mostly near 0.9).
_STICK_DR = {**SCENARIOS["dr_turn_fast_train_v1"]["dr"], "imu_tilt": (0.0, 0.0698), "foot_friction": (0.15, 1.2)}
SCENARIOS.update({
    "dr_stick_fast_train_v1": {**SCENARIOS["dr_turn_fast_train_v1"], "dr": _STICK_DR, "gait_var": {**_GAIT_VAR_TURN, "stick": {"prob": 0.7}}},
    "flat_stick_fast_v1": {**SCENARIOS["flat_turn_fast_v1"], "gait_var": {"stick": {}}},
    "dr_stick_fast_v1": {**SCENARIOS["dr_turn_fast_v1"], "dr": _STICK_DR, "gait_var": {"stick": {}}},
})

# "g2u" (2026-12-30, user: retrain steer-v1, which shook on the robot). hardware_effects.py: with these errors together the simulation
# reproduces the order of the field logs (irregular targets g2r < g2t4 < g2t8; log_robot_v3.md 2026-12-30). Bumps up to 4 mm every
# 5 cm stand for sole edges and floor joints; no curriculum, every robot keeps one of 8 heights.
_HARDWARE = {"sensor_delay_phys_steps": (0, 5), "joint_vel_from_pos": True, "backlash": (0.0, 0.035), "kp_joint_spread": 0.15,
             "joint_friction": (0.016, 0.08), "torque_xy": 0.04, "torque_z": 0.04, "heading_noise": 0.052, "gyro_noise": (0.0, 0.26),
             "joint_pos_noise": (0.0, 0.0087), "foot_friction_lr": 0.3, "yaw_kick": 0.8}
_FLOOR = {"amplitude": 0.004, "levels": 8, "cols": 32, "tile_size": (3.0, 9.6), "robots_per_tile": 128, "horizontal_scale": 0.05,
          "bump_spacing": 0.05, "init_level_max": 7, "curriculum": False}
_REAL_DR = {**_STICK_DR, "kp_scale": (0.6, 1.4), "kd_scale": (0.5, 2.5), "foot_friction": (0.12, 1.0), "action_delay_phys_steps": (2, 10),
            "obs_noise_ang_vel": 0.03, "obs_noise_joint_pos": 0.003, "imu_tilt": (0.0, 0.105), "joint_offset": (0.0, 0.026),
            "hardware": _HARDWARE, "rough_terrain": _FLOOR}
_FLOOR_EVAL = {**_FLOOR, "cols": 8, "robots_per_tile": 64}
SCENARIOS.update({
    "real_stick_train_v1": {**SCENARIOS["dr_stick_fast_train_v1"], "dr": _REAL_DR},
    "real_stick_v1": {**SCENARIOS["dr_stick_fast_v1"], "dr": {**_REAL_DR, "rough_terrain": _FLOOR_EVAL}},
    "real_walk_v1": {**SCENARIOS["dr_turn_fast_v1"], "dr": {**_REAL_DR, "rough_terrain": _FLOOR_EVAL}},
})

# v2 (2026-12-30): servo ranges fitted to the 50 Hz floor logs. Real target -> position lag 42-52 ms, rms error hip pitch 1.9, knee 4.0,
# ankle 2.2, tail yaw 3.5 deg (20261218_143533); the simulated g2r walk shows the same for kp x0.7-1.4, kd x0.3-1.2 and 25-45 ms of delay
# in all (action + sensor). v1 (kd up to x2.5, up to 75 ms) was far slower than the robot and taught the policy to stand still.
_HARDWARE_V2 = {**_HARDWARE, "sensor_delay_phys_steps": (0, 3), "backlash": (0.0, 0.021)}
_REAL_DR_V2 = {**_REAL_DR, "kp_scale": (0.7, 1.4), "kd_scale": (0.3, 1.2), "action_delay_phys_steps": (3, 8), "hardware": _HARDWARE_V2}
SCENARIOS.update({
    "real_stick_train_v2": {**SCENARIOS["real_stick_train_v1"], "dr": _REAL_DR_V2},
    "real_stick_v2": {**SCENARIOS["real_stick_v1"], "dr": {**_REAL_DR_V2, "rough_terrain": _FLOOR_EVAL}},
    "real_walk_v2": {**SCENARIOS["real_walk_v1"], "dr": {**_REAL_DR_V2, "rough_terrain": _FLOOR_EVAL}},
})

# v3 (2026-12-30): v2 plus slow joint errors. g2u2 was even in simulation, but replaying the real g2t8 log through it still gave 5.8 deg of
# irregular tail targets (g2r 1.5): it copied the wandering joint positions into its targets.
_HARDWARE_V3 = {**_HARDWARE_V2, "joint_pos_drift": 0.06, "target_drift": 0.04}
SCENARIOS["real_stick_train_v3"] = {**SCENARIOS["real_stick_train_v2"], "dr": {**_REAL_DR_V2, "hardware": _HARDWARE_V3}}

# v4: v3 with half the joint wander and weaker yaw kicks. With v3 a third of the training episodes ended in a fall and the policy slowed down.
_HARDWARE_V4 = {**_HARDWARE_V2, "joint_pos_drift": 0.03, "target_drift": 0.02, "yaw_kick": 0.5}
SCENARIOS["real_stick_train_v4"] = {**SCENARIOS["real_stick_train_v2"], "dr": {**_REAL_DR_V2, "hardware": _HARDWARE_V4}}

# v5: v4 with the friction and the yaw torque of the parameter sets for which g2r AND g2t8 both look like their robot logs (friction
# 0.12-0.46, yaw torque 0.02-0.09 N*m): there the simulated g2t8 also swings its tail at 1 Hz (3.4 deg, robot 6.8, g2r 0.3 / 0.1).
_HARDWARE_V5 = {**_HARDWARE_V4, "torque_z": 0.07, "torque_xy": 0.05}
SCENARIOS["real_stick_train_v5"] = {**SCENARIOS["real_stick_train_v2"], "dr": {**_REAL_DR_V2, "foot_friction": (0.10, 0.9), "hardware": _HARDWARE_V5}}

# v6: half of the robots on a real plane, half on the bumps. g2u1-g2u8 only knew the bump mesh, where the soles turn easily: on a plane g2u6
# and g2u8 finished 45 / 90 / 180 deg turns in 64 / 58 % of the cases (g2t8 98 %). The robot logs fit both grounds equally well.
_FLOOR_V6 = {**_FLOOR, "plane_levels": 4}
SCENARIOS["real_stick_train_v6"] = {**SCENARIOS["real_stick_train_v5"], "dr": {**SCENARIOS["real_stick_train_v5"]["dr"], "foot_friction": (0.10, 1.0), "rough_terrain": _FLOOR_V6}}
# v7: v6 with grippier soles (up to 1.2). There is no hip yaw joint, so every turn slides the soles: g2u12 turned 15 deg/s at friction
# 0.2-0.5 but only 7.5 at 0.8-1.2 (g2t8 27 / 19).
SCENARIOS["real_stick_train_v7"] = {**SCENARIOS["real_stick_train_v6"], "dr": {**SCENARIOS["real_stick_train_v6"]["dr"], "foot_friction": (0.10, 1.2)}}
# v8: v7 with body torques up to 0.10 N*m about x and y (v5-v7: 0.05). Half of the falls of g2u14/g2u15 under the robot-matched conditions
# came from 5 of 48 parameter sets; with torque_xy 0.039-0.095 they fell in 9.6 % of the runs, below that in 3.5 %.
SCENARIOS["real_stick_train_v8"] = {**SCENARIOS["real_stick_train_v7"], "dr": {**SCENARIOS["real_stick_train_v7"]["dr"], "hardware": {**_HARDWARE_V5, "torque_xy": 0.10}}}
# v9: v8 plus two differences between simulation and robot found on 2026-12-30: the firmware keeps the joint targets inside the joint range,
# and the +-60 deg ankle range is no wall (g2u18 rested on it for 40 % of the gait; without it the results stayed the same).
_JOINT_RANGE_REAL = {"firmware_target_clip": True, "ankle_stop_extra": 0.26}
SCENARIOS["real_stick_train_v9"] = {**SCENARIOS["real_stick_train_v8"], "dr": {**SCENARIOS["real_stick_train_v8"]["dr"], "hardware": {
    **SCENARIOS["real_stick_train_v8"]["dr"]["hardware"], **_JOINT_RANGE_REAL}}}
# v10: v9 with half of the robots on sampled commands (3-6 s of steady walking; the random stick mostly gives short pushes), commands up to
# 0.12 m/s and a quarter of the episodes without hardware errors: g2u policies stayed at 7 cm/s when the stick is held at 0.10 m/s.
_V9 = SCENARIOS["real_stick_train_v9"]
SCENARIOS["real_stick_train_v10"] = {**_V9, "cmd_vx_range": (0.05, 0.12), "gait_var": {**_V9["gait_var"], "stick": {"prob": 0.5}},
                                     "dr": {**_V9["dr"], "hardware": {**_V9["dr"]["hardware"], "clean_prob": 0.25}}}
for _k in ("real_stick", "real_walk"):  # evaluation on the same mixed floor
    SCENARIOS[f"{_k}_v3"] = {**SCENARIOS[f"{_k}_v2"], "dr": {**SCENARIOS["real_stick_train_v6"]["dr"], "rough_terrain": {**_FLOOR_EVAL, "plane_levels": 4}}}
