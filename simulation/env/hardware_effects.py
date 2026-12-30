"""Real-hardware effects found by comparing robot v3 field logs with the simulation (2026-12-30, docs/backlog.md #46).

Off unless ``cfg.dr.hardware`` is a dict. On the real robot steer-v1 (g2t8) shook with irregular leg / tail commands while
straight-v1 (g2r) walked evenly; no single error of the older randomisation reproduced that. Together the effects below do: the
irregular part of the joint targets is about twice as large for g2t8 as for g2r, mostly because g2t8 answers small yaw
disturbances with large leg / tail motions and the loop delay amplifies them.

Every range is sampled per episode, uniformly; keys that are missing stay off.

- ``sensor_delay_phys_steps`` (lo, hi): age of gyro, gravity, heading and joint readings in 5 ms physics steps.
- ``joint_vel_from_pos`` (bool): joint velocity = difference of two reported positions / 20 ms, as in the firmware.
- ``backlash`` (lo, hi) [rad]: dead zone of the servo around its target (gear play).
- ``kp_joint_spread`` (float): stiffness of each joint times 1 +- value.
- ``joint_friction`` (lo, hi): joint friction coefficient.
- ``torque_xy`` / ``torque_z`` (float) [N m]: largest std of a random torque on the torso (50 ms correlation) that stands for
  sole edges, floor joints and cables, which the box soles on a plane do not have.
- ``heading_noise`` (float) [rad]: largest std of a slow (0.2 s) error of the heading-error input.
- ``gyro_noise`` (lo, hi) [rad/s], ``joint_pos_noise`` (lo, hi) [rad]: white noise std on top of ``obs_noise_*``.
- ``joint_pos_drift`` / ``target_drift`` (float) [rad]: largest std of a slow (0.15 s) error of the reported joint positions / of the
  target the servo really follows. On the robot the joints wander by several degrees; g2t8 copied that into its next targets.
- ``foot_friction_lr`` (float): left / right sole friction times 1 +- value (once per env at startup).
- ``yaw_kick`` (float) [rad/s]: every push also changes the yaw rate by up to +- value.
- ``clean_prob`` (float): share of the episodes without sensor errors, backlash, slow errors and random torques.
- ``firmware_target_clip`` (bool): joint targets stay inside the joint range, as in the firmware (controller.c). Without it a policy can
  ask for more torque than the robot gives by commanding a target beyond the range.
- ``ankle_stop_extra`` (float) [rad]: moves the ankle stops this far beyond the joint range. The range (+-60 deg) is a design value, not a
  measured stop (backlog #13); in simulation it is a wall that carries weight for free, and g2u18 leaned on it for half of the gait.

Only the ``student`` observation sees the sensor errors; the teacher / critic keep the true state.
"""
from __future__ import annotations

import math

import torch

import core.interface as itf

KEYS = {"sensor_delay_phys_steps", "joint_vel_from_pos", "backlash", "kp_joint_spread", "joint_friction", "torque_xy", "torque_z",
        "heading_noise", "gyro_noise", "joint_pos_noise", "joint_pos_drift", "target_drift", "foot_friction_lr", "yaw_kick",
        "firmware_target_clip", "ankle_stop_extra", "clean_prob"}
TORQUE_TAU_S, HEADING_TAU_S, DRIFT_TAU_S = 0.05, 0.2, 0.15


class HardwareEffects:
    def __init__(self, env, cfg: dict):
        unknown = set(cfg) - KEYS
        if unknown:
            raise ValueError(f"unknown dr.hardware keys {sorted(unknown)}")
        if env.cfg.obs_version != 2:
            raise ValueError("dr.hardware needs interface v2")
        self.env, self.c = env, cfg
        n, j, dev = env.num_envs, env.num_legs, env.device
        self.ix = torch.arange(n, device=dev)
        d = int(cfg.get("sensor_delay_phys_steps", (0, 0))[1])
        self.delay = torch.zeros(n, dtype=torch.long, device=dev)
        self.hist = torch.zeros(d + 1, n, 7 + j, device=dev)  # gyro 3, gravity 3, heading 1, joints
        self.backlash = torch.zeros(n, 1, device=dev)
        self.gyro_std, self.q_std, self.heading_std = (torch.zeros(n, 1, device=dev) for _ in range(3))
        self.torque_std, self.torque = torch.zeros(n, 3, device=dev), torch.zeros(n, 3, device=dev)
        self.heading_err = torch.zeros(n, 1, device=dev)
        self.prev_q = torch.zeros(n, j, device=dev)
        self.drift = {k: (torch.zeros(n, 1, device=dev), torch.zeros(n, j, device=dev)) for k in ("joint_pos_drift", "target_drift") if cfg.get(k)}
        self.fresh = torch.ones(n, dtype=torch.bool, device=dev)
        self.base_id = torch.tensor([env.base_body_id], dtype=torch.int32, device=dev)
        self.torque_on = bool(cfg.get("torque_xy") or cfg.get("torque_z"))
        if cfg.get("foot_friction_lr"):
            self._split_foot_friction(float(cfg["foot_friction_lr"]))
        hard = env.robot.data.joint_pos_limits.torch[:, env.leg_ids].clone()  # before the ankle stops move
        self.target_range = (hard[..., 0], hard[..., 1]) if cfg.get("firmware_target_clip") else None
        if cfg.get("ankle_stop_extra"):
            extra = float(cfg["ankle_stop_extra"])
            ids = [i for i in env.leg_ids if "ankle" in env.robot.joint_names[i]]
            lim = env.robot.data.joint_pos_limits.torch[:, ids].clone()
            lim[..., 0] -= extra
            lim[..., 1] += extra
            env.robot.write_joint_position_limit_to_sim_index(limits=lim.contiguous(), joint_ids=ids)

    def clip_target(self, target: torch.Tensor) -> torch.Tensor:
        """The firmware's clamp of the policy targets (before its rate limit)."""
        return target if self.target_range is None else target.clamp(*self.target_range)

    def _split_foot_friction(self, spread: float) -> None:
        import warp as wp

        env, n = self.env, self.env.num_envs
        view = env.robot.root_view
        shapes = [env.robot._physics_sim_view.create_rigid_body_view(lp).max_shapes for lp in view.link_paths[0]]
        mats = wp.to_torch(view.get_material_properties()).clone()  # [N, shapes, 3], CPU
        k = (torch.rand(n) * 2.0 - 1.0) * spread
        for i, nm in enumerate(env.rb.FOOT_BODY_NAMES):
            b = env.robot.find_bodies(nm)[0][0]
            s = slice(sum(shapes[:b]), sum(shapes[:b]) + shapes[b])
            # 0.01 steps: PhysX limits the number of different materials
            mats[:, s, :2] = (mats[:, s, :2] * (1.0 + (1 - 2 * i) * k).view(-1, 1, 1) * 100.0).round() / 100.0
        view.set_material_properties(wp.from_torch(mats, dtype=wp.float32), wp.from_torch(torch.arange(n, dtype=torch.int32), dtype=wp.int32))

    def _state(self) -> torch.Tensor:
        env, d = self.env, self.env.robot.data
        w = itf.root_to_canonical(d.root_ang_vel_b.torch, env.rb.INIT_YAW)
        g = itf.root_to_canonical(d.projected_gravity_b.torch, env.rb.INIT_YAW)
        yaw = d.heading_w.torch - env.rb.INIT_YAW
        return torch.cat((w, g, yaw.unsqueeze(-1), d.joint_pos.torch[:, env.leg_ids]), dim=-1)

    def reset(self, ids: torch.Tensor) -> None:
        """After the env has sampled its own randomisation for ``ids``."""
        env, c, k, dev = self.env, self.c, len(ids), self.env.device

        def u(lo_hi, *shape):
            return torch.empty(k, *shape, device=dev).uniform_(*lo_hi)

        if "sensor_delay_phys_steps" in c:
            lo, hi = c["sensor_delay_phys_steps"]
            self.delay[ids] = torch.randint(int(lo), int(hi) + 1, (k,), device=dev)
        for key, buf in (("backlash", self.backlash), ("gyro_noise", self.gyro_std), ("joint_pos_noise", self.q_std)):
            if key in c:
                buf[ids] = u(c[key], 1)
        if "heading_noise" in c:
            self.heading_std[ids] = u((0.0, c["heading_noise"]), 1)
        self.heading_err[ids] = 0.0
        for key, (std, x) in self.drift.items():
            std[ids] = u((0.0, c[key]), 1)
            x[ids] = 0.0
        if self.torque_on:
            self.torque_std[ids, :2] = u((0.0, c.get("torque_xy", 0.0)), 1)
            self.torque_std[ids, 2:] = u((0.0, c.get("torque_z", 0.0)), 1)
            self.torque[ids] = 0.0
        if "kp_joint_spread" in c:
            s = float(c["kp_joint_spread"])
            for i, (act, defaults) in enumerate(zip(env._actuators, env._act_defaults)):
                base = defaults[0][ids] * env._gain_scale[ids, :1]
                act.stiffness[ids] = base * (1.0 + u((-s, s), base.shape[1]))
        if "joint_friction" in c:
            env.robot.write_joint_friction_coefficient_to_sim_index(
                joint_friction_coeff=u(c["joint_friction"], 1).expand(-1, env.num_legs).contiguous(), joint_ids=env.leg_ids,
                env_ids=ids.to(torch.int32))
        if c.get("clean_prob"):
            clean = ids[torch.rand(k, device=dev) < float(c["clean_prob"])]
            self.delay[clean] = 0
            for buf in (self.backlash, self.gyro_std, self.q_std, self.heading_std, self.torque_std, *(std for std, _ in self.drift.values())):
                buf[clean] = 0.0
        self.fresh[ids] = True

    def control_step(self) -> None:
        """Once per control step, before the physics steps: the slow errors and the random torque on the torso."""
        for key, (std, x) in self.drift.items():
            a = math.exp(-self.env.step_dt / DRIFT_TAU_S)
            self.drift[key] = (std, a * x + math.sqrt(1.0 - a * a) * torch.randn_like(x))
        if not self.torque_on:
            return
        a = math.exp(-self.env.step_dt / TORQUE_TAU_S)
        self.torque = a * self.torque + math.sqrt(1.0 - a * a) * torch.randn_like(self.torque)
        self.env.robot.permanent_wrench_composer.set_forces_and_torques_index(
            torques=(self.torque * self.torque_std).unsqueeze(1).contiguous(), body_ids=self.base_id)

    def physics_step(self, target: torch.Tensor) -> torch.Tensor:
        """Once per physics step: record the sensors, return the target the servo acts on."""
        s = self._state()
        self.hist = torch.roll(self.hist, 1, dims=0)
        self.hist[0] = s
        if "target_drift" in self.drift:
            std, x = self.drift["target_drift"]
            target = target + std * x
        if "backlash" in self.c:
            q = s[:, 7:]
            e = target - q
            target = q + torch.sign(e) * (e.abs() - self.backlash).clamp_min(0.0)
        return target

    def push(self, vel: torch.Tensor) -> None:
        if self.c.get("yaw_kick"):
            vel[:, 5] += (torch.rand(len(vel), device=vel.device) * 2.0 - 1.0) * float(self.c["yaw_kick"])

    def sense(self, clean: torch.Tensor) -> torch.Tensor:
        """The true v1 observation -> what the sensors report (delay, noise; joint velocity follows in ``finish``)."""
        env, sl = self.env, self.env.layout.slices()
        now = self._state()
        if bool(self.fresh.any()):  # no older readings after a reset
            self.hist[:, self.fresh] = now[self.fresh]
        old = torch.where((self.delay == 0).unsqueeze(-1), now, self.hist[(self.delay - 1).clamp_min(0), self.ix])
        o = clean.clone()
        o[:, sl["base_ang_vel"]] = old[:, :3] + self.gyro_std * torch.randn_like(old[:, :3])
        o[:, sl["projected_gravity"]] = old[:, 3:6]
        o[:, sl["joint_pos_rel"]] = old[:, 7:] - env.default_leg_pos + self.q_std * torch.randn_like(old[:, 7:])
        if "joint_pos_drift" in self.drift:
            std, x = self.drift["joint_pos_drift"]
            o[:, sl["joint_pos_rel"]] += std * x
        a = math.exp(-env.step_dt / HEADING_TAU_S)
        self.heading_err = a * self.heading_err + math.sqrt(1.0 - a * a) * torch.randn_like(self.heading_err)
        turned = itf.wrap_angle(now[:, 6:7] - old[:, 6:7])  # an older heading is a larger / smaller error
        err = itf.wrap_angle(env.heading_error.unsqueeze(-1) + turned + self.heading_std * self.heading_err)
        clip = env.cfg.heading_error_clip
        o[:, sl["heading_error"]] = err if clip is None else err.clamp(-clip, clip)
        return o

    def finish(self, noisy: torch.Tensor) -> torch.Tensor:
        """Last step before the history: joint velocity from the reported positions."""
        sl = self.env.layout.slices()
        q = noisy[:, sl["joint_pos_rel"]]
        if self.c.get("joint_vel_from_pos"):
            noisy = noisy.clone()
            noisy[:, sl["joint_vel"]] = torch.where(self.fresh.unsqueeze(-1), torch.zeros_like(q), (q - self.prev_q) / self.env.step_dt)
        self.prev_q = q.clone()
        self.fresh[:] = False
        return noisy
