"""Gait-quality metrics of a rollout (teacher review, robot v3 onward; backlog #31).

``GaitQualityTracker.update(env, step, term)`` is a ``frame_cb`` for ``simulation.rollout.run_first_episodes`` (or
can be called after every ``env.step`` by any script). It follows the first episode of every env and measures what
the walk tracker does not:

* foot gap: lateral distance between the two sole boxes (URDF collision boxes, frame of the current heading) while their footprints
  overlap in x; ``touch`` = gap < 2 mm with the soles at about the same height (the feet can hit each other);
* sole tilt: |roll| / |pitch| of the foot at touchdown, and |roll| of the feet while in contact (rocking on an edge);
* swing apex: highest lift of the lowest sole corner over the other foot's lowest corner, per swing;
* stance slip: horizontal speed (world frame) of a sole centre that stays in contact; body yaw rate (gait wobble);
* capture point xi = CoM + v_CoM * Tc (whole body, Tc = sqrt(z_CoM / g)) relative to the inner edge of the stance
  sole (+ = over the sole) in single support: at lift-off of the other foot, the minimum per single-support phase,
  and the fraction of single-support time with xi more than 10 mm outside.

* actuators (robot v3 teacher with torso lean): fraction of time any joint runs above 80 % of the servo speed cap,
  any joint saturates (actuator model clipped the torque), any joint exceeds the rated torque; peak knee and tail yaw
  speed; largest torso roll and tail yaw excursion.

Measurements start after ``settle_s`` (the gait ramps up after reset). ``summary()`` returns per-env tensors in SI
units (m, m/s, rad) with keys prefixed ``q_``; ``aggregate_quality`` turns them into report numbers (mm, deg).
"""

from __future__ import annotations

import math

import torch

G = 9.81
TOUCH_GAP = 0.002
"""[m] lateral sole gap below which the feet count as touching (when the footprints overlap and heights match)."""
CP_OUT = 0.010
"""[m] capture point outside the stance sole by more than this counts as an excursion."""
RATED_TORQUE = 0.294
"""[N m] HD-1910-C001 rated torque at 6 V (``hardware/AGENTS.md``)."""
FAST = 0.8
"""Joint speed above this fraction of the servo speed cap counts as fast."""


def _quat_rotate(q_xyzw: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """Rotate vectors v (..., 3) by unit quaternions q (..., 4) in x, y, z, w order (Isaac Lab 3.0)."""
    xyz, w = q_xyzw[..., :3], q_xyzw[..., 3:4]
    t = 2.0 * torch.cross(xyz, v, dim=-1)
    return v + w * t + torch.cross(xyz, t, dim=-1)


class GaitQualityTracker:
    def __init__(self, env, settle_s: float = 2.0):
        rb, dev, n = env.rb, env.device, env.num_envs
        self.cap = env.cfg.dr.actuator_velocity_limit or rb.LEG_VELOCITY_LIMIT
        names = list(rb.ACTION_JOINT_NAMES)
        self.knee_ids = [i for i, nm in enumerate(names) if "knee" in nm]
        self.tail_yaw_id = names.index("tail_yaw") if "tail_yaw" in names else None
        self.dev, self.n, self.dt, self.settle_s = dev, n, env.step_dt, settle_s
        self.foot_ids = [env.robot.find_bodies(nm)[0][0] for nm in rb.FOOT_BODY_NAMES]
        self.mass = env.robot.data.body_mass.torch[0].to(dev)
        self.tc = math.sqrt(rb.WHOLE_BODY_COM_HEIGHT / G)
        half_l, half_w = rb.FOOT_LENGTH_FWD, rb.FOOT_WIDTH / 2
        off, z = rb.FOOT_LATERAL_OFFSET, -rb.ANKLE_HEIGHT  # sole bottom plane in the foot frame
        corners = []
        for s in (1.0, -1.0):  # left foot offset +y, right foot -y (the right foot is the same part turned 180 deg)
            corners.append([[sx * half_l, s * off + sy * half_w, z] for sx in (1, -1) for sy in (1, -1)])
        self.corners = torch.tensor(corners, device=dev)  # [2, 4, 3]
        self.center = torch.tensor([[0.0, off, z], [0.0, -off, z]], device=dev)  # [2, 3]
        z0 = lambda *s: torch.zeros((n,) + s, device=dev)  # noqa: E731
        self.done = torch.zeros(n, dtype=torch.bool, device=dev)
        self.frames = z0()
        self.prev_contact = torch.zeros(n, 2, dtype=torch.bool, device=dev)
        self.prev_center_w = z0(2, 3)
        # accumulators
        self.ov_frames, self.gap_sum, self.touch = z0(), z0(), z0()
        self.gap_min = torch.full((n,), 1.0, device=dev)
        self.td_n, self.td_roll, self.td_pitch = z0(), z0(), z0()
        self.td_roll_max = z0()
        self.ct_frames, self.ct_roll = z0(), z0()
        self.apex_cur = z0(2)
        self.apex_n, self.apex_sum, self.apex_sq = z0(), z0(), z0()
        self.apex_min = torch.full((n,), 1.0, device=dev)
        self.slip_frames, self.slip_sum = z0(), z0()
        self.prev_heading = z0()
        self.yaw_frames, self.yaw_sum = z0(), z0()
        self.ss_frames, self.ss_out = z0(), z0()
        self.lo_n, self.lo_sum = z0(), z0()
        self.lo_min = torch.full((n,), 1.0, device=dev)
        self.ph_min = torch.full((n,), float("inf"), device=dev)
        self.ph_n, self.ph_sum = z0(), z0()
        self.walk_frames = z0()
        self.fast, self.sat, self.over = z0(), z0(), z0()
        self.knee_vmax, self.tail_vmax, self.roll_max, self.tail_amp = z0(), z0(), z0(), z0()
        self.last: dict[str, torch.Tensor] = {}
        """Per-env values of the latest frame (for video overlays): heading-frame sole corners, CoM, xi, contacts."""

    @torch.no_grad()
    def update(self, env, step: int = 0, term=None) -> None:
        d = env.robot.data
        t = env.episode_length_buf.float() * env.step_dt
        reset_now = env.episode_length_buf == 0  # auto-reset happened in this step: the state is a new episode
        self.done |= reset_now & (self.frames > 0)
        live = ~self.done & ~reset_now
        meas = live & (t >= self.settle_s)
        self.frames += live.float()

        # heading frame: origin at the spawn point, x along the robot's current heading (a robot that turned still gets
        # its foot gap and capture point measured across its own feet)
        h = env.heading
        ch, sh = torch.cos(h), torch.sin(h)

        def to_head(p):  # world [N, ..., 3] -> heading frame
            p = p - env.spawn_origins.view(-1, *([1] * (p.dim() - 2)), 3)
            c, s = ch.view(-1, *([1] * (p.dim() - 2))), sh.view(-1, *([1] * (p.dim() - 2)))
            return torch.stack((c * p[..., 0] + s * p[..., 1], -s * p[..., 0] + c * p[..., 1], p[..., 2]), dim=-1)

        pos = d.body_link_pos_w.torch[:, self.foot_ids]  # [N, 2, 3]
        quat = d.body_link_quat_w.torch[:, self.foot_ids]  # [N, 2, 4]
        cw = pos.unsqueeze(2) + _quat_rotate(quat.unsqueeze(2).expand(-1, -1, 4, -1), self.corners.expand(self.n, -1, -1, -1))
        corners = to_head(cw)  # [N, 2, 4, 3]
        contact = env.foot_in_contact()  # [N, 2]
        td = env.first_contact  # touchdowns of this step [N, 2]

        # --- foot gap (footprints overlapping in x, soles within 15 mm in height)
        xl, xr = corners[:, 0, :, 0], corners[:, 1, :, 0]
        x_ov = (xl.min(1).values < xr.max(1).values) & (xr.min(1).values < xl.max(1).values)
        gap = corners[:, 0, :, 1].min(1).values - corners[:, 1, :, 1].max(1).values
        zl, zr = corners[:, 0, :, 2].min(1).values, corners[:, 1, :, 2].min(1).values
        m = meas & x_ov
        self.ov_frames += m.float()
        self.gap_sum += torch.where(m, gap, 0.0)
        self.gap_min = torch.where(m, torch.minimum(self.gap_min, gap), self.gap_min)
        self.touch += (m & (gap < TOUCH_GAP) & ((zl - zr).abs() < 0.015)).float()

        # --- sole tilt: foot y axis z component = sin(roll), x axis z component = -sin(pitch)
        ex = _quat_rotate(quat, torch.tensor([1.0, 0.0, 0.0], device=self.dev).expand(self.n, 2, 3))
        ey = _quat_rotate(quat, torch.tensor([0.0, 1.0, 0.0], device=self.dev).expand(self.n, 2, 3))
        roll = torch.asin(ey[..., 2].clamp(-1, 1)).abs()
        pitch = torch.asin(ex[..., 2].clamp(-1, 1)).abs()
        tdm = td & meas.unsqueeze(1)
        self.td_n += tdm.float().sum(1)
        self.td_roll += (roll * tdm).sum(1)
        self.td_pitch += (pitch * tdm).sum(1)
        self.td_roll_max = torch.maximum(self.td_roll_max, (roll * tdm).max(1).values)
        cm = contact & meas.unsqueeze(1)
        self.ct_frames += cm.float().sum(1)
        self.ct_roll += (roll * cm).sum(1)

        # --- swing apex: lowest corner over the other foot's lowest corner
        low = torch.stack((zl, zr), 1)
        rel = low - low.flip(1)
        air = ~contact
        self.apex_cur = torch.where(air, torch.maximum(self.apex_cur, rel), self.apex_cur)
        a = self.apex_cur
        self.apex_n += tdm.float().sum(1)
        self.apex_sum += (a * tdm).sum(1)
        self.apex_sq += (a * a * tdm).sum(1)
        self.apex_min = torch.where(tdm.any(1), torch.minimum(self.apex_min, torch.where(tdm, a, 1.0).min(1).values),
                                    self.apex_min)
        self.apex_cur = torch.where(td | reset_now.unsqueeze(1), torch.zeros_like(a), a)

        # --- stance slip: sole centre speed while the foot stays in contact, from a WORLD-frame difference (the heading
        # frame turns about the spawn point with the body yaw: a still foot d m away would move at d * yaw rate in it;
        # before 2026-12-14 q_slip used it and read 14.5 instead of 1.4 mm/s, control/flat_pipeline/log_robot_v3.md #11)
        center_w = pos + _quat_rotate(quat, self.center.expand(self.n, -1, -1))
        stay = contact & self.prev_contact & meas.unsqueeze(1)
        v = (center_w[..., :2] - self.prev_center_w[..., :2]).norm(dim=-1) / self.dt
        self.slip_frames += stay.float().sum(1)
        self.slip_sum += (v * stay).sum(1)
        # --- body yaw rate (mean |d heading / dt|): the gait's yaw wobble
        dh = torch.remainder(h - self.prev_heading + math.pi, 2 * math.pi) - math.pi
        self.yaw_frames += meas.float()
        self.yaw_sum += meas * dh.abs() / self.dt
        self.prev_center_w = center_w.clone()
        self.prev_heading = h.clone()

        # --- capture point in single support
        mass = self.mass
        com = (d.body_com_pos_w.torch * mass.view(1, -1, 1)).sum(1) / mass.sum()
        vcom = (d.body_com_lin_vel_w.torch * mass.view(1, -1, 1)).sum(1) / mass.sum()
        com_h = to_head(com.unsqueeze(1))[:, 0]
        vy = -sh * vcom[:, 0] + ch * vcom[:, 1]
        vx = ch * vcom[:, 0] + sh * vcom[:, 1]
        xi_y = com_h[:, 1] + vy * self.tc
        inner_l = corners[:, 0, :, 1].min(1).values  # left sole inner edge (toward -y)
        inner_r = corners[:, 1, :, 1].max(1).values
        margin_st = torch.stack((xi_y - inner_l, inner_r - xi_y), 1)  # margin if foot k is the stance foot
        single = contact[:, 0] ^ contact[:, 1]
        st = torch.where(contact[:, 0], 0, 1)
        margin = margin_st.gather(1, st.view(-1, 1))[:, 0]
        ssm = meas & single
        self.walk_frames += meas.float()
        self.ss_frames += ssm.float()
        self.ss_out += (ssm & (margin < -CP_OUT)).float()
        # lift-off of foot k with the other foot in contact: margin over the other (stance) foot
        lift = self.prev_contact & ~contact & contact.flip(1) & meas.unsqueeze(1)
        lo = torch.where(lift, margin_st.flip(1), 0.0)
        self.lo_n += lift.float().sum(1)
        self.lo_sum += lo.sum(1)
        self.lo_min = torch.where(lift.any(1), torch.minimum(self.lo_min, torch.where(lift, margin_st.flip(1), 1.0).min(1).values),
                                  self.lo_min)
        self.ph_min = torch.where(ssm, torch.minimum(self.ph_min, margin), self.ph_min)
        end = ~ssm & torch.isfinite(self.ph_min)
        self.ph_n += end.float()
        self.ph_sum += torch.where(end, self.ph_min, 0.0)
        self.ph_min = torch.where(end, torch.full_like(self.ph_min, float("inf")), self.ph_min)

        # --- actuators, torso roll, tail excursion
        vel, tq = env.leg_vel.abs(), env.leg_torque.abs()
        mf = meas.float()
        self.fast += mf * (vel > FAST * self.cap).any(-1).float()
        self.sat += mf * env.leg_saturated.any(-1).float()
        self.over += mf * (tq > RATED_TORQUE).any(-1).float()
        self.knee_vmax = torch.where(meas, torch.maximum(self.knee_vmax, vel[:, self.knee_ids].max(-1).values), self.knee_vmax)
        body_roll = torch.asin(env.projected_gravity[:, 1].clamp(-1, 1)).abs()
        self.roll_max = torch.where(meas, torch.maximum(self.roll_max, body_roll), self.roll_max)
        if self.tail_yaw_id is not None:
            j = self.tail_yaw_id
            self.tail_vmax = torch.where(meas, torch.maximum(self.tail_vmax, vel[:, j]), self.tail_vmax)
            ex = (env.leg_pos[:, j] - env.default_leg_pos[:, j]).abs()
            self.tail_amp = torch.where(meas, torch.maximum(self.tail_amp, ex), self.tail_amp)

        self.prev_contact = contact.clone()
        self.last = {"corners": corners, "contact": contact, "com": com_h, "xi": torch.stack(
            (com_h[:, 0] + vx * self.tc, xi_y), 1), "gap": torch.where(x_ov, gap, torch.nan), "margin":
            torch.where(single, margin, torch.nan), "roll": roll, "single": single}

    def summary(self) -> dict[str, torch.Tensor]:
        """Per-env first-episode metrics [N] (SI units); NaN where an event never happened."""
        def div(a, b):
            return torch.where(b > 0, a / b.clamp_min(1), torch.full_like(a, float("nan")))
        nan = torch.full((self.n,), float("nan"), device=self.dev)
        apex_mean = div(self.apex_sum, self.apex_n)
        return {
            "q_gap_mean": div(self.gap_sum, self.ov_frames),
            "q_gap_min": torch.where(self.ov_frames > 0, self.gap_min, nan),
            "q_touch_frac": div(self.touch, self.walk_frames),
            "q_td_roll": div(self.td_roll, self.td_n),
            "q_td_roll_max": torch.where(self.td_n > 0, self.td_roll_max, nan),
            "q_td_pitch": div(self.td_pitch, self.td_n),
            "q_contact_roll": div(self.ct_roll, self.ct_frames),
            "q_apex_mean": apex_mean,
            "q_apex_std": div(self.apex_sq, self.apex_n).sub(apex_mean.square()).clamp_min(0).sqrt(),
            "q_apex_min": torch.where(self.apex_n > 0, self.apex_min, nan),
            "q_slip": div(self.slip_sum, self.slip_frames),
            "q_yaw_rate": div(self.yaw_sum, self.yaw_frames),
            "q_single_frac": div(self.ss_frames, self.walk_frames),
            "q_cp_out_frac": div(self.ss_out, self.ss_frames),
            "q_liftoff_margin": div(self.lo_sum, self.lo_n),
            "q_liftoff_margin_min": torch.where(self.lo_n > 0, self.lo_min, nan),
            "q_phase_min_margin": div(self.ph_sum, self.ph_n),
            "q_fast_frac": div(self.fast, self.walk_frames),
            "q_sat_frac": div(self.sat, self.walk_frames),
            "q_over_rated_frac": div(self.over, self.walk_frames),
            "q_knee_vmax": torch.where(self.walk_frames > 0, self.knee_vmax, nan),
            "q_tail_vmax": torch.where(self.walk_frames > 0, self.tail_vmax, nan),
            "q_torso_roll_max": torch.where(self.walk_frames > 0, self.roll_max, nan),
            "q_tail_yaw_max": torch.where(self.walk_frames > 0, self.tail_amp, nan),
        }


_MM = {"q_gap_mean", "q_gap_min", "q_apex_mean", "q_apex_std", "q_apex_min", "q_liftoff_margin",
       "q_liftoff_margin_min", "q_phase_min_margin"}
_DEG = {"q_td_roll", "q_td_roll_max", "q_td_pitch", "q_contact_roll", "q_torso_roll_max", "q_tail_yaw_max"}
_RAD_S = {"q_knee_vmax", "q_tail_vmax"}
_DEG_S = {"q_yaw_rate"}
_MM_S = {"q_slip"}


def aggregate_quality(ep: dict[str, torch.Tensor], mask: torch.Tensor | None = None) -> dict:
    """Median and p10/p90 over episodes of every ``q_`` metric, in mm, deg, mm/s or % (report units)."""
    out = {}
    for k, v in ep.items():
        if not k.startswith("q_"):
            continue
        x = v if mask is None else v[mask.bool()]
        x = x[torch.isfinite(x)].float()
        if x.numel() == 0:
            continue
        f = 1000.0 if (k in _MM or k in _MM_S) else (180.0 / math.pi if (k in _DEG or k in _DEG_S) else
                                                     (1.0 if k in _RAD_S else 100.0))
        unit = ("mm" if k in _MM else "mm_s" if k in _MM_S else "deg" if k in _DEG else "deg_s" if k in _DEG_S
                else "rad_s" if k in _RAD_S else "pct")
        q = torch.quantile(x, torch.tensor([0.1, 0.5, 0.9], device=x.device)) * f
        out[f"{k[2:]}_{unit}"] = {"p10": round(float(q[0]), 2), "median": round(float(q[1]), 2), "p90": round(float(q[2]), 2)}
    return out
