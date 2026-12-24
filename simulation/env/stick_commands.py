"""Remote-control commands for training (robot v3, 2026-12-23): a random "stick" with the steering of deploy/stick_sim mode 4.

Off unless ``cfg.gait_var.stick`` is set. A share ``prob`` of the robots gets these commands, the others keep the sampled ones.
The stick is pushed forward, sideways or both, from quick taps to several seconds, with pauses chosen around the moment at which
the robot stops, because a push right after a stop is the hardest case for the battery.

- Sideways: the target heading stays a fixed angle ahead (22-28.6 deg, 5-18 deg while walking). Forward: speed command.
- Turning (heading error > 20 deg until < 10 deg): speed 0, as in the firmware.
- ``linger_s`` after the release the gait clock stops and the joints blend to the level start pose (``init_pose_offset``) within
  ``pose_in_s``; at the next push they blend back within ``pose_out_s`` while speed and turning commands grow over ``soft_s``.
"""
from __future__ import annotations

import math

import torch

import core.interface as itf

DEFAULTS = {"prob": 1.0, "vx_full_prob": 0.5, "linger_s": 1.0, "soft_s": 1.0, "pose_in_s": 0.5, "pose_out_s": 1.0}


class StickCommands:
    def __init__(self, env, cfg: dict):
        unknown = set(cfg) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown stick settings {sorted(unknown)}")
        if env.cfg.init_pose_offset is None:
            raise ValueError("gait_var.stick needs init_pose_offset (the standing pose)")
        self.env, self.c = env, {**DEFAULTS, **cfg}
        n, dev = env.num_envs, env.device
        z = lambda v=0.0: torch.full((n,), v, device=dev)  # noqa: E731
        self.active, self.on, self.fwd, self.turning, self.still = (torch.zeros(n, dtype=torch.bool, device=dev) for _ in range(5))
        self.next, self.side, self.angle, self.hold, self.idle, self.pose_w, self.vx, self.freq = (z() for _ in range(8))
        self.stepping_s = z(10.0)
        zero = torch.zeros(1, env.default_leg_pos.shape[-1], device=dev)
        d0 = itf.action_to_joint_targets(zero, zero)
        self.pose = torch.tensor(env.cfg.init_pose_offset, dtype=torch.float32, device=dev) / (itf.action_to_joint_targets(zero + 1.0, zero) - d0)

    def _u(self, lo: float, hi: float) -> torch.Tensor:
        return lo + (hi - lo) * torch.rand(self.env.num_envs, device=self.env.device)

    def _mix(self, *parts: tuple[float, float, float]) -> torch.Tensor:
        """Durations [s]: (probability, low, high) per part."""
        u, out, start = self._u(0.0, 1.0), self._u(*parts[-1][1:]), 0.0
        for p, lo, hi in parts[:-1]:
            out = torch.where((u >= start) & (u < start + p), self._u(lo, hi), out)
            start += p
        return out

    @property
    def soft(self) -> torch.Tensor:
        return (self.stepping_s / self.c["soft_s"]).clamp(max=1.0)

    @property
    def restarting(self) -> torch.Tensor:
        """The first second of stepping after standing still."""
        return self.active & ~self.still & (self.stepping_s < self.c["soft_s"])

    def reset(self, ids: torch.Tensor) -> None:
        """After the env has sampled its own commands and the target heading for ``ids``."""
        env, n, dev = self.env, len(ids), self.env.device
        self.active[ids] = torch.rand(n, device=dev) < self.c["prob"]
        for b in (self.on, self.fwd, self.turning, self.still):
            b[ids] = False
        for f in (self.side, self.idle, self.pose_w):
            f[ids] = 0.0
        self.stepping_s[ids] = 10.0
        self.next[ids] = 1.0 + 0.6 * torch.rand(n, device=dev)
        lo, hi = env.cfg.cmd_vx_range
        full = torch.rand(n, device=dev) < self.c["vx_full_prob"]
        self.vx[ids] = torch.where(full, torch.full((n,), hi, device=dev), lo + (hi - lo) * torch.rand(n, device=dev))
        lo, hi = env.cfg.gait_freq_range
        self.freq[ids] = lo + (hi - lo) * torch.rand(n, device=dev)
        self.hold[ids] = env.target_heading[ids]
        a = ids[self.active[ids]]
        env.cmd_vx[a], env.gait_freq[a], env._next_resample[a] = 0.0, self.freq[a], float("inf")

    def step(self) -> None:
        """Once per control step, after the state of this step is known: the commands of the next step."""
        env, c, dt = self.env, self.c, self.env.step_dt
        t = env.episode_length_buf.float() * dt
        due = t >= self.next
        start, release = due & ~self.on, due & self.on
        self.hold = torch.where(release & (self.side != 0.0), env.heading, self.hold)
        u, k = self._u(0.0, 1.0), self._u(0.0, 1.0)
        fwd, both = u < 0.35, (u >= 0.35) & (u < 0.60)
        sgn = torch.where(self._u(0.0, 1.0) < 0.5, 1.0, -1.0)
        self.fwd = torch.where(start, fwd | both, self.fwd)
        self.side = torch.where(start, torch.where(fwd, torch.zeros_like(sgn), sgn), self.side)
        self.angle = torch.where(start, torch.deg2rad(torch.where(both, 5.0 + 13.0 * k, 22.0 + 6.6 * k)), self.angle)
        self.on = self.on ^ due
        push = self._mix((0.4, 0.1, 0.6), (0.3, 0.6, 2.0), (0.3, 2.0, 6.0))
        pause = self._mix((0.4, 0.1, 0.6), (0.35, 0.9, 1.9), (0.25, 2.0, 4.0))
        self.next = torch.where(start, t + push, torch.where(release, t + pause, self.next))

        soft = self.soft
        target = torch.where(self.on & (self.side != 0.0), env.heading + self.side * self.angle * soft, self.hold)
        err = itf.wrap_angle(target - env.heading).abs()
        self.turning = err > torch.where(self.turning, math.radians(10.0), math.radians(20.0))
        self.idle = torch.where(self.on | self.turning, torch.zeros_like(self.idle), self.idle + dt)
        self.still = self.idle >= c["linger_s"]
        self.stepping_s = torch.where(self.still, torch.zeros_like(self.stepping_s), self.stepping_s + dt)
        self.pose_w = (self.pose_w + torch.where(self.still, dt / c["pose_in_s"], -dt / c["pose_out_s"])).clamp(0.0, 1.0)

        a = self.active
        env.target_heading[:] = torch.where(a, itf.wrap_angle(target), env.target_heading)
        env.cmd_vx[:] = torch.where(a, self.vx * soft * (self.on & self.fwd & ~self.turning), env.cmd_vx)
        env.gait_freq[:] = torch.where(a, self.freq * ~self.still, env.gait_freq)

    def blend(self, actions: torch.Tensor) -> torch.Tensor:
        """The applied action: policy output, or the level standing pose while still."""
        w = (self.pose_w * self.pose_w * (3.0 - 2.0 * self.pose_w) * self.active).unsqueeze(-1)
        return actions * (1.0 - w) + self.pose * w
