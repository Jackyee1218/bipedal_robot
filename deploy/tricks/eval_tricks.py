r"""Every trick, many robots at once: the board's control code (deploy/stick_sim/fw_shim.c) drives simulated robots by button presses.

    set CUSTOM_BIPED_VERSION=3 & set BIPED_GAIT=g2
    tools\isaacpy.cmd deploy\tricks\eval_tricks.py --headless --export outputs/robot_v3/deploy/export_<...> --scenario real_walk_v2

Half of the robots ask for the trick from STAND, half after walking (stick released, standing inside WALK) and walk on afterwards.
The group NONE is the comparison: it waits until a trick would be accepted, then just stands for as long as the longest one.
``--cancel`` presses B in the middle, ``--switch`` another trick button at any moment of the trick, ``--mash`` a random button again and again
for 10 s, ``--stick`` pushes the stick during the trick (walkers only). ``--push`` [m/s] kicks the robot during the trick. The control code gets the sensor values with the
errors of the scenario. Prints one line per trick and start; ``--out`` saves the numbers as JSON."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "control"), str(ROOT / "deploy" / "stick_sim")]
from isaaclab.app import AppLauncher  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--export", required=True)
p.add_argument("--scenario", default="flat_turn_fast_v1")
p.add_argument("--per", type=int, default=64, help="robots per trick and start")
p.add_argument("--seed", type=int, default=11)
p.add_argument("--cancel", action="store_true")
p.add_argument("--switch", action="store_true")
p.add_argument("--mash", action="store_true")
p.add_argument("--stick", action="store_true")
p.add_argument("--dry", action="store_true", help="the same robots, but nobody presses a trick button (all like NONE)")
p.add_argument("--push", type=float, default=0.0)
p.add_argument("--stress", action="store_true", help="joint zeros off by up to 2.6 deg, weaker servos, 6 mm bumps")
p.add_argument("--only", default="", help="comma list of tricks; NONE = only the comparison")
p.add_argument("--out", default="")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
app = AppLauncher(a).app

import numpy as np  # noqa: E402
import torch  # noqa: E402
from shim import A, B, TRICK_BUTTONS, ShimIn, ShimOut, ShimPool  # noqa: E402

from flat_pipeline.config import PipelineCfg  # noqa: E402
from sim2real.common import make_env  # noqa: E402
from simulation.env.scenarios import SCENARIOS  # noqa: E402

names = [n for n in TRICK_BUTTONS if not a.only or n in a.only.split(",")] + ["NONE"]
N = 2 * len(names) * a.per
shim = ShimPool((ROOT / a.export).resolve(), N)
if a.stress:
    dr = SCENARIOS[a.scenario]["dr"]
    dr = {**dr, "joint_offset": (0.0, 0.045), "kp_scale": (0.5, 1.0), "rough_terrain": {**dr["rough_terrain"], "amplitude": 0.006}}
    SCENARIOS["stress"] = {**SCENARIOS[a.scenario], "dr": dr}
env = make_env(PipelineCfg(), "stress" if a.stress else a.scenario, N, 3600.0, a.seed, record=False, obs_version=2)
env._rate_k = None  # the control code limits the target speed itself
dev, dt = env.device, env.step_dt
default = env.default_leg_pos.reshape(-1)[:10].clone()
which, walked = np.arange(N) // (2 * a.per), (np.arange(N) // a.per) % 2 == 1
bits = np.array([TRICK_BUTTONS.get(n, 0) for n in names], dtype=np.uint32)[which]
none = (which == len(names) - 1) | a.dry
bits[none] = 0
NONE_S = 12.0  # as long as the dance
jitter = 0.6 * np.random.default_rng(a.seed).random(N)  # not every robot at the same gait phase
LENGTH = {"BOW": 4.5, "DANCE": 12.0, "LEAN_LEFT": 5.5, "LEAN_RIGHT": 5.5}
rng = np.random.default_rng(a.seed + 1000)  # own generator: the first trick stays as without these options
press_at = np.full((N, 60), np.inf)  # [s] after the trick began
press_bits = np.zeros((N, 60), np.uint32)
length = np.array([LENGTH.get(n, 0.0) for n in names])[which]
every = np.array(list(TRICK_BUTTONS.values()), np.uint32)
if a.switch or a.stick:
    press_at[:, 0] = 0.1 + rng.random(N) * (length - 0.1)
    press_bits[:, 0] = [rng.choice(every[every != own]) for own in np.array([TRICK_BUTTONS.get(n, 0) for n in names], np.uint32)[which]]
if a.mash:
    press_at = 0.2 + np.cumsum(0.2 + 0.8 * rng.random((N, 60)), axis=1)
    press_at[press_at > 10.0] = np.inf
    press_bits = rng.choice(every, (N, 60))
press_at[none] = np.inf
switches, wait_s, waiting_since, trick_before = np.zeros(N, int), [], np.full(N, np.inf), np.zeros(N, int)
switched_at = np.full(N, np.nan)
LIMIT = 48.0 if a.switch or a.mash else 30.0

env.reset()
for i in range(N):
    shim.reset_one(i)
env._compute_state()
cin, cout = (ShimIn * N)(), (ShimOut * N)()
In, Out = np.ctypeslib.as_array(cin), np.ctypeslib.as_array(cout)  # structured views of the same memory
In["connected"], In["vx"], In["freq"], In["delay_s"], In["v_min"] = 1, 0.10, 1.5, 1.0, 8.0
env._get_observations()
frame, default_np = env._hist[:, 0].clone(), default.cpu().numpy()
spawn = env.leg_pos.cpu().numpy().astype(np.float32)  # held until the torque goes on; the scenario spawns between stance and crouch
fell = torch.zeros(N, dtype=torch.bool, device=dev)
fell_in = np.full(N, "", dtype=object)
began, ended = np.full(N, np.inf), np.full(N, np.inf)
refusals, faults = np.zeros(N, int), np.zeros(N, int)
reasons = {}  # why presses were refused
cancelled, broken, buttons, stick = np.zeros(N, bool), np.zeros(N, bool), np.zeros(N, np.uint32), np.zeros(N)
top = {k: torch.zeros(N, device=dev) for k in ("amps", "torque", "lean", "sat", "speed")}
slip_mm, lifted_s = torch.zeros(N, device=dev), torch.zeros(N, device=dev)
amps_log, playing_log, events, past, at_start = [], [], [], [], {}  # past: (pitch, roll) of every robot, each 0.1 s


def posture(i):
    x = env.projected_gravity[i].tolist()
    return {"pitch": round(math.degrees(math.asin(max(-1.0, min(1.0, x[0])))), 1), "roll": round(math.degrees(math.atan2(-x[1], -x[2])), 1),
            "expected": Out["lean"][i].round(1).tolist()}


head0, head1, went = (torch.zeros(N, device=dev) for _ in range(3))
xy0, xy1 = (torch.zeros(N, 2, device=dev) for _ in range(2))
given_up = 0
clock = [time.perf_counter(), 0.0, 0.0]  # start, physics, control code [s]
T_ASK, WALK_ON = 9.8, 2.5  # the walkers stop pushing at 7.0-7.6 s and stand still a good second later
k = 0
while k * dt < LIMIT and (k * dt < T_ASK + 1 or np.any(k * dt < ended + WALK_ON + 0.6)):
    t = k * dt
    f = frame.cpu().numpy()
    b = np.zeros(N, np.uint32)
    b[(0.2 <= t < 0.3) | (walked & (4.0 <= t < 4.1))] = A
    ask = (t >= T_ASK - 5.8 * ~walked + jitter) & np.isinf(began)
    b = np.where(ask & (((t - jitter) / 0.2).astype(int) % 2 == 0), bits, b)  # again every 0.4 s until it is accepted
    if a.cancel:
        since = t - began - (1.3 + 2 * jitter)
        b = np.where((since >= 0) & (since < 0.1) & np.isinf(ended) & ~none, B, b)
    since = (t - began)[:, None] - press_at
    now = (since >= 0) & (since < 0.1)
    if a.switch or a.mash:
        b = np.where(now.any(1) & np.isinf(ended), press_bits[np.arange(N), now.argmax(1)], b)
    fwd = np.where(walked & ((6.0 <= t) & (t < 7.0 + jitter) | (t >= ended + 0.5) & (t < ended + 0.5 + WALK_ON)), 1.0, 0.0)
    if a.stick:  # pushed during the trick and held: walks on without a pause
        fwd = np.where(walked & (since[:, 0] >= 0) & (np.isinf(ended) | (t < ended + 0.5 + WALK_ON)), 1.0, fwd)
    In["q"], In["qd"], In["ang_vel"], In["gravity"] = f[:, 9:19] + default_np, f[:, 19:29], f[:, :3], f[:, 3:6]
    In["heading"], In["now_ms"] = env.heading.cpu().numpy(), int(1000 * t) + 1000
    In["new_report"], In["buttons"], In["forward"] = (b != buttons) | (fwd != stick) | (k == 0), b, fwd
    buttons, stick = b.astype(np.uint32), fwd
    t0 = time.perf_counter()
    shim.step(cin, cout)
    clock[2] += time.perf_counter() - t0
    playing = (Out["trick"] != 0) | none & (np.isfinite(began) & (t < began + NONE_S) | ask & (Out["calm"] != 0))
    refusals += Out["refused"]
    for i in np.flatnonzero(Out["refused"]):
        why = shim.refusal(int(i)).decode()
        reasons[why] = reasons.get(why, 0) + 1
    faults = np.where(faults == 0, Out["fault"], faults)
    trick_now, key_now = Out["trick"].copy(), Out["trick_key"].copy()
    changed = (trick_now != trick_before) & (trick_before != 0) & (trick_now != 0)
    switches += changed
    switched_at[changed] = t
    waiting_since = np.where(changed & np.isinf(waiting_since), t, waiting_since)
    arrived = np.isfinite(waiting_since) & (trick_now != 0) & (key_now == 0)
    wait_s += (t - waiting_since)[arrived].tolist()
    lost = np.isfinite(waiting_since) & ((trick_now == 0) | (key_now > 0)) & ~arrived
    given_up += int((lost & ~fell.cpu().numpy()).sum())
    waiting_since[arrived | lost] = np.inf
    trick_before = trick_now
    new = (Out["trick"] != 0) & (Out["trick_cancelled"] != 0) & ~cancelled
    cancelled |= new
    new &= ((b & B) == 0) & (fwd == 0)  # nobody asked for it
    broken |= new & (Out["trick_broken"] != 0)
    for i in np.flatnonzero(new):
        events.append({"broken_off" if Out["trick_broken"][i] else "gave_up_waiting": names[which[i]], "after_s": round(t - began[i], 2), "since_switch_s": round(t - switched_at[i], 2) if np.isfinite(switched_at[i]) else None, "to": int(Out["trick"][i]), "key": int(Out["trick_key"][i]), "robot": int(i), **posture(i)})
    start, stop = playing & np.isinf(began), ~playing & np.isfinite(began) & np.isinf(ended)
    began[start], ended[stop] = t, t
    for i in np.flatnonzero(start):
        at_start[i] = {**posture(i), "read": np.degrees([math.asin(max(-1.0, min(1.0, f[i, 3]))), math.atan2(-f[i, 4], -f[i, 5])]).round(1).tolist()}
    for mask, h, xy in ((start, head0, xy0), (stop, head1, xy1)):
        if mask.any():
            m = torch.from_numpy(mask).to(dev)
            h[m], xy[m] = env.heading[m], env.com_pos[m, :2]
    target = torch.from_numpy(np.where(Out["torque"][:, None] != 0, Out["target"], spawn)).to(dev)
    play = torch.from_numpy(playing).to(dev)
    if a.push and k % 50 == 0:
        ids = torch.from_numpy(playing & (t - began >= 1.0) & (t - began < 2.0)).to(dev).nonzero().flatten()
        if len(ids):
            v = env.robot.data.root_vel_w.torch[ids].clone()
            ang = 2 * math.pi * torch.rand(len(ids), device=dev)
            v[:, 0] += a.push * torch.cos(ang)
            v[:, 1] += a.push * torch.sin(ang)
            env.robot.write_root_velocity_to_sim_index(root_velocity=v, env_ids=ids)
    t0 = time.perf_counter()
    _, _, te, tr, _ = env.step((target - default) / 0.25)
    clock[1] += time.perf_counter() - t0
    frame = env._hist[:, 0].clone()
    for i in (te & ~fell).nonzero().flatten().tolist():
        events.append({"fell": names[which[i]], "t": round(t, 2), "since_end_s": round(t - ended[i], 2) if np.isfinite(ended[i]) else None, "robot": i, "state": int(Out["state"][i]), "at_start": at_start.get(i),
                       "half_second_before": [x[i] for x in past]})
        fell_in[i] = "trick" if playing[i] or t < ended[i] + 0.5 and np.isfinite(ended[i]) else "before" if np.isinf(began[i]) else "walk" if walked[i] and t > ended[i] + 0.5 else "after"
    tau, om = env.leg_torque, env.leg_vel
    amps = (2.0 * tau / 1.47 * (tau / 1.47 + om / 11.8).clamp(-1, 1)).clamp_min(0).sum(1)  # estimate, as in drive.py
    ok = ~fell & ~te
    lean = torch.rad2deg(torch.acos((-env.projected_gravity[:, 2]).clamp(-1, 1)))
    for key, v in (("amps", amps), ("torque", tau.abs().amax(1)), ("lean", lean), ("sat", env.leg_saturated.any(1).float()), ("speed", torch.rad2deg(om.abs().amax(1)))):
        top[key] = torch.where(play & ok, torch.maximum(top[key], v), top[key])
    slip_mm += 1000 * dt * env._feet_slip() * (play & ok)
    lifted_s += dt * ((~env.foot_in_contact()).any(1) & play & ok)
    if k % 5 == 0:
        g = env.projected_gravity.cpu().numpy()
        past = [*past[-4:], np.degrees(np.stack((np.arcsin(np.clip(g[:, 0], -1, 1)), np.arctan2(-g[:, 1], -g[:, 2])), 1)).round(1).tolist()]
    amps_log.append(amps.clone())
    playing_log.append(play & ok)
    fell |= te
    going = torch.from_numpy(walked & np.isfinite(ended) & (t < ended + 0.5 + WALK_ON)).to(dev)
    went = torch.where(going & ok, (env.com_pos[:, :2] - xy1).norm(dim=1), went)
    k += 1
print(f"TIME loop {time.perf_counter() - clock[0]:.0f} s for {k} steps: physics {clock[1]:.0f} s, control code {clock[2]:.0f} s", flush=True)
amps_log, playing_log = torch.stack(amps_log), torch.stack(playing_log)
rows = []
for n, name in enumerate(names):
    for start in (0, 1):
        ids = [i for i in range(N) if which[i] == n and walked[i] == bool(start)]
        x = torch.tensor(ids, device=dev)
        done = [i for i in ids if np.isfinite(began[i])]
        good = torch.tensor([i for i in done if not fell[i]] or [ids[0]], device=dev)
        al = amps_log[:, good][playing_log[:, good]]
        turn = torch.rad2deg((head1 - head0 + math.pi) % (2 * math.pi) - math.pi)[good].abs()
        row = {"trick": name, "start": "after walking" if start else "stand", "robots": len(ids), "accepted": len(done),
               "refusals": int(refusals[ids].sum()), "fell_before": sum(fell_in[i] == "before" for i in ids),
               "fell_trick": sum(fell_in[i] == "trick" for i in ids), "fell_after": sum(fell_in[i] == "after" for i in ids), "fell_walk": sum(fell_in[i] == "walk" for i in ids),
               "broken_off": int(broken[ids].sum()), "faults": int((faults[ids] != 0).sum()),
               "seconds": round(float(np.median((ended - began)[done])), 1) if done else None,
               "amps_p99": round(float(al.quantile(0.99)) if al.numel() else 0.0, 2), "amps_max_median": round(float(top["amps"][good].median()), 2),
               "torque_max_p90": round(float(top["torque"][good].quantile(0.9)), 2), "saturated": round(float(top["sat"][good].mean()), 2),
               "speed_max_p90": round(float(top["speed"][good].quantile(0.9))), "lean_max_p90": round(float(top["lean"][good].quantile(0.9)), 1),
               "turned_p90": round(float(turn.quantile(0.9)), 1), "moved_mm_p90": round(1000 * float((xy1 - xy0)[good].norm(dim=1).quantile(0.9))),
               "slip_mm_p90": round(float(slip_mm[good].quantile(0.9))), "foot_lifted_s_mean": round(float(lifted_s[good].mean()), 2),
               "walked_on_cm_median": round(100 * float(went[good].median()), 1) if start else None}
        rows.append(row)
        print("RES", a.scenario, json.dumps(row), flush=True)
tot = {k: sum(r[k] for r in rows) for k in ("robots", "accepted", "fell_before", "fell_trick", "fell_after", "fell_walk", "broken_off", "faults", "refusals")}
print("RES", a.scenario, "TOTAL", json.dumps(tot), flush=True)
if a.switch or a.mash:
    w = np.array(wait_s or [0.0])
    tot["switches"] = {"robots": int((switches > 0).sum()), "presses_that_switched": int(switches.sum()), "other_trick_began": len(wait_s), "not_begun": given_up,
                       "wait_s_median_p95_max": [round(float(x), 2) for x in (np.median(w), np.quantile(w, 0.95), w.max())]}
    print("RES", a.scenario, "SWITCH", json.dumps(tot["switches"]), flush=True)
print("RES", a.scenario, "TOTAL refused:", json.dumps(reasons), "fault codes:", np.unique(faults, return_counts=True), flush=True)
for e in events:
    print("EVENT", json.dumps(e), flush=True)
if a.out:
    out = ROOT / a.out
    if out.exists():
        sys.exit(f"{out} exists")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"scenario": a.scenario, "export": a.export, "args": {k: v for k, v in vars(a).items() if isinstance(v, (int, float, str, bool))},
                               "rows": rows, "total": tot, "refused": reasons, "events": events}, indent=1), encoding="utf-8")
app.close()
