"""Remote-control demo videos: a scripted stick drives one or two policies, shown side by side with the stick, a compass, the
body lean and an equal-scale top view of the path (2026-12-22, robot v3 g2t; decisions.md #45).

The stick gives a direction (relative to the start heading) and a speed. The command logic is the firmware's (controller.c
build_obs): speed 0 (march in place) while the heading error is above 20 deg, walk on once it is below 10 deg.

    tools/isaacpy.cmd control/sim2real/record_remote_demo.py --headless --enable_cameras --plan square \
        --agents "g2r=student:<student.pt>,g2t=student:<student.pt>" --out <new folder>

Plans: see PLANS (time [s], direction [deg, left positive], speed [m/s]); `drift:<deg>` ramps the measured heading away from the
target over the whole video (lean test), without any turn-in-place logic."""
import argparse
import json
import math
import sys
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "control")]
from isaaclab.app import AppLauncher  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--agents", required=True, help="name=spec[,name=spec]")
p.add_argument("--plan", required=True)
p.add_argument("--out", required=True)
p.add_argument("--title", default="")
p.add_argument("--scenario", default="flat_turn_fast_v1")
p.add_argument("--freq", type=float, default=1.5)
p.add_argument("--vx", type=float, default=0.10)
p.add_argument("--seconds", type=float, default=0.0, help="0 = length of the plan")
p.add_argument("--speedup", type=float, default=1.0, help="playback speed (shown on screen)")
p.add_argument("--knee_deg", type=float, default=0.0, help="knee zero error of both legs, as measured on the real robot: -3.5")
p.add_argument("--seed", type=int, default=42)
p.add_argument("--no_turn_logic", action="store_true", help="keep the speed while turning")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
app = AppLauncher(a).app

import imageio.v2 as imageio  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

import core.interface as itf  # noqa: E402
from flat_pipeline.config import PipelineCfg  # noqa: E402
from sim2real.agents import load_agent_v2  # noqa: E402
from sim2real.common import make_env  # noqa: E402
from simulation.env.scenarios import SCENARIOS  # noqa: E402

V = a.vx
PLANS = {
    "spot": ([(0, 0, 0.0), (3, 90, 0.0), (13, 0, 0.0), (23, -90, 0.0), (33, 90, 0.0)], 50),
    "square": ([(0, 0, V), (9, 90, V), (25, 180, V), (41, -90, V), (57, 0, V)], 72),
    "slalom": ([(0, 0, V), (6, 45, V), (16, -45, V), (28, 0, V)], 38),
    "right": ([(0, 0, V), (6, -90, V)], 24),
    "straight": ([(0, 0, V)], 60),
    "early": ([(0, 90, V)], 8),  # large turn in the very first step; with --no_turn_logic about one in three falls
}
drift = float(a.plan.split(":")[1]) if a.plan.startswith("drift:") else None
plan, length = PLANS["straight"] if drift is not None else PLANS[a.plan]
seconds = a.seconds or length
AG = [x.split("=", 1) for x in a.agents.split(",")]
N = len(AG)
assert N in (1, 2)
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
name = "_".join([a.plan.replace(":", ""), *(x for x, _ in AG)])
mp4 = out / f"{name}.mp4"
assert not mp4.exists(), f"{mp4} exists"

cfg = PipelineCfg()
if a.knee_deg:  # the offset buffer only exists when the scenario randomises it
    SCENARIOS["tmp_demo"] = {**SCENARIOS[a.scenario], "dr": {**SCENARIOS[a.scenario]["dr"], "joint_offset": (0.0, 0.0)}}
env = make_env(cfg, "tmp_demo" if a.knee_deg else a.scenario, N, seconds + 5.0, a.seed, eval_camera=True, obs_version=2, robots_per_row=8192, lateral_spacing=6.0)
dev, dt = env.device, env.step_dt
agents = [load_agent_v2(s, env, cfg.actor, ROOT) for _, s in AG]
env.reset()
env.gait_freq[:] = a.freq
if a.knee_deg:
    env._joint_offset[:, torch.tensor([2, 6], device=dev)] = math.radians(a.knee_deg)
start = env.heading.clone()
env.cmd_vx[:] = plan[0][2]
obs = env._get_observations()["policy"]


def font(size, bold=True):
    for f in (("msjhbd.ttc" if bold else "msjh.ttc"), "msjh.ttc", "consola.ttf"):
        try:
            return ImageFont.truetype("C:/Windows/Fonts/" + f, size)
        except OSError:
            pass
    return ImageFont.load_default()


F = {s: font(s) for s in (20, 24, 30, 36)}
W, H = (1280, 720) if N == 1 else (960, 720)
PATH_COL = (80, 200, 255, 255)


def polar(cx, cy, r, deg):  # screen: 0 deg = up, left positive
    return cx - r * math.sin(math.radians(deg)), cy - r * math.cos(math.radians(deg))


def arrow(d, cx, cy, r, deg, col, w):
    x, y = polar(cx, cy, r, deg)
    d.line((cx, cy, x, y), fill=col, width=w)
    d.polygon([(x, y), polar(cx, cy, r - 16, deg - 14), polar(cx, cy, r - 16, deg + 14)], fill=col)


def panel(frame, k, st, stick):
    h, w = frame.shape[:2]
    x0 = (w - int(h * W / H)) // 2
    img = Image.fromarray(np.ascontiguousarray(frame[:, x0:w - x0] if x0 > 0 else frame)).resize((W, H)).convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    bad = st["status"] == "跌倒"
    lines = [f"{st['name']}    t = {st['t']:5.1f} s" + (f"   （{a.speedup:g} 倍速）" if a.speedup != 1 else ""),
             f"狀態  {st['status']}    步數 {st['steps']}", f"前傾  {st['lean']:+.1f}°    速度 {st['vx']:.2f} m/s",
             f"方向誤差  {st['err']:+.0f}°"]
    d.rectangle((0, 0, 20 + max(int(d.textlength(s, font=F[24])) for s in lines), 146), fill=(0, 0, 0, 175))
    for i, s in enumerate(lines):
        d.text((10, 6 + 34 * i), s, font=F[24], fill=(255, 90, 90, 255) if bad and i == 1 else (255, 255, 255, 255))
    # compass: commanded direction (yellow) and robot heading (blue), relative to the start
    cx, cy, r = W - 100, 105, 78
    d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(0, 0, 0, 170), outline=(150, 150, 150, 255), width=2)
    arrow(d, cx, cy, r - 4, st["target"], (255, 205, 60, 255), 5)
    arrow(d, cx, cy, r - 22, st["heading"], PATH_COL, 7)
    d.rectangle((W - 190, 188, W - 8, 242), fill=(0, 0, 0, 170))
    d.text((W - 182, 189), "黃：目標方向", font=F[20], fill=(255, 205, 60, 255))
    d.text((W - 182, 214), "藍：機器人方向", font=F[20], fill=PATH_COL)
    # stick
    if drift is None:
        cx, cy, r = 105, H - 110, 82
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(0, 0, 0, 170), outline=(150, 150, 150, 255), width=2)
        x, y = polar(cx, cy, 50 if stick[2] > 0 else 0, stick[1]) if stick[2] > 0 else polar(cx, cy, 50 * (abs(stick[1]) > 0), stick[1])
        d.line((cx, cy, x, y), fill=(200, 200, 200, 255), width=10)
        d.ellipse((x - 24, y - 24, x + 24, y + 24), fill=(255, 205, 60, 255))
        d.text((cx - 20, cy - r - 32), "搖桿", font=F[20], fill=(255, 255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0, 255))
    # equal-scale top view, start heading = up
    mw, mh = 230, 210
    x0, y0 = W - mw - 10, H - mh - 10
    d.rectangle((x0, y0, x0 + mw, y0 + mh), fill=(0, 0, 0, 170))
    P = np.asarray(st["path"])
    lo, hi = np.minimum(P.min(0), -0.05), np.maximum(P.max(0), 0.05)
    span = max((hi - lo).max() * 1.15, 0.5)
    mid = (lo + hi) / 2
    s = (mh - 44) / span
    q = [(x0 + mw / 2 - (y - mid[1]) * s, y0 + 32 + (mh - 44) / 2 - (x - mid[0]) * s) for x, y in P]
    d.text((x0 + 6, y0 + 2), f"俯視路徑（全寬 {span:.1f} m）", font=F[20], fill=(210, 210, 210, 255))
    if len(q) > 1:
        d.line(q, fill=PATH_COL, width=4)
    d.ellipse((q[-1][0] - 5, q[-1][1] - 5, q[-1][0] + 5, q[-1][1] + 5), fill=(255, 200, 0, 255))
    if bad:
        d.rectangle((0, 0, W - 1, H - 1), outline=(230, 30, 30, 255), width=10)
    return Image.alpha_composite(img, ov).convert("RGB")


TOP = 52
fps = 30
wr = imageio.get_writer(str(mp4), fps=fps, codec="libx264", quality=7, macro_block_size=1, pixelformat="yuv420p")
turning = torch.zeros(N, dtype=torch.bool, device=dev)
fallen = [False] * N
last = [None] * N
paths = [[(0.0, 0.0)] for _ in range(N)]
lean = [deque(maxlen=int(round(1 / a.freq / dt))) for _ in range(N)]  # mean over one gait cycle
org = env.robot.data.root_pos_w.torch[:, :2].clone()
steps = torch.zeros(N, device=dev)
log = []
next_t, stand = 0.0, 0
for i in range(int(seconds / dt)):
    t = i * dt
    stick = [q for q in plan if q[0] <= t][-1]
    if drift is None:
        env.target_heading[:] = itf.wrap_angle(start + math.radians(stick[1]))
        err = itf.wrap_angle(env.target_heading - env.heading).abs()
        turning = torch.zeros_like(turning) if a.no_turn_logic else err > torch.where(turning, math.radians(10), math.radians(20))
        env.cmd_vx[:] = torch.where(turning, torch.zeros_like(env.cmd_vx), torch.full_like(env.cmd_vx, stick[2]))
    else:  # the heading error the policy sees grows although the robot cannot correct it (gyro drift, slipping feet)
        env.target_heading[:] = itf.wrap_angle(env.heading + math.radians(drift) * t / seconds)
        env.cmd_vx[:] = stick[2]
    acts = torch.stack([ag.compute_action(obs)[k] for k, ag in enumerate(agents)])
    o, _, te, tr, _ = env.step(acts)
    obs = o["policy"]
    steps += env.first_contact.float().sum(-1)
    rel = env.robot.data.root_pos_w.torch[:, :2] - org
    pitch = torch.rad2deg(torch.asin(env.projected_gravity[:, 0].clamp(-1, 1)))
    for k in range(N):
        fallen[k] |= bool(te[k] | tr[k])
        if not fallen[k]:
            c, s = math.cos(float(start[k])), math.sin(float(start[k]))
            x, y = rel[k].tolist()
            paths[k].append((c * x + s * y, -s * x + c * y))
            lean[k].append(float(pitch[k]))
    t += dt
    if t + 1e-9 < next_t:
        continue
    next_t += a.speedup / fps
    canvas = Image.new("RGB", (W * N, H + TOP), (18, 18, 18))
    cd = ImageDraw.Draw(canvas)
    cmd = f"搖桿：{'原地' if stick[2] == 0 else '前進'}，方向 {stick[1]:+d}°" if drift is None else f"方向誤差隨時間從 0° 增加到 {drift:.0f}°"
    cd.text((14, 5), f"{a.title}　{cmd}" if a.title else cmd, font=F[30], fill=(255, 255, 255))
    for k in range(N):
        if not fallen[k]:
            h = float(env.target_heading[k] - start[k])  # keep the camera direction fixed in the world while the target turns
            ox, oy = (0.30, -0.62) if drift is None else (0.0, -0.62)
            if drift is not None:
                h = float(itf.wrap_angle(env.target_heading[k] - env.heading[k]))  # side view of the body
            off = (ox * math.cos(h) + oy * math.sin(h), -ox * math.sin(h) + oy * math.cos(h), 0.12 if drift is None else 0.0)
            deg = lambda v: math.degrees(float(itf.wrap_angle(v)))  # noqa: E731
            tg = deg(env.target_heading[k] - start[k])
            st = dict(name=AG[k][0], t=t, steps=int(steps[k]), lean=float(np.mean(lean[k])), vx=float(env.base_lin_vel[k, 0]),
                      status=("原地轉向" if turning[k] else "原地踏步" if stick[2] == 0 else "前進") if drift is None else "前進",
                      err=deg(env.target_heading[k] - env.heading[k]), target=tg, heading=deg(env.heading[k] - start[k]), path=list(paths[k]))
            last[k] = (env.capture_frame(k, offset=off), st)
            log.append(dict(agent=AG[k][0], **{q: (round(v, 3) if isinstance(v, float) else v) for q, v in st.items() if q not in ("path", "name")}))
        else:
            last[k][1]["status"] = "跌倒"
        canvas.paste(panel(last[k][0], k, last[k][1], stick), (W * k, TOP))
    wr.append_data(np.asarray(canvas))
    if all(fallen):
        for _ in range(fps):
            wr.append_data(np.asarray(canvas))
        break
wr.close()
(out / f"{name}.json").write_text(json.dumps(dict(args={k: str(v) for k, v in vars(a).items()}, log=log), ensure_ascii=False), encoding="utf-8")
print(f"DEMO {mp4} fallen={fallen}")
app.close()
