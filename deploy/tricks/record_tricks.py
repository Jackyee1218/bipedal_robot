r"""Video of the tricks: one simulated robot, driven by button presses through the board's control code.

    set CUSTOM_BIPED_VERSION=3 & set BIPED_GAIT=g2
    tools\isaacpy.cmd deploy\tricks\record_tricks.py --headless --enable_cameras --export outputs/robot_v3/deploy/export_<...> --part all --out <new.mp4>

``--part all``: every trick from STAND. ``--part walk``: walking, stick released, a press while still stepping (refused), dance, walking on.
``--part switch``: another button in the middle of a trick, then B; after walking, a push of the stick in the middle of the dance."""
import argparse
import ctypes
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "control"), str(ROOT / "deploy" / "stick_sim")]
from isaaclab.app import AppLauncher  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--export", required=True)
p.add_argument("--part", choices=("all", "walk", "switch"), default="all")
p.add_argument("--scenario", default="flat_turn_fast_v1")
p.add_argument("--out", required=True)
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
OUT = (ROOT / a.out).resolve()
if OUT.exists():
    sys.exit(f"{OUT} exists")
app = AppLauncher(a).app

import imageio.v2 as imageio  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from shim import A, B, LEFT, RB, RIGHT, Y, ShimIn, ShimOut, build_shim  # noqa: E402

from flat_pipeline.config import PipelineCfg  # noqa: E402
from sim2real.common import make_env  # noqa: E402

NAMES = {"BOW": "鞠躬", "DANCE": "跳舞", "LEAN_LEFT": "往左側身", "LEAN_RIGHT": "往右側身"}
KEYS = {A: "A", B: "B", Y: "Y", RB: "RB", LEFT: "十字鍵 ←", RIGHT: "十字鍵 →"}
if a.part == "all":
    queue, plan, moves = [Y, LEFT, RIGHT, RB], [], []  # the next one once the robot stands calmly again
    expected = {"BOW", "LEAN_LEFT", "LEAN_RIGHT", "DANCE"}
elif a.part == "switch":  # dance -> bow -> left -> right -> dance -> B, then walking, dance -> stick
    queue, moves = [], [(26.5, 29.5), (35.5, 40.0)]
    plan = [(0.8, RB), (4.0, Y), (7.0, LEFT), (10.0, RIGHT), (13.0, RB), (16.5, B), (19.0, A), (32.5, RB)]
    expected = set(NAMES)
else:  # times count from the moment the robot has stood for 0.6 s
    queue, plan, moves = [], [(0.0, A), (8.0, RB), (10.6, RB)], [(4.0, 7.6), (23.5, 27.5)]
    expected = {"DANCE"}
presses, stick, LIMIT = [(0.2, A)], [], 60.0

shim = build_shim((ROOT / a.export).resolve())
shim.shim_reset_one(0)
env = make_env(PipelineCfg(), a.scenario, 1, 3600.0, 3, record=False, obs_version=2, eval_camera=True)
env._rate_k = None  # the control code limits the target speed itself
dt, default = env.step_dt, env.default_leg_pos.reshape(-1)[:10].clone()
env.reset()
env._compute_state()
env._get_observations()
frame, d_np, spawn = env._hist[:, 0].clone(), default.cpu().numpy(), env.leg_pos[0].tolist()
font = {s: ImageFont.truetype("C:/Windows/Fonts/msjhbd.ttc", s) for s in (24, 40)}
OUT.parent.mkdir(parents=True, exist_ok=True)
writer = imageio.get_writer(str(OUT), fps=30, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
i, o = ShimIn(), ShimOut()
i.connected, i.vx, i.freq, i.delay_s, i.v_min = 1, 0.10, 1.5, 3.0, 8.0
before, before_fwd, shown, notice, next_frame, idle, top = 0, 0.0, (0.0, ""), (0.0, ""), 0.0, 0.0, 0.0
k, fell, stood, played, refused, xy = 0, False, None, set(), 0, []
switching, last = False, 0
while k * dt < LIMIT:
    t = k * dt
    b = next((x for t_, x in presses if t_ <= t < t_ + 0.1), 0)
    if stood is None and idle > 0.6:
        stood = t
        presses += [(t + s, x) for s, x in plan]
        stick = [(t + x, t + y) for x, y in moves]
        LIMIT = t + (41.0 if a.part == "switch" else 28.5) if plan else LIMIT
        b = next((x for t_, x in presses if t_ <= t < t_ + 0.1), 0)
    if queue and o.calm and not o.trick and idle > 0.6:
        presses.append((t, queue.pop(0)))
        b = presses[-1][1]
        idle = 0.0
    if a.part == "all" and not queue and idle > 1.2:
        break
    fwd = float(any(x <= t < y for x, y in stick))
    if b and b != before:
        shown = (t, KEYS[b])
    f = frame[0].cpu().numpy()
    i.q[:], i.qd[:], i.ang_vel[:], i.gravity[:] = (f[9:19] + d_np).tolist(), f[19:29].tolist(), f[:3].tolist(), f[3:6].tolist()
    i.heading, i.forward, i.buttons, i.now_ms, i.new_report = float(env.heading[0]), fwd, b, int(1000 * t) + 1000, b != before or fwd != before_fwd or k == 0
    before, before_fwd = b, fwd
    shim.shim_step(ctypes.byref(i), ctypes.byref(o))
    idle = 0.0 if o.trick or b or o.state != 2 and not o.still else idle + dt
    if o.trick:
        played.add(shim.shim_trick_name(o.trick).decode())
    switching = bool(o.trick) and (switching and o.trick_key < 0 or last not in (0, o.trick))
    last = o.trick
    if o.refused:
        refused += 1
        notice = (t, "不接受：還沒站定")
        print("RES refused:", shim.shim_refusal(0).decode(), "at", round(t, 2), flush=True)
        if a.part == "all":  # every press comes from a calm stand here
            break
    target = torch.tensor([o.target[:] if o.torque else spawn], device=env.device)
    _, _, te, _, _ = env.step((target - default) / 0.25)
    frame = env._hist[:, 0].clone()
    fell |= bool(te[0])
    if fell:
        print("RES fell at", round(t, 2), flush=True)
        break
    tau, om = env.leg_torque[0], env.leg_vel[0]
    amps = float((2.0 * tau / 1.47 * (tau / 1.47 + om / 11.8).clamp(-1, 1)).clamp_min(0).sum())  # estimate, as in drive.py
    if o.trick:
        top = max(top, amps)
    xy.append(env.com_pos[0, :2].tolist())
    k += 1
    if t + 1e-9 < next_frame:
        continue
    next_frame += 1 / 30
    img = Image.fromarray(env.capture_frame(0, offset=(0.62, 0.42, 0.16), target_drop=0.04)).resize((1280, 720)).convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    name = NAMES[shim.shim_trick_name(o.trick).decode()] if o.trick else ""
    state = f"停下動作：{name}" if name and o.trick_cancelled else f"換成：{name}" if name and switching else f"動作：{name}" if name else {0: "扭矩關閉", 1: "慢慢站起來", 2: "站著", 3: "站著不動" if o.still else "走路中" if fwd else "踏步中", 4: "故障"}[o.state]
    lean = math.degrees(math.acos(min(1.0, max(-1.0, -float(env.projected_gravity[0, 2])))))
    lines = [f"t = {t:5.1f} s", f"身體傾斜  {lean:4.1f}°", f"估計電流  {amps:.2f} A"]
    d.rectangle((0, 0, 250, 118), fill=(0, 0, 0, 170))
    for n, s in enumerate(lines):
        d.text((14, 8 + 35 * n), s, font=font[24], fill="white")
    w = d.textlength(state, font=font[40]) + 48
    d.rounded_rectangle((640 - w / 2, 622, 640 + w / 2, 692), 14, fill=(30, 120, 70, 220) if name else (0, 0, 0, 170))
    d.text((640, 657), state, font=font[40], fill="white", anchor="mm")
    if t - shown[0] < 1.2 and shown[1]:
        s = f"按 {shown[1]}"
        d.rounded_rectangle((1250 - d.textlength(s, font=font[40]) - 40, 24, 1250, 94), 14, fill=(255, 205, 60, 235))
        d.text((1230, 59), s, font=font[40], fill="black", anchor="rm")
    if t - notice[0] < 1.6 and notice[1]:
        d.rounded_rectangle((1250 - d.textlength(notice[1], font=font[40]) - 40, 108, 1250, 178), 14, fill=(190, 50, 50, 235))
        d.text((1230, 143), notice[1], font=font[40], fill="white", anchor="rm")
    if fwd:
        s = "搖桿往前推"
        d.rounded_rectangle((30, 622, 30 + d.textlength(s, font=font[24]) + 40, 692), 14, fill=(0, 0, 0, 170))
        d.text((50, 657), s, font=font[24], fill=(255, 205, 60, 255), anchor="lm")
    writer.append_data(np.asarray(Image.alpha_composite(img, ov).convert("RGB")))
writer.close()
walked = [round(math.dist(xy[int(x / dt)], xy[min(int(y / dt), len(xy)) - 1]), 2) for x, y in stick if x / dt < len(xy)]
ok = not fell and played == expected and refused == (a.part == "walk") and all(w > 0.1 for w in walked) and len(walked) == len(moves)
print(f"RES {'COMPLETE' if ok else 'INCOMPLETE'} {OUT.name}: played {sorted(played)}, {refused} refused, stood at {stood}, walked {walked} m", flush=True)
print(f"RES {OUT.name} {k * dt:.1f} s, fell {fell}, highest estimated current during tricks {top:.2f} A", flush=True)
app.close()
