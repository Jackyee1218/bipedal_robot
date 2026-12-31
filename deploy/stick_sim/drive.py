r"""Drive the simulated robot with the Xbox pad or the keyboard: Isaac physics, the board's own control code (fw_shim.c), a 3D page in the browser.

    set CUSTOM_BIPED_VERSION=3 & set BIPED_GAIT=g2
    tools\isaacpy.cmd deploy\stick_sim\drive.py --headless --export outputs/robot_v3/deploy/export_<...>      # http://127.0.0.1:8793
    tools\isaacpy.cmd deploy\stick_sim\drive.py --headless --export <...> --selftest                          # scripted stick, no page

Needs gcc (MSYS2 UCRT64) for the control code. Pad: any that Windows sees as an Xbox controller (USB or Bluetooth). Keyboard: on the page."""
import argparse
import ctypes
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT), str(ROOT / "control"), str(ROOT / "deploy" / "viewer"), str(HERE)]
from isaaclab.app import AppLauncher  # noqa: E402
from inputs import Inputs, Keys, Pad  # noqa: E402
from shim import NJ, TRICK_BUTTONS, ShimIn, ShimOut, build_shim  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--export", required=True)
p.add_argument("--port", type=int, default=8793)
p.add_argument("--vx", type=float, default=0.10)
p.add_argument("--freq", type=float, default=1.5)
p.add_argument("--countdown", type=float, default=3.0)
p.add_argument("--scenario", default="flat_turn_fast_v1")
p.add_argument("--selftest", action="store_true")
AppLauncher.add_app_launcher_args(p)
p.set_defaults(device="cpu")  # one robot: the CPU is faster than the GPU
a = p.parse_args()
EXPORT = (ROOT / a.export).resolve()


shim = build_shim(EXPORT)
app = AppLauncher(a).app

import torch  # noqa: E402

from flat_pipeline.config import PipelineCfg  # noqa: E402
from sim2real.common import make_env  # noqa: E402

from simulation.env import BipedWalkEnvCfg  # noqa: E402

post_init = BipedWalkEnvCfg.__post_init__


def on_device(self):
    post_init(self)
    self.sim.device = a.device


BipedWalkEnvCfg.__post_init__ = on_device
env = make_env(PipelineCfg(), a.scenario, 1, 36000.0, 0, record=False, obs_version=2)
env._rate_k = None  # the control code limits the target speed itself
import re  # noqa: E402

cfg_h = (EXPORT / "robot_config.h").read_text(encoding="utf-8")
names = re.findall(r'"(\w+)"', re.search(r"JOINT_NAMES\[NUM_JOINTS\] = \{(.*?)\}", cfg_h).group(1))
ids = env.leg_ids.tolist() if hasattr(env.leg_ids, "tolist") else list(env.leg_ids)
assert [env.robot.joint_names[i] for i in ids] == names, "joint order differs from the export"
default = env.default_leg_pos.reshape(-1)[:NJ].clone()
DT = env.step_dt
EVENTS = {1: "A：慢慢站起來", 2: "A：開始倒數", 3: "開始踏步", 4: "倒數取消：搖桿要放在中間", 5: "B：回站姿", 6: "手把斷線：回站姿",
          7: "手把訊號中斷：回站姿", 8: "X：關扭矩"}
TRICKS = {"BOW": "鞠躬", "DANCE": "跳舞", "LEAN_LEFT": "往左側身", "LEAN_RIGHT": "往右側身"}
REFUSED = {"already doing it": "正在做這個動作", "leaned too much": "剛剛歪太多，先站穩", "not standing still": "還沒站定", "still moving": "身體還在晃", "leaning": "站歪了",
           "a joint is off its target": "有關節還沒到位", "battery too low": "電壓太低", "servo too hot": "馬達太熱"}
FAULTS = {2: "傾斜超過 40°（跌倒）", 5: "關節追不上目標", 6: "關節超出範圍"}


class Sim:
    def __init__(self):
        self.vx, self.want_reset = a.vx, False
        self.events, self.eid, self.out = [], 0, ShimOut()
        self.t_env, self.n_env = 0.0, 0
        self.peak, self.pushed, self.was_still = [], False, False
        self.reset(0.0, "")

    def current(self):
        """Motor current estimate [A] from torque and speed (stall 2.0 A, 1.47 Nm, no load 11.8 rad/s): only for comparing."""
        tau, w = env.robot.data.applied_torque.torch[0, env.leg_ids], env.leg_vel[0]
        return float((2.0 * tau / 1.47 * (tau / 1.47 + w / 11.8).clamp(-1, 1)).clamp_min(0).sum())

    def push_events(self, t, o):
        """Largest current in the second after each push, to compare a restart from standing with a push while stepping."""
        now = o.state == 3 and bool(o.moving)
        if now and not self.pushed:
            self.push = [t, 0.0, self.was_still]
        self.pushed, self.was_still = now, bool(o.still)
        if self.push:
            self.push[1] = max(self.push[1], self.amps)
            if t - self.push[0] >= 1.0:
                self.say(t, f"{'站著起步' if self.push[2] else '踏步中推桿'}：出力高峰 {self.push[1]:.2f} A")
                self.push = None

    def say(self, t, text):
        self.eid += 1
        self.events = [*self.events[-13:], {"id": self.eid, "t": round(t, 1), "text": text}]

    def reset(self, t, text):
        env.reset()
        shim.shim_reset()
        env._compute_state()
        self.q = env.leg_pos[0].clone()
        self.org = env.robot.data.root_link_pos_w.torch[0].clone()
        self.h0 = float(env.heading[0])
        self.want_reset, self.push, self.amps, self.trick, self.broken = False, None, 0.0, 0, False
        if text:
            self.say(t, text)

    def step(self, t, pad):
        if self.want_reset:
            self.reset(t, "重來：機器人回到起點")
        x, y, b, new = pad or (0.0, 0.0, 0, False)
        q = env.leg_pos[0]
        i = ShimIn(right=x, forward=y, buttons=b, new_report=new, now_ms=int(t * 1000) + 1000, connected=pad is not None, vx=self.vx, freq=a.freq,
                   delay_s=a.countdown, heading=float(env.heading[0]))
        i.q[:], i.qd[:] = q.tolist(), ((q - self.q) / DT).tolist()
        i.ang_vel[:], i.gravity[:] = env.base_ang_vel[0].tolist(), env.projected_gravity[0].tolist()
        self.q = q.clone()
        fault = self.out.fault
        shim.shim_step(ctypes.byref(i), ctypes.byref(self.out))
        o = self.out
        if o.refused:
            why = shim.shim_refusal(0).decode()
            self.say(t, f"不做動作：{REFUSED.get(why, why)}")
        elif o.trick != self.trick:
            self.say(t, f"{'換成' if self.trick else '動作'}：{TRICKS[shim.shim_trick_name(o.trick).decode()]}" if o.trick else "動作結束")
        if o.trick and o.trick_cancelled and not self.broken and o.action != 5:
            self.say(t, "歪太多：動作自動中斷" if o.trick_broken else "推搖桿：停下動作" if math.hypot(x, y) >= 0.35 else "一直站不穩：不換動作了")
        self.trick, self.broken = o.trick, bool(o.trick and o.trick_cancelled)
        if o.action in EVENTS:
            self.say(t, EVENTS[o.action])
        if o.fault and o.fault != fault:
            self.say(t, "故障停機：" + FAULTS.get(o.fault, str(o.fault)))
        tg = torch.tensor(o.target[:], device=env.device) if o.torque else default  # torque off: the simulated robot keeps standing
        act = ((tg - default) / 0.25).unsqueeze(0)
        t_env = time.perf_counter()
        _, _, te, tr, _ = env.step(act)
        self.t_env += time.perf_counter() - t_env
        self.n_env += 1
        self.amps = self.current()
        self.peak = [*self.peak[-49:], self.amps]
        self.push_events(t, o)
        if bool(te[0] | tr[0]):
            self.reset(t, "跌倒：回到起點")
        d = env.robot.data
        deg = lambda v: math.degrees(math.atan2(math.sin(v), math.cos(v)))  # noqa: E731
        walk = o.state == 3
        h = float(env.heading[0])
        return {"t": round(t, 2), "pos": [round(v, 5) for v in (d.root_link_pos_w.torch[0] - self.org * torch.tensor([1, 1, 0], device=env.device)).tolist()],
                "quat": [round(v, 5) for v in d.root_link_quat_w.torch[0].tolist()], "q": [round(v, 4) for v in env.leg_pos[0].tolist()],
                "h0": self.h0, "heading": round(deg(h - self.h0), 1), "ref": round(deg(o.walk_heading0 - self.h0), 1) if walk else 0,
                "target": round(deg(o.target_heading - self.h0), 1) if walk else None,
                "err": round(deg(o.target_heading - h), 1) if walk else None, "amps": round(max(self.peak), 2), "still": o.still, "state": o.state,
                "trick": TRICKS[shim.shim_trick_name(o.trick).decode()] if o.trick else "", "trick_key": o.trick_key, "cancelled": self.broken, "turning": o.turning, "moving": o.moving,
                "cmd": round(o.cmd_vx, 3), "age": o.age_ms, "armed": o.armed, "count": round(o.countdown_left, 1), "t_state": round(o.t_state, 1),
                "stick": [round(x, 3), round(y, 3)], "pad": pad is not None, "vx": self.vx, "eid": self.eid, "events": self.events,
                "lean": round(math.degrees(math.asin(max(-1, min(1, float(env.projected_gravity[0, 0]))))), 1)}


sim = Sim()

if a.selftest:  # scripted stick; a "report" only when the stick or a button changes, as the pad does; None = pad disconnected
    failed = 0

    def run(plan, seconds):
        sim.reset(0, "")
        sim.out = ShimOut()
        sim.events, prev, log, base = [], None, [], time.time()
        for k in range(int(seconds / DT)):
            t = k * DT
            now = [s for s in plan if s[0] <= t][-1][1:]
            log.append(sim.step(t, None if now[0] is None else (*now, now != prev)))
            prev = now
        print(f"SELFTEST speed {seconds / (time.time() - base):.2f} x real time", flush=True)
        return log

    def check(ok, text):
        global failed
        failed += not ok
        print("SELFTEST", "PASS" if ok else "FAIL", text, flush=True)

    def turn(r1, r0):
        return (r1["heading"] - r0["heading"] + 180) % 360 - 180

    def fell():
        return [e["text"] for e in sim.events if "跌倒" in e["text"] or "故障" in e["text"]]

    start = [(0, 0., 0., 0), (.2, 0., 0., 1), (.3, 0., 0., 0), (4, 0., 0., 1), (4.1, 0., 0., 0)]  # walking from 7.1 s
    log = run([*start, (10.5, 0., 1., 0), (17.5, -1., 0., 0), (23.5, None)], 25.5)  # pushed after it stopped stepping at 9.1 s
    at = lambda t: log[int(t / DT)]  # noqa: E731
    rise = next((r["t"] - 10.5 for r in log if r["cmd"] >= 0.99 * a.vx), None)
    fwd = math.hypot(*(p_ - q_ for p_, q_ in zip(at(17.5)["pos"][:2], at(10.5)["pos"][:2])))
    check(fwd > 0.25 and at(17.4)["state"] == 3, f"stick held forward 7 s without new reports: {fwd:.2f} m")
    check(at(10.4)["still"] and rise is not None and 0.9 < rise < 1.1, f"soft start from standing: full speed {rise} s after the push")
    check(turn(at(23.5), at(17.5)) > 40 and at(23.4)["state"] == 3, f"held left 6 s: {turn(at(23.5), at(17.5)):+.0f} deg, still walking")
    check(log[-1]["state"] == 2 and not fell(), f"pad disconnected while the stick is held: state {log[-1]['state']} (2 = STAND), falls {fell()}")
    for name, x, sign, stop in (("straight back", 0.0, 1, 27), ("back, leaning right", 0.3, -1, 13)):
        log = run([*start, (9, x, -0.95, 0), (stop, 0., 0., 0)], stop + 2)
        early = turn(at(11), at(9))
        check(early * sign > 10 and not fell(), f"{name}: first 2 s {early:+.0f} deg, falls {fell()}")
        if sign > 0:
            off = abs((at(stop)["heading"] - at(9)["heading"]) % 360 - 180)
            h = math.radians(at(9)["heading"]) + sim.h0
            dx, dy = (p_ - q_ for p_, q_ in zip(at(stop)["pos"][:2], at(9)["pos"][:2]))
            behind = -(dx * math.cos(h) + dy * math.sin(h))
            check(off < 20 and behind > 0.1 and log[-1]["cmd"] == 0, f"{name}: {off:.0f} deg from straight behind, went {behind:.2f} m back")
    # pushes with a 1.1 s pause restart the robot right after it stopped
    taps = [s for n in range(6) for s in ((9 + 1.5 * n, *((0., 1.) if n % 2 else (-1., 0.)), 0), (9.4 + 1.5 * n, 0., 0., 0))]
    log = run([*start, *taps], 23)
    still = [r["still"] for r in log]
    restarts = sum(1 for p_, q_ in zip(still, still[1:]) if p_ and not q_)
    drift = 100 * math.hypot(*(p_ - q_ for p_, q_ in zip(log[-1]["pos"][:2], at(20)["pos"][:2]))) / (log[-1]["t"] - at(20)["t"])
    x, y, z, w = log[-1]["quat"]
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    uneven = max(abs(math.degrees(log[-1]["q"][j] - log[-1]["q"][j + 4])) for j in range(4))
    check(abs(roll) < 1.0 and uneven < 3.0, f"standing: roll {roll:+.1f} lean {log[-1]['lean']:+.1f} deg, left/right joints differ up to {uneven:.1f} deg")
    check(restarts >= 5 and still[-1] and drift < 0.5 and not fell(), f"{restarts} restarts from standing, drift {drift:.2f} cm/s, falls {fell()}, "
          f"{[e['text'] for e in sim.events if '高峰' in e['text']]}")
    # tricks: every button from STAND (before walking), then after walking with the stick released; refused while stepping
    plan, t = [(0, 0., 0., 0), (.2, 0., 0., 1), (.3, 0., 0., 0)], 4.0
    for bit in TRICK_BUTTONS.values():
        plan += [(t, 0., 0., bit), (t + .1, 0., 0., 0)]
        t += 15.0
    log = run(plan, t)
    done = {r["trick"] for r in log} - {""}
    check(len(done) == len(TRICK_BUTTONS) and log[-1]["state"] == 2 and not fell(), f"tricks from STAND: {sorted(done)}, falls {fell()}")
    plan = [*start, (9, 0., 1., 0), (12, 0., 0., 0), (12.3, 0., 0., TRICK_BUTTONS["BOW"]), (12.4, 0., 0., 0), (15, 0., 0., TRICK_BUTTONS["DANCE"]),
            (15.1, 0., 0., 0), (18, 0., 1., 0), (24, 0., 0., 0)]
    log = run(plan, 26)
    texts = [e["text"] for e in sim.events]
    danced = [r["t"] for r in log if r["trick"]]
    walked = math.hypot(*(p_ - q_ for p_, q_ in zip(at(24)["pos"][:2], at(danced[-1] if danced else 15)["pos"][:2])))
    check(any("不做動作" in x for x in texts) and danced and min(danced) >= 15, f"refused while stepping, accepted standing still: {texts}")
    check(danced and 18.5 < danced[-1] < 19.8 and walked > 0.1 and not fell(), f"stick pushed 3 s into the dance: over after {danced[-1] - 18:.1f} s, then walks {walked:.2f} m, falls {fell()}")
    # another button during a trick: the other trick begins soon; the same one is ignored
    asked = [(4, "DANCE"), (8, "BOW"), (10.5, "LEAN_LEFT"), (13, "LEAN_RIGHT"), (13.3, "LEAN_RIGHT"), (15.5, "DANCE")]
    plan = [(0, 0., 0., 0), (.2, 0., 0., 1), (.3, 0., 0., 0)]
    for t, n in asked:
        plan += [(t, 0., 0., TRICK_BUTTONS[n]), (t + .1, 0., 0., 0)]
    log = run([*plan, (19, 0., 0., 2), (19.1, 0., 0., 0)], 22)
    order, begins = [], []
    for p_, q_ in zip(log, log[1:]):
        if q_["trick"] and q_["trick"] != p_["trick"]:
            order.append(q_["trick"])
        if q_["trick"] and q_["trick_key"] == 0 and p_["trick_key"] != 0:
            begins.append(q_["t"])
    waits = [round(b_ - t, 2) for b_, t in zip(begins, [t for t, _ in asked if t != 13.3])]
    check(order == [TRICKS[n] for t, n in asked if t != 13.3] and len(waits) == 5 and max(waits) < 2 and not fell(), f"switching {order}: begins {waits} s after the button, falls {fell()}")
    check(not log[-1]["trick"] and log[-1]["state"] == 2 and not any(r["cancelled"] for r in log if r["t"] < 19), "B ends the last one, none broken off")
    print("SELFTEST pad", "found" if Pad().read() else "NOT FOUND", flush=True)
    print("SELFTEST", f"FAILED {failed}" if failed else "ALL PASSED", flush=True)
    app.close()
    sys.exit()

from serve import SCRIPT_RE  # noqa: E402  deploy/viewer: robot, meshes and three.js inside hardware/robot_v3/viewer.html

blocks = SCRIPT_RE.findall((ROOT / "hardware" / "robot_v3" / "viewer.html").read_text(encoding="utf-8"))
inline = "".join(f"<script>{b}</script>\n" for b in blocks if "showViewerError" not in b)
latest, cond = b"{}", threading.Condition()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def head(self, ctype, extra=()):
        self.send_response(200)
        for k, v in (("Content-Type", ctype), ("Cache-Control", "no-store"), *extra):
            self.send_header(k, v)
        self.end_headers()

    def do_GET(self):  # noqa: N802
        u = urlparse(self.path)
        try:
            if u.path == "/":
                self.head("text/html; charset=utf-8")
                self.wfile.write((HERE / "page.html").read_text(encoding="utf-8").replace("<!--INLINE-->", inline, 1).encode("utf-8"))
            elif u.path == "/live":
                self.head("text/event-stream")
                while True:
                    with cond:
                        cond.wait(1.0)
                        data = latest
                    self.wfile.write(b"data: " + data + b"\n\n")
                    self.wfile.flush()
            elif u.path == "/set":
                q = parse_qs(u.query)
                if "reset" in q:
                    sim.want_reset = True
                self.head("text/plain")
            else:
                self.send_error(404)
        except OSError:
            pass  # page closed

    def do_POST(self):  # noqa: N802  /keys: a list of {"x", "y", "b"}, see inputs.Keys
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        if self.path != "/keys":
            return self.send_error(404)
        try:
            keys.post(json.loads(body), time.monotonic())
        except (ValueError, KeyError, TypeError):
            return self.send_error(400)
        self.head("text/plain")


keys = Keys()
srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
srv.daemon_threads = True
threading.Thread(target=srv.serve_forever, daemon=True).start()
print(f"[stick_sim] http://127.0.0.1:{a.port}  (Ctrl+C to stop)", flush=True)
ctypes.windll.winmm.timeBeginPeriod(1)
inputs, n, t0, rate, mark = Inputs(Pad(), keys), 0, time.perf_counter(), 1.0, (0, time.perf_counter())
try:
    while app.is_running():
        data = sim.step(n * DT, inputs.read(time.monotonic()))
        n += 1
        if n % 50 == 0:
            now = time.perf_counter()
            rate, mark = (n - mark[0]) * DT / (now - mark[1]), (n, now)
        if n % 2 == 0:
            data["rate"], data["src"] = round(rate, 2), inputs.source
            with cond:
                latest = json.dumps(data, ensure_ascii=False).encode("utf-8")
                cond.notify_all()
        wait = t0 + n * DT - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        elif wait < -0.2:  # slower than real time: do not try to catch up
            t0 = time.perf_counter() - n * DT
except KeyboardInterrupt:
    pass
app.close()
