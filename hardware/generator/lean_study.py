"""Frontal-plane balance study without ankle roll: torso lean (hip roll) + tail yaw (backlog #31, robot v3).

Geometry (frontal plane, both legs kept vertical so both soles stay flat):
    sole roll = torso roll + hip roll  ->  flat sole needs hip roll = -torso roll on BOTH legs;
    the two hip roll axes are ``hip_spacing`` apart, so a torso lean phi raises the swing-side hip by
    hip_spacing * sin(phi): the legs must differ in length by that much (knee / hip pitch), and the swing foot
    gets that much clearance without bending its knee ("hip hiking").
With both soles flat on the ground the legs are vertical and the torso can only roll by changing the leg lengths
differentially, so the lean is planned with leg lengths, not with hip roll alone (hip roll alone = parallelogram =
both soles tilt onto their edges, the reason the CEM teacher turned the hip roll sway off).

Outputs (``robot_v<N>/reports/lean_study.{md,json}``):
1. single-support CoM margin over the stance sole inner edge for torso lean x tail yaw (tail pitch 0 and +27 deg,
   the CEM teacher's offset);
2. for combinations giving the same margin as the current teacher, the peak joint speeds of a sinusoidal gait
   at 0.8 / 1.0 / 1.2 Hz: tail yaw, hip roll, and the knee needed for a 20 mm swing apex with hip hiking, for the
   sine lift profile of the current controller and a smooth (1 - cos) profile; compared with the 5.2 rad/s servo cap.

    .venv_cad\\Scripts\\python.exe hardware\\generator\\lean_study.py --version 3
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_static as C  # noqa: E402
import params as P  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--version", type=int, default=3)
ap.add_argument("--apex", type=float, default=20.0, help="swing apex [mm]")
ap.add_argument("--swing_frac", type=float, default=0.34, help="swing fraction of the gait cycle (CEM teacher 0.34)")
ap.add_argument("--cap", type=float, default=5.2, help="servo speed cap [rad/s]")
a = ap.parse_args()

vdir = P.version_dir(a.version)
lay = P.load(a.version)
mp = json.loads((vdir / "reports/mass_properties.json").read_text(encoding="utf-8"))
st = json.loads((vdir / "reports/static_check.json").read_text(encoding="utf-8"))
body = C.Body(lay, mp)
L = lay.p["legs"]
fw, off, W = L["foot"]["width"], L["foot"].get("offset_y", 0.0), L["hip_spacing"]
thigh, shin = L["thigh"], L["shin"]
r0 = st["reach"]["hip_to_ankle_mm"]
h0, k0 = st["stance"]["hip_pitch"], st["stance"]["knee"]

LEANS = [0, 5, 10, 15]
TAILS = [0, -10, -20, -30, -40, -50]


def margin(lean: float, tail: float, tail_pitch: float) -> float:
    """CoM over the left (stance) sole inner edge [mm]: torso rolled toward the left by `lean`, both legs vertical,
    right leg lifted, tail yawed toward the left (negative = tip to the left)."""
    q = {}
    for s in P.SIDES:
        q.update({f"{s}_hip_pitch": h0, f"{s}_knee": k0, f"{s}_ankle_pitch": -(h0 + k0)})
    q.update({"right_hip_pitch": h0 - 25, "right_knee": k0 + 50, "right_ankle_pitch": -(h0 + k0 + 25)})
    q.update(tail_yaw=tail, tail_pitch=tail_pitch, left_hip_roll=lean, right_hip_roll=lean)
    T = body.fk(q, base_R=C.rot((1, 0, 0), -lean))
    inner = T["left_foot"][1][1] + off - fw / 2
    return float(body.com(T)[1] - inner)


def knee_angle(r):
    c = np.clip((r * r - thigh ** 2 - shin ** 2) / (2 * thigh * shin), -1, 1)
    return np.arccos(c)


def knee_peak_speed(freq: float, lean_deg: float, profile: str) -> tuple[float, float]:
    """Peak knee speed [rad/s] and knee excursion [deg] of the swing leg for the apex with hip hiking.

    Swing over u in [0, 1] of duration swing_frac / f, centred on the lean peak; lift(u) = apex * sin(pi u) (sine,
    current controller) or apex * (1 - cos(2 pi u)) / 2 (smooth); hike(u) = W sin(lean * cos(2 pi f (t - t_mid))).
    The leg shortening is lift - hike (>= -(r_max - r0): the leg cannot extend past straight)."""
    tsw = a.swing_frac / freq
    t = np.linspace(0, tsw, 2001)
    u = t / tsw
    lift = a.apex * (np.sin(np.pi * u) if profile == "sine" else (1 - np.cos(2 * np.pi * u)) / 2)
    phi = math.radians(lean_deg) * np.cos(2 * np.pi * freq * (t - tsw / 2))
    hike = W * np.sin(phi) - W * math.sin(math.radians(lean_deg) * math.cos(np.pi * a.swing_frac))  # 0 at lift-off
    r = np.minimum(r0 - (lift - hike), thigh + shin - 1.0)
    k = knee_angle(r)
    return float(np.abs(np.gradient(k, t)).max()), float(np.degrees(k.max() - k.min()))


rows = {}
for tp in (0.0, 27.0):
    rows[tp] = {lean: {tail: round(margin(lean, tail, tp), 1) for tail in TAILS} for lean in LEANS}
ref = margin(0, -35, 27.0)  # the CEM teacher: no lean, tail 35 deg, tail pitch +27 deg


def tail_for(lean: float, tp: float, target: float) -> float:
    """Tail yaw amplitude [deg] that gives `target` margin at this lean (linear interpolation, 0..60 deg)."""
    xs = np.arange(0, 61, 1.0)
    ms = np.array([margin(lean, -x, tp) for x in xs])
    if ms[-1] < target:
        return float("nan")
    return float(np.interp(target, ms, xs))


combos = []
for lean in (0, 5, 8, 10, 12, 15):
    tail = tail_for(lean, 27.0, ref)
    for f in (0.8, 1.0, 1.2):
        w = 2 * math.pi * f
        ks, kx = knee_peak_speed(f, lean, "sine")
        kss, _ = knee_peak_speed(f, lean, "smooth")
        combos.append({"lean_deg": lean, "tail_deg": round(tail, 1), "freq": f,
                       "hike_mm": round(W * math.sin(math.radians(lean)), 1),
                       "tail_yaw_peak": round(w * math.radians(tail), 2), "hip_roll_peak": round(w * math.radians(lean), 2),
                       "knee_peak_sine": round(ks, 2), "knee_peak_smooth": round(kss, 2), "knee_excursion_deg": round(kx, 1)})

out = {"version": a.version, "apex_mm": a.apex, "swing_frac": a.swing_frac, "cap_rad_s": a.cap, "hip_spacing_mm": W,
       "ref_margin_mm": round(ref, 1), "margin_tail_pitch_0": rows[0.0], "margin_tail_pitch_27": rows[27.0], "combos": combos}
(vdir / "reports" / "lean_study.json").write_text(json.dumps(out, indent=2), encoding="utf-8")

md = [f"# 軀幹側傾 × 尾巴 研究（robot v{a.version}，`generator/lean_study.py`）", "",
      "腳掌平貼的條件：腳掌 roll = 軀幹 roll + 髖 roll → **兩腳髖 roll 都 = −軀幹 roll**（兩腿保持鉛直）；"
      f"軀幹側傾 φ 時兩腿長度差 = 髖距 {W} mm × sin φ，擺動側髖部被抬高同樣的量（不彎膝就多出抬腳）。", "",
      "## 1. 單腳支撐時重心在支撐腳內緣上方的距離 [mm]（+ = 在腳掌上）", ""]
for tp, title in ((0.0, "尾巴 pitch 0°"), (27.0, "尾巴 pitch +27°（現在 CEM 老師）")):
    md += [f"**{title}**", "", "| 軀幹側傾 \\ 尾巴 yaw | " + " | ".join(f"{-t}°" for t in TAILS) + " |", "|---" * (len(TAILS) + 1) + "|"]
    md += [f"| {lean}° | " + " | ".join(f"{rows[tp][lean][t]:+.1f}" for t in TAILS) + " |" for lean in LEANS]
    md += [""]
md += [f"## 2. 達到和現在老師相同裕度（{ref:+.1f} mm：不側傾、尾巴 35°、pitch +27°）的組合與峰值速度 [rad/s]", "",
       f"正弦步態、擺動比例 {a.swing_frac}、抬腳 {a.apex:.0f} mm；伺服速度上限 {a.cap} rad/s。膝：sine = 現在的抬腳曲線，"
       "smooth = (1 − cos) 曲線（起落速度為 0）。", "",
       "| 側傾 | 尾巴 | 步頻 Hz | 擺動側髖抬高 mm | tail_yaw | hip_roll | 膝（sine） | 膝（smooth） | 膝擺幅 ° |",
       "|---|---|---|---|---|---|---|---|---|"]
md += [f"| {c['lean_deg']}° | {c['tail_deg']:.0f}° | {c['freq']} | {c['hike_mm']} | {c['tail_yaw_peak']} | {c['hip_roll_peak']} | "
       f"{c['knee_peak_sine']} | {c['knee_peak_smooth']} | {c['knee_excursion_deg']} |" for c in combos]
(vdir / "reports" / "lean_study.md").write_text("\n".join(md) + "\n", encoding="utf-8")
print("\n".join(md))
