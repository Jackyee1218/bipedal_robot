r"""Sole offset x extra tail-tip mass: static balance and torques (robot v3 design study, 2026-12-14).

    .venv_cad\Scripts\python.exe hardware\generator\tail_mass_study.py --version 3

For every (legs.foot.offset_y, extra tip mass) pair it reruns check_static.py on a temporary copy of the version
(params.yaml with the offset, mass_properties.json with the extra mass at the tail tip), so nothing in
hardware/robot_v<N>/ changes. The foot link's CoM is scaled with the offset (its mass is unchanged). Writes
hardware/robot_v<N>/reports/tail_mass_study.{md,json}.

Also estimates the tail_yaw torque to swing the tail +-A (sinusoid at the gait frequency): I * A * (2 pi f)^2, with
the tail links as point masses at their CoM (an upper bound is not claimed; rotor inertia and friction are ignored).
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_static as C  # noqa: E402
import params as P  # noqa: E402


def run(version: int, src: Path, p: dict, mp0: dict, offset: float, dm: float) -> dict:
    tmp = Path(tempfile.mkdtemp())
    (tmp / "reports").mkdir()
    pp = json.loads(json.dumps(p))
    pp["legs"]["foot"]["offset_y"] = offset
    (tmp / "params.yaml").write_text(yaml.safe_dump(pp, allow_unicode=True, sort_keys=False), encoding="utf-8")
    mp = json.loads(json.dumps(mp0))
    off0 = p["legs"]["foot"].get("offset_y", 0.0)
    for side in ("left_foot", "right_foot"):                     # sole moved -> foot CoM moves with it (linear)
        c = mp["links"][side]["com_mm"]
        c[1] = c[1] * (offset / off0) if off0 else c[1]
    L = p["tail"]["length"]
    t = mp["links"]["tail_pitch_link"]
    m = t["mass_g"]
    t["com_mm"] = [(m * c + dm * x) / (m + dm) for c, x in zip(t["com_mm"], (-L, 0.0, 0.0))]
    t["mass_g"] = m + dm
    mp["total_mass_g"] += dm
    (tmp / "reports/mass_properties.json").write_text(json.dumps(mp), encoding="utf-8")
    orig = P.version_dir
    P.version_dir = lambda v: tmp
    try:
        sys_argv, sys.argv = sys.argv, ["check_static.py", "--version", str(version)]
        with contextlib.redirect_stdout(io.StringIO()):
            C.main()
    finally:
        sys.argv = sys_argv
        P.version_dir = orig
    r = json.loads((tmp / "reports/static_check.json").read_text(encoding="utf-8"))
    shutil.rmtree(tmp, ignore_errors=True)
    # tail yaw inertia about the tail_yaw axis (point masses at the link CoMs, zero pose)
    yaw_o = mp["links"]["tail_yaw_link"]["origin_world_mm"]
    inertia = 0.0
    for k in ("tail_yaw_link", "tail_pitch_link"):
        lk = mp["links"][k]
        cw = [o + c for o, c in zip(lk["origin_world_mm"], lk["com_mm"])]
        inertia += lk["mass_g"] * 1e-3 * ((cw[0] - yaw_o[0]) ** 2 + (cw[1] - yaw_o[1]) ** 2) * 1e-6
    tq = {(x["case"], x["joint"]): x for x in r["torques"]}
    return {"offset_mm": offset, "extra_tip_g": dm, "total_g": r["total_mass_kg"] * 1000, "stance": r["stance"],
            "single_margin_mm": {k: v["com_inside_inner_edge_mm_no_roll"] for k, v in r["single_support"].items()},
            "pct_rated": {f"{c}|{j}": v["pct_rated"] for (c, j), v in tq.items()},
            "tail_yaw_inertia_kgm2": inertia}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", type=int, default=3)
    ap.add_argument("--offsets", type=float, nargs="+", default=[0.0, 8.0, 10.0])
    ap.add_argument("--extra", type=float, nargs="+", default=[0, 10, 20, 30, 40, 50, 60])
    ap.add_argument("--swing_deg", type=float, default=30.0, help="tail_yaw swing amplitude for the dynamic estimate")
    ap.add_argument("--freq", type=float, default=1.0, help="gait frequency [Hz] for the dynamic estimate")
    a = ap.parse_args()
    src = P.version_dir(a.version)
    p = yaml.safe_load((src / "params.yaml").read_text(encoding="utf-8"))
    mp0 = json.loads((src / "reports/mass_properties.json").read_text(encoding="utf-8"))
    rated = p["servo"]["torque_rated_6v"]
    acc = math.radians(a.swing_deg) * (2 * math.pi * a.freq) ** 2
    rows = [run(a.version, src, p, mp0, o, dm) for o in a.offsets for dm in a.extra]
    S1, KN, HR, HP, TP = "單腳支撐（尾巴置中）|", "knee", "hip_roll", "hip_pitch", "尾巴 pitch 0°|tail_pitch"
    md = [f"# 腳掌外移 × 尾端加重（robot v{a.version}，`generator/tail_mass_study.py`）", "",
          f"電子部件用 v{a.version} 的質量（電池 {p['electronics']['battery']['mass']} g、板子 {p['electronics']['board']['mass']} g）；"
          f"尾端加重放在尾巴末端（tail_pitch 軸後方 {p['tail']['length']} mm）。每一列都重新解站姿（膝 {p['stance']['knee']}°）。",
          "單腳支撐裕度 = 左腳單腳站、軀幹不側傾時，全身重心在腳掌內緣內側的距離（正值 = 重心在腳掌上）。",
          f"tail_yaw 動態扭矩 = 尾巴以 ±{a.swing_deg:g}° 正弦擺動、{a.freq:g} Hz 時的慣性扭矩（尾巴連桿以質點估算）。扭矩以額定 {rated} N·m 的百分比表示。", "",
          "| 腳掌外移 (mm) | 尾端加重 (g) | 整機 (g) | 站姿 hip／ankle (°) | 重心 x (mm) | 單腳裕度 尾巴 0°／−30°／−45°／−60° (mm) "
          "| tail_pitch 靜態 | 單腳 膝 | 單腳 hip_pitch | 單腳 hip_roll | tail_yaw 動態 |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        pr, sm, st = r["pct_rated"], r["single_margin_mm"], r["stance"]
        r["tail_yaw_dyn_pct_rated"] = r["tail_yaw_inertia_kgm2"] * acc / rated
        md.append(f"| {r['offset_mm']:g} | +{r['extra_tip_g']:g} | {r['total_g']:.0f} | {st['hip_pitch']:.1f}／{st['ankle_pitch']:.1f} "
                  f"| {st['com_mm'][0]:.1f} | " + "／".join(f"{sm[k]:+.1f}" for k in ("0", "-30", "-45", "-60"))
                  + f" | {pr[TP]:.0%} | {pr[S1 + KN]:.0%} | {pr[S1 + HP]:.0%} | {pr[S1 + HR]:.0%} | {r['tail_yaw_dyn_pct_rated']:.0%} |")
    out = src / "reports"
    (out / "tail_mass_study.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    (out / "tail_mass_study.json").write_text(json.dumps(rows, indent=1, ensure_ascii=False, default=float), encoding="utf-8")
    print("\n".join(md))
    return 0


if __name__ == "__main__":
    sys.exit(main())
