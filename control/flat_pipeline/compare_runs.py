"""Side-by-side table of the fixed-set numbers of several runs (teacher, BC, PPO, distilled BC) for the robot v3 review.

Reads ``stats.json`` of evaluation runs (``rule_based/evaluate.py``, ``flat_pipeline/evaluate.py``, or the ``eval``
section of ``bc.py``) and prints walk numbers, gait quality and torque p95 as a Markdown table. Plain Python (no Isaac).

Usage:
    tools\\isaacpy.cmd control\\flat_pipeline\\compare_runs.py <name>=<run_dir_or_stats.json> ... [--out table.md]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

RATED = 0.294
ROWS = [
    ("成功率", lambda s: f"{s['nominal']['success_rate'] * 100:.1f}%"),
    ("跌倒率", lambda s: f"{s['nominal']['fall_rate'] * 100:.1f}%"),
    ("推擠成功率", lambda s: f"{s['push_test']['success_rate'] * 100:.1f}%" if "push_test" in s else "-"),
    ("速度（實際／指令）", lambda s: f"{s['nominal']['mean_vx']:.3f}/{s['nominal']['mean_cmd_vx']:.3f}"),
    ("側向偏移 p50（m）", lambda s: _pct(s, "max_abs_lateral_m", "{:.3f}")),
    ("方向誤差 p50（°）", lambda s: _pct(s, "max_abs_heading_err_deg", "{:.1f}")),
    ("著地次數／時鐘", lambda s: _pct(s, "steps_per_clock_step", "{:.2f}")),
    ("最小腳距（mm）", lambda s: _q(s, "gap_min")),
    ("抬腳高度（mm）", lambda s: _q(s, "apex_mean")),
    ("著地腳掌 roll（°）", lambda s: _q(s, "td_roll")),
    ("支撐腳滑動（mm/s）", lambda s: _q(s, "slip")),
    ("機身 yaw 角速度（°/s）", lambda s: _q(s, "yaw_rate")),
    ("單腳期 ξ 最差（mm）", lambda s: _q(s, "phase_min_margin")),
    ("接近速度上限（%時間）", lambda s: _q(s, "fast_frac")),
    ("超過額定扭矩（%時間）", lambda s: _q(s, "over_rated_frac")),
    ("膝最快（rad/s）", lambda s: _q(s, "knee_vmax")),
    ("軀幹側傾最大（°）", lambda s: _q(s, "torso_roll_max")),
]
JOINTS = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "tail_yaw", "tail_pitch")


def _pct(s, key, fmt):
    v = s.get("percentiles_p10_p50_p90", {}).get(key)
    return fmt.format(v[1]) if v else "-"


def _q(s, key):
    """Median of a ``gait_quality`` entry whose name starts with ``key`` (keys carry a unit suffix, e.g. gap_min_mm)."""
    for k, v in s.get("gait_quality", {}).items():
        if k.startswith(key) and isinstance(v, dict) and v.get("median") is not None:
            return f"{v['median']:.1f}"
    return "-"


def _torque_p95(s, joint):
    t = s.get("torque_Nm", {})
    vals = [v.get("p95") for k, v in t.items() if joint in k and isinstance(v, dict) and v.get("p95") is not None]
    return f"{max(vals) / RATED * 100:.0f}%" if vals else "-"


def load(path: str) -> dict:
    p = Path(path)
    if p.is_dir():
        p = p / "stats.json"
    s = json.loads(p.read_text(encoding="utf-8"))
    return s["eval"] if "eval" in s and "nominal" not in s else s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", help="name=path")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    names, stats = [], []
    for r in a.runs:
        n, _, p = r.partition("=")
        names.append(n)
        stats.append(load(p))
    lines = ["| 項目 | " + " | ".join(names) + " |", "|---" * (len(names) + 1) + "|"]
    for label, f in ROWS:
        cells = []
        for s in stats:
            try:
                cells.append(f(s))
            except (KeyError, TypeError, IndexError):
                cells.append("-")
        lines.append(f"| {label} | " + " | ".join(cells) + " |")
    for j in JOINTS:
        lines.append(f"| {j} 扭矩 p95（額定%） | " + " | ".join(_torque_p95(s, j) for s in stats) + " |")
    text = "\n".join(lines)
    print(text)
    if a.out:
        Path(a.out).write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
