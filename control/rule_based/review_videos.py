"""Teacher review videos: four views per robot plus gait-quality numbers (robot v3 onward, backlog #31).

Each case ``<cmd_vx>@<gait_freq>`` runs one robot for ``--episode_s`` and writes one mp4 (1280 x 720, 30 fps of
simulated time) tiled as

    oblique                            | top-view CoM map (soles, contact, CoM, capture point, foot gap)
    side (from the right)              | front (low, to see the gap between the feet)

under a strip with the ``/eval-video`` HUD text and path mini-map (moved off the views so they do not hide the robot),
and ``review.json`` / ``review.md`` with the walk numbers and ``simulation/gait_quality.py`` metrics of every case.

Usage (robot v3):
    set CUSTOM_BIPED_VERSION=3
    tools\\isaacpy.cmd control\\rule_based\\review_videos.py --params <best_params.json> --scenario flat_slow_v1 --enable_cameras
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[2]), str(Path(__file__).resolve().parents[1])]

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tag", default="review")
parser.add_argument("--params", type=str, default=None)
parser.add_argument("--agent", type=str, default=None,
                    help="policy:<ckpt> (flat_pipeline actor) instead of the rule-based teacher; videos go to flat_pipeline/.")
parser.add_argument("--sim2real", action="store_true",
                    help="--agent is a control/sim2real spec (student:<pt> or policy:<55-input ckpt>, interface v2); videos go to "
                         "sim2real/.")
parser.add_argument("--label", type=str, default=None, help="Stage label in the HUD (default rule_based / policy).")
parser.add_argument("--set", nargs="*", default=[], help="Gait parameter overrides name=value.")
parser.add_argument("--scenario", type=str, default=None)
parser.add_argument("--cases", type=str, default="0.055@0.8,0.03@1.0,0.055@1.0,0.08@1.0,0.055@1.2",
                    help="Comma-separated <cmd_vx>@<gait_freq>.")
parser.add_argument("--episode_s", type=float, default=15.0)
parser.add_argument("--seed", type=int, default=7)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app = AppLauncher(args_cli).app

import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from rule_based import RuleBasedBipedController  # noqa: E402
from rule_based.config import load_cfg  # noqa: E402
from rule_based.runs import new_run_dir  # noqa: E402
from simulation.env import BipedWalkEnv, BipedWalkEnvCfg  # noqa: E402
from simulation.env.scenarios import apply_scenario  # noqa: E402
from simulation.gait_quality import GaitQualityTracker, aggregate_quality  # noqa: E402
from simulation.metrics import rule_based_success  # noqa: E402
from simulation.video_overlay import EvalVideoRecorder, HudState, _font, draw_hud  # noqa: E402

VW, VH = 640, 360
VIEWS = {"oblique": ((0.3, -0.5, 0.04), -0.03), "side": ((0.0, -0.55, 0.0), 0.06), "front": ((0.50, 0.0, -0.03), 0.09)}
MAP_PX_PER_M = 2000.0  # 2 px / mm


def map_panel(tr: GaitQualityTracker, i: int, trail: list, info: list[str]) -> np.ndarray:
    """Top view in the heading frame, centred on the CoM: x forward to the right, y left up."""
    img = Image.new("RGB", (VW, VH), (24, 26, 30))
    dr = ImageDraw.Draw(img)
    last = tr.last
    cx, cy = float(last["com"][i, 0]), 0.0

    def px(x, y):
        return (VW / 2 + (x - cx) * MAP_PX_PER_M, VH / 2 - (y - cy) * MAP_PX_PER_M)

    for k in range(-3, 4):  # 50 mm grid
        x = round(cx / 0.05) * 0.05 + k * 0.05
        dr.line([px(x, -0.09), px(x, 0.09)], fill=(45, 48, 54))
    for y in (-0.05, 0.0, 0.05):
        dr.line([px(cx - 0.17, y), px(cx + 0.17, y)], fill=(70, 74, 82) if y == 0 else (45, 48, 54))
    corners = last["corners"][i].cpu().numpy()
    contact = last["contact"][i].cpu().numpy()
    for f, (fill, edge) in enumerate((((60, 150, 90), (120, 230, 150)), ((60, 110, 170), (120, 180, 255)))):
        poly = [px(*corners[f, j, :2]) for j in (0, 1, 3, 2)]
        dr.polygon(poly, fill=fill if contact[f] else None, outline=edge, width=2)
    if len(trail) > 1:
        dr.line([px(x, y) for x, y, _, _ in trail], fill=(200, 200, 200), width=1)
        dr.line([px(x, y) for _, _, x, y in trail], fill=(255, 150, 40), width=1)
    com, xi = last["com"][i].cpu().numpy(), last["xi"][i].cpu().numpy()
    for (x, y), col, r in (((com[0], com[1]), (255, 255, 255), 5), ((xi[0], xi[1]), (255, 150, 40), 5)):
        p = px(x, y)
        dr.ellipse((p[0] - r, p[1] - r, p[0] + r, p[1] + r), fill=col)
    font = _font(17)
    info = info + ["top view: L green, R blue (filled = contact), white CoM, orange capture point, grid 50 mm"]
    for k, line in enumerate(info):
        dr.text((10, VH - 24 * (len(info) - k) - 6), line, font=font, fill=(255, 255, 255))
    return np.asarray(img)


STRIP_H = 180


class StripRecorder(EvalVideoRecorder):
    """HUD text box and path mini-map of ``draw_hud`` in a strip above the tiled views."""

    def add_frame(self, frame: np.ndarray, hud: HudState) -> None:
        canvas = draw_hud(np.zeros((720, 1280, 3), np.uint8), hud)
        strip = np.concatenate((canvas[:STRIP_H, :1030], canvas[720 - STRIP_H:, 1030:]), 1)
        self._writer.append_data(np.concatenate((strip, frame), 0))
        self.frames += 1
        self._next_t += 1.0 / self.fps


def label(frame: np.ndarray, text: str) -> np.ndarray:
    img = Image.fromarray(np.ascontiguousarray(frame))
    ImageDraw.Draw(img).text((VW - 100, VH - 26), text, font=_font(18), fill=(255, 255, 255))
    return np.asarray(img)


def fmt(v: float, unit: str, sign: bool = False) -> str:
    if not math.isfinite(v):
        return "  -  "
    return (f"{v:+.1f}" if sign else f"{v:.1f}") + unit


def main():
    torch.manual_seed(args_cli.seed)
    cases = [tuple(float(x) for x in c.split("@")) for c in args_cli.cases.split(",")]
    env_cfg = BipedWalkEnvCfg()
    env_cfg.scene.num_envs = len(cases)
    env_cfg.episode_length_s = args_cli.episode_s
    env_cfg.record_episodes = True
    env_cfg.eval_camera = True
    env_cfg.seed = args_cli.seed
    env_cfg.viewer.resolution = (VW, VH)
    if args_cli.scenario:
        apply_scenario(env_cfg, args_cli.scenario)
    if args_cli.sim2real:
        from sim2real.agents import obs_version_for

        env_cfg.obs_version = obs_version_for(args_cli.agent)
    env = BipedWalkEnv(env_cfg)
    if args_cli.agent and args_cli.sim2real:  # 2026-12-15: four-view review of the sim2real students (front view of the soles)
        from flat_pipeline.config import PipelineCfg
        from sim2real.agents import load_agent_v2

        ctrl = load_agent_v2(args_cli.agent, env, PipelineCfg().actor, env.rb.PROJECT_ROOT)
        out_dir = Path(env.rb.TEST_ROOT) / "control" / "sim2real" / f"videos_review_{args_cli.tag}_{time.strftime('%Y%m%d_%H%M%S')}"
        out_dir.mkdir(parents=True, exist_ok=False)
        cfg_dump = {"agent": args_cli.agent}
    elif args_cli.agent:
        from flat_pipeline.config import PipelineCfg
        from flat_pipeline.policy import load_agent

        ctrl = load_agent(args_cli.agent, env, PipelineCfg().actor, env.rb.PROJECT_ROOT)
        out_dir = Path(env.rb.TEST_ROOT) / "control" / "flat_pipeline" / f"videos_{args_cli.tag}_{time.strftime('%Y%m%d_%H%M%S')}"
        out_dir.mkdir(parents=True, exist_ok=False)
        cfg_dump = {"agent": args_cli.agent}
    else:
        cfg = load_cfg(env.rb, args_cli.params, args_cli.set)
        ctrl = RuleBasedBipedController(env.rb, env.num_envs, env.device, cfg)
        out_dir = new_run_dir(env.rb, f"videos_{args_cli.tag}")
        cfg_dump = cfg.to_dict()
    (out_dir / "config.json").write_text(json.dumps({"args": vars(args_cli), "cfg": cfg_dump}, indent=2), encoding="utf-8")

    obs = env.reset()[0]["policy"]
    env.completed_episodes.clear()
    for i, (v, f) in enumerate(cases):
        env.cmd_vx[i], env.gait_freq[i] = v, f
    obs = env._get_observations()["policy"]
    ctrl.reset()
    tr = GaitQualityTracker(env)
    n = env.num_envs
    names = [f"v{v:.3f}_f{f:.1f}" for v, f in cases]
    recs = [StripRecorder(out_dir / "videos", exp="exp2", tag=f"{args_cli.tag}_{nm}") for nm in names]
    trails = [[] for _ in range(n)]
    trajs = [[] for _ in range(n)]
    last_tile = [None] * n
    active = [True] * n
    summaries: dict[int, dict] = {}
    gaps = [float("nan")] * n
    margins = [float("nan")] * n
    lab = f"robot_v{env.rb.ROBOT_VERSION} / " + (args_cli.label or ("policy" if args_cli.agent else "rule_based"))
    for step in range(int(env.max_episode_length) + 2):
        act = ctrl.compute_action(obs)
        o, _, term, trunc, _ = env.step(act)
        obs = o["policy"]
        tr.update(env)
        done = (term | trunc).cpu()
        for ep in env.completed_episodes:
            for j, eid in enumerate(ep["env_ids"].tolist()):
                summaries.setdefault(eid, {k: v[j].item() for k, v in ep.items() if v[j].numel() == 1})
        env.completed_episodes.clear()
        t = (step + 1) * env.step_dt
        for i in range(n):
            if not active[i]:
                continue
            s = summaries.get(i, {})
            if bool(done[i]):
                steps, dist, lat, status = s.get("steps", 0), s.get("distance", 0.0), s.get("lateral", 0.0), \
                    ("FALLEN" if bool(term[i]) else "FINISHED")
            else:
                steps, dist, lat, status = float(env.tracker.steps[i]), float(env.tracker.distance[i]), \
                    float(env.tracker.lateral[i]), "WALKING"
                last = tr.last
                trails[i].append((float(last["com"][i, 0]), float(last["com"][i, 1]),
                                  float(last["xi"][i, 0]), float(last["xi"][i, 1])))
                trails[i] = trails[i][-100:]
                g, mg = float(last["gap"][i]), float(last["margin"][i])
                gaps[i] = g if math.isfinite(g) else gaps[i]
                margins[i] = mg
            trajs[i].append((dist, lat))
            if not (recs[i].wants_frame(t) or status != "WALKING"):
                continue
            if status == "WALKING" or last_tile[i] is None:
                views = {k: env.capture_frame(i, *(VIEWS[k] or (None, None))) for k in VIEWS}
                roll = tr.last["roll"][i].cpu().numpy() * 180 / math.pi
                st = "single" if bool(tr.last["single"][i]) else "double"
                torso = -math.degrees(math.asin(max(-1.0, min(1.0, float(env.projected_gravity[i, 1])))))  # + = leaning right
                vel = env.leg_vel[i].abs()
                knee_v = max(float(vel[j]) for j in tr.knee_ids)
                tail_v = float(vel[tr.tail_yaw_id]) if tr.tail_yaw_id is not None else float("nan")
                info = [f"torso roll {torso:+.1f} deg (+ right)   knee {knee_v:.1f}  tail yaw {tail_v:.1f} rad/s (cap {tr.cap:.1f})",
                        f"foot gap {fmt(gaps[i] * 1000, ' mm')}   sole roll L {roll[0]:.1f} / R {roll[1]:.1f} deg",
                        f"support {st}   capture point over stance inner edge {fmt(margins[i] * 1000, ' mm', True)}"]
                top = np.concatenate((label(views["oblique"], "oblique"), map_panel(tr, i, trails[i], info)), 1)
                bot = np.concatenate((label(views["side"], "side"), label(views["front"], "front")), 1)
                last_tile[i] = np.concatenate((top, bot), 0)
            hud = HudState(label=f"{lab} / cmd {cases[i][0]:.3f} m/s @ {cases[i][1]:.1f} Hz", sim_time=t, steps=int(steps),
                           distance=dist, lateral=lat, vx=float(env.base_lin_vel[i, 0]), status=status,
                           trajectory=list(trajs[i]))
            recs[i].add_frame(last_tile[i], hud)
            if status != "WALKING":
                for _ in range(30):
                    recs[i].add_frame(last_tile[i], hud)
            if bool(done[i]):
                active[i] = False
        if not any(active):
            break
    paths = [r.close() for r in recs]

    q = tr.summary()
    rows = []
    for i, nm in enumerate(names):
        s = summaries.get(i, {})
        ep = {k: torch.tensor([v]) for k, v in s.items()}
        ok = bool(rule_based_success(ep)[0]) if s else False
        qa = aggregate_quality({k: v[i:i + 1] for k, v in q.items()})
        rows.append({"case": nm, "cmd_vx": cases[i][0], "gait_freq": cases[i][1], "video": str(paths[i]), "success": ok,
                     **{k: s.get(k) for k in ("steps", "distance", "mean_vx", "max_abs_lateral", "fell", "time")},
                     "quality": {k: v["median"] for k, v in qa.items()}})
    (out_dir / "review.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    cols = [("gap_min_mm", "最小腳距 mm"), ("touch_frac_pct", "腳碰腳 %"), ("td_roll_deg", "著地 roll °"),
            ("contact_roll_deg", "支撐 roll °"), ("apex_mean_mm", "抬腳 mm"), ("slip_mm_s", "滑移 mm/s"), ("yaw_rate_deg_s", "機身 yaw °/s"),
            ("liftoff_margin_mm", "抬腳時 ξ mm"), ("phase_min_margin_mm", "單腳最差 ξ mm"), ("cp_out_frac_pct", "ξ 出界 >10mm %"),
            ("torso_roll_max_deg", "軀幹側傾 °"), ("tail_yaw_max_deg", "尾巴擺幅 °"), ("knee_vmax_rad_s", "膝最快 rad/s"),
            ("tail_vmax_rad_s", "尾巴最快 rad/s"), ("fast_frac_pct", "接近速度上限 %"), ("over_rated_frac_pct", "超過額定扭矩 %")]
    md = ["| 案例 | 成功 | 距離 m | 速度 m/s | 側偏 m | " + " | ".join(c[1] for c in cols) + " |",
          "|---" * (5 + len(cols)) + "|"]
    for r in rows:
        qv = r["quality"]
        md.append(f"| {r['case']} | {'是' if r['success'] else '否'} | {r['distance'] or 0:.2f} | {r['mean_vx'] or 0:.3f} | "
                  f"{r['max_abs_lateral'] or 0:.3f} | " + " | ".join(f"{qv.get(c[0], float('nan')):.1f}" for c in cols) + " |")
    (out_dir / "review.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print("\n".join(md))
    print(f"[review] output: {out_dir}")
    env.close()


if __name__ == "__main__":
    main()
    app.close()
