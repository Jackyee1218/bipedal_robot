r"""Record a simulated session with ground truth, to check deploy/viewer against Isaac Lab.

Runs a student policy in Isaac Lab (same sequence as the real robot: fixed stance, then WALK) and writes, per control
step, the firmware-format 'T' line (gyro, gravity in the body frame, heading, phase, joint angles, joint targets: what
the viewer gets from the real robot) followed by a 'GT' line with what the simulator knows but the robot does not:

    GT roll pitch yaw  base_x base_y base_z  lf_x lf_y lf_z  rf_x rf_y rf_z  com_x com_y com_z  contact_l contact_r
       body attitude [rad] from the root quaternion; base origin in the world [m] (relative to the spawn point);
       foot link origins (ankle axes) and the whole-body centre of mass in the BASE frame [m]; foot contact 0/1.

deploy/viewer/viewer.html recomputes attitude, foot positions and CoM from the T line alone and reports the error
against the GT line ("驗證" panel), i.e. it checks the viewer's kinematics, model masses and attitude formula.

    set CUSTOM_BIPED_VERSION=2
    tools\isaacpy.cmd deploy\viewer\record_sim_session.py --student outputs/robot_v2/control/sim2real/student_v2slow_20261123_181749/student.pt --vx 0.05 --freq 1.0

Output: outputs/robot_v2/deploy/sim_sessions/<student run>_<scenario>_vx<..>_f<..>_<time>/console.log (+ test.txt).
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "control")]
from isaaclab.app import AppLauncher  # noqa: E402
import argparse  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--student", required=True)
p.add_argument("--scenario", default="flat_v1")
p.add_argument("--stand_s", type=float, default=1.0)
p.add_argument("--walk_s", type=float, default=8.0)
p.add_argument("--vx", type=float, default=0.05)
p.add_argument("--freq", type=float, default=1.0)
p.add_argument("--clearance", type=float, default=0.0, help="swing apex command [m], as WALK <vx> <freq> [clearance] (firmware default 0)")
p.add_argument("--seed", type=int, default=0)
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
a.headless = True
app = AppLauncher(a).app

import math  # noqa: E402
from datetime import datetime  # noqa: E402

import torch  # noqa: E402

from flat_pipeline.config import PipelineCfg  # noqa: E402
from sim2real.agents import load_agent_v2  # noqa: E402
from sim2real.common import make_env  # noqa: E402

torch.manual_seed(a.seed)
student = (ROOT / a.student).resolve()
clr = f"_c{a.clearance * 1000:.0f}" if a.clearance else ""
name = f"{student.parent.name}_{a.scenario}_vx{a.vx:.2f}_f{a.freq:.1f}{clr}_{datetime.now():%Y%m%d_%H%M%S}"
out = ROOT / "outputs" / "robot_v2" / "deploy" / "sim_sessions" / name
out.mkdir(parents=True, exist_ok=False)
cfg = PipelineCfg()
env = make_env(cfg, a.scenario, 1, a.stand_s + a.walk_s + 2.0, a.seed, obs_version=2)
agent = load_agent_v2(f"student:{student.as_posix()}", env, cfg.actor, ROOT)
env.reset()
env.cmd_vx[:] = 0.0
env.gait_freq[:] = 0.0
env._get_observations()
robot = env.robot
base_id = env.base_body_id
foot_ids = [robot.find_bodies(n)[0][0] for n in env.rb.FOOT_BODY_NAMES]
mass = robot.data.body_mass.torch[0].to(env.device)  # (bodies,)
DT = env.step_dt


def quat_rotate_inv(q_xyzw: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """Rotate world vectors v (..., 3) into the frame of the unit quaternion q (x, y, z, w)."""
    xyz, w = q_xyzw[:3], q_xyzw[3]
    t = 2.0 * torch.cross(-xyz.expand_as(v), v, dim=-1)
    return v + w * t + torch.cross(-xyz.expand_as(v), t, dim=-1)


def ground_truth() -> list[float]:
    d = robot.data
    q = d.root_link_quat_w.torch[0]  # x, y, z, w (Isaac Lab 3.0)
    x, y, z, w = (float(c) for c in q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pos = d.body_link_pos_w.torch[0]  # (bodies, 3)
    base = pos[base_id]
    feet = quat_rotate_inv(q, torch.stack([pos[i] - base for i in foot_ids]))
    com_w = (d.body_com_pos_w.torch[0] * mass[:, None]).sum(0) / mass.sum()
    com_b = quat_rotate_inv(q, (com_w - base)[None])[0]
    rel = base - env.spawn_origins[0]
    contact = [float(s.data.net_forces_w.torch[0].norm(dim=-1).max() > 0.5) for s in env.foot_sensors]
    return [roll, pitch, yaw, *rel.tolist(), *feet[0].tolist(), *feet[1].tolist(), *com_b.tolist(), *contact]


t_wall = 1_000_000_000.0
step = 0
log = (out / "console.log").open("w", encoding="utf-8", newline="\n")
log.write(f"{t_wall:.3f} MODEL sim {student.parent.name} scenario={a.scenario} masses_g={float(mass.sum()) * 1000:.1f}\n")


def write(state: int) -> None:
    global step
    t = t_wall + step * DT
    J = env.num_legs
    fields = ([str(round(step * DT * 1000)), str(state), "20000", "0", "0"]
              + [f"{v:.4f}" for v in env.base_ang_vel[0].tolist()] + [f"{v:.4f}" for v in env.projected_gravity[0].tolist()]
              + [f"{-float(env.heading_error[0]):.4f}", f"{float(env.gait_phase[0]):.3f}"]
              + [f"{v:.4f}" for v in env.leg_pos[0].tolist()] + [f"{v:.4f}" for v in env.q_target[0].tolist()]
              + ["0"] * J + ["8.0", "0"] + ["0"] * J + ["0"] * J + ["80"] * J + ["0"] * J)
    log.write(f"{t:.3f} T " + " ".join(fields) + "\n")
    log.write(f"{t:.3f} GT " + " ".join(f"{v:.5f}" for v in ground_truth()) + "\n")
    step += 1


zero = torch.zeros(1, env.num_legs, device=env.device)
write(2)
for _ in range(int(round(a.stand_s / DT))):
    env.step(zero)
    write(2)
log.write(f"{t_wall + step * DT:.3f} >> WALK {a.vx:.3f} {a.freq:.2f} {a.clearance:.3f}\n")
env.cmd_vx[:] = a.vx
env.gait_freq[:] = a.freq
env.clearance_cmd[:] = a.clearance
env._get_observations()
act = agent.compute_action(None)
fell = False
for _ in range(int(round(a.walk_s / DT))):
    _, _, term, trunc, _ = env.step(act)
    if bool(term[0] | trunc[0]):
        fell = True
        log.write(f"{t_wall + step * DT:.3f} FAULT episode ended (fall or timeout)\n")
        break
    write(3)
    act = agent.compute_action(None)
log.close()
(out / "test.txt").write_text(f"simulation with ground truth: {student.parent.name}, {a.scenario}, WALK {a.vx} {a.freq}, "
                              f"clearance {a.clearance}, {step} steps{' (ended early)' if fell else ''}\n", encoding="utf-8")
print(f"[sim_session] {step} steps, fell={fell}, mass {float(mass.sum()) * 1000:.1f} g -> {out}")
app.close()
