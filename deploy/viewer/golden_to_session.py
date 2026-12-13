r"""Turn one robot of a simulated golden rollout (deploy/export/record_golden.py) into a session console.log.

The output uses the same 'T' line layout as the firmware (deploy/host/robot_cli.py HEADER), so deploy/viewer/serve.py
shows simulation and real-robot sessions the same way, e.g. to compare the gait, the body attitude and the foot gap.
Sensor values are the simulated raw signals (gyro, gravity in the body frame, heading error, joint angles); the target is
default pose + ACTION_SCALE * clipped action; voltage, temperature and loads are not simulated (written as 0).

    .venv_fw\Scripts\python.exe deploy\viewer\golden_to_session.py outputs\robot_v2\deploy\export_<...> [--env 0]

Output: outputs/robot_v2/deploy/sim_sessions/<export name>_env<k>/console.log (+ test.txt); an existing folder is
never overwritten. Standard library only.
"""
from __future__ import annotations

import argparse
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DT = 0.02  # 50 Hz control period


def config_array(text: str, name: str) -> list[float]:
    m = re.search(name + r"\[NUM_JOINTS\]\s*=\s*\{([^}]*)\}", text)
    if not m:
        sys.exit(f"[golden] {name} not found in robot_config.h")
    return [float(x.strip().rstrip("f")) for x in m.group(1).split(",") if x.strip()]


def config_value(text: str, name: str) -> float:
    m = re.search(r"#define\s+" + name + r"\s+([-0-9.e+]+)f?", text)
    if not m:
        sys.exit(f"[golden] {name} not found in robot_config.h")
    return float(m.group(1))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("export_dir", type=Path)
    ap.add_argument("--env", type=int, default=0)
    ap.add_argument("--out", type=Path, help="session folder (default: outputs/robot_v2/deploy/sim_sessions/...)")
    a = ap.parse_args()
    exp = a.export_dir.resolve()
    raw = (exp / "golden_rollout.bin").read_bytes()
    steps, envs, J, od = struct.unpack("<4i", raw[:16])
    if not 0 <= a.env < envs:
        sys.exit(f"[golden] --env must be 0..{envs - 1}")
    cfg = (exp / "robot_config.h").read_text(encoding="utf-8")
    default = config_array(cfg, "DEFAULT_POS")
    scale, clip = config_value(cfg, "ACTION_SCALE"), config_value(cfg, "ACTION_CLIP")
    row = 11 + 3 * J + od + J
    out = a.out or ROOT / "outputs" / "robot_v2" / "deploy" / "sim_sessions" / f"{exp.name}_env{a.env}"
    out.mkdir(parents=True, exist_ok=False)
    t_wall = 1_000_000_000.0  # fixed fake epoch: replays are reproducible
    with (out / "console.log").open("w", encoding="utf-8", newline="\n") as log:
        log.write(f"{t_wall:.3f} MODEL sim golden_rollout {exp.name} env {a.env}\n")
        walking = False
        for s in range(steps):
            off = 16 + 4 * row * (s * envs + a.env)
            v = struct.unpack(f"<{row}f", raw[off:off + 4 * row])
            ang_vel, grav, head_err, cmd_vx, freq, phase = v[0:3], v[3:6], v[6], v[7], v[8], v[9]
            q = v[11:11 + J]
            last_act = v[11 + 2 * J:11 + 3 * J]
            if freq > 0 and not walking:
                walking = True
                log.write(f"{t_wall + s * DT:.3f} >> WALK {cmd_vx:.3f} {freq:.2f}\n")
            target = [d + scale * max(-clip, min(clip, x)) for d, x in zip(default, last_act)]
            state = 3 if walking else 2
            fields = ([f"{round(s * DT * 1000)}", str(state), "20000", "0", "0"]
                      + [f"{x:.4f}" for x in ang_vel] + [f"{x:.4f}" for x in grav] + [f"{-head_err:.4f}", f"{phase:.3f}"]
                      + [f"{x:.4f}" for x in q] + [f"{x:.4f}" for x in target] + ["0"] * J + ["8.0", "0"]
                      + ["0"] * J + ["0"] * J + ["80"] * J + ["0"] * J)
            log.write(f"{t_wall + s * DT:.3f} T " + " ".join(fields) + "\n")
    (out / "test.txt").write_text(f"simulation golden rollout {exp.name} env {a.env} ({steps} steps)\n", encoding="utf-8")
    print(f"[golden] {steps} frames -> {out / 'console.log'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
