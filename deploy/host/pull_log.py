"""Read the on-board log of the last run (firmware command LOG) and save it as csv, with a summary per 5 s of walking.

The board records the last 100 s in RAM, also for walks started with the board keys. After the walk: torque off, leave the battery on,
plug in USB, then

    .venv_fw/Scripts/python.exe deploy/host/pull_log.py --label g2r_0.10_60s

Output: outputs/robot_v3/deploy/sessions/<date>_log_<label>/run.csv + summary.txt (existing folders are never overwritten)."""
import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
J = ["left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle_pitch", "right_hip_roll", "right_hip_pitch", "right_knee",
     "right_ankle_pitch", "tail_yaw", "tail_pitch"]
COLS = (["t_s", "state", "fault", "v_min", "temp_max", "gx", "gy", "gz", "wx", "wy", "wz", "heading", "target_heading", "phase", "cmd_vx"]
        + [f"q_{j}" for j in J] + [f"target_{j}" for j in J])
SCALE = [1e-3, 1, 1, 0.1, 1] + [1e-4] * 3 + [1e-3] * 3 + [1e-4] * (4 + 2 * len(J))
WALK = 3


def parse(lines: list[str]) -> list[list[float]]:
    rows = []
    for s in lines:
        f = s.split()
        if f[:1] == ["L"] and len(f) == len(COLS) + 1:
            rows.append([int(x) * k for x, k in zip(f[1:], SCALE)])
    return rows


def summary(rows: list[list[float]]) -> str:
    c = {n: i for i, n in enumerate(COLS)}
    out = [f"entries {len(rows)}, {rows[-1][0] - rows[0][0]:.1f} s, last state {rows[-1][1]:.0f}, fault {rows[-1][2]:.0f}"]
    w = [r for r in rows if r[c["state"]] == WALK]
    if not w:
        return "\n".join(out + ["no walking in this log"])
    out.append("walk time | lean (nose down +) | roll | heading | error to target | lowest voltage | temp")
    t0, h0 = w[0][0], w[0][c["heading"]]
    wrap = lambda x: math.atan2(math.sin(x), math.cos(x))  # noqa: E731
    for k in range(int((w[-1][0] - t0) / 5) + 1):
        b = [r for r in w if 5 * k <= r[0] - t0 < 5 * (k + 1)]
        if not b:
            continue
        mean = lambda f: math.degrees(sum(f(r) for r in b) / len(b))  # noqa: E731
        out.append(f"{5 * k:3d}-{5 * k + 5:3d} s | {mean(lambda r: math.asin(max(-1, min(1, r[c['gx']])))):+6.2f} deg | "
                   f"{mean(lambda r: math.atan2(-r[c['gy']], -r[c['gz']])):+6.2f} | {mean(lambda r: wrap(r[c['heading']] - h0)):+7.1f} | "
                   f"{mean(lambda r: wrap(r[c['target_heading']] - r[c['heading']])):+7.1f} | {min(r[c['v_min']] for r in b):5.1f} V | "
                   f"{max(r[c['temp_max']] for r in b):.0f} C")
    return "\n".join(out)


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--label", default="run")
    ap.add_argument("--robot", default="3")
    a = ap.parse_args()
    import serial  # pyserial

    from robot_cli import find_port

    with serial.Serial(a.port or find_port(), 115200, timeout=0.5) as ser:
        time.sleep(0.3)
        ser.reset_input_buffer()
        ser.write(b"\nLOG\n")
        lines, last = [], time.time()
        while time.time() - last < 5.0:
            s = ser.readline().decode("ascii", "replace").strip()
            if not s:
                continue
            last = time.time()
            if s.startswith(("LOG", "L ", "ERROR LOG")):
                lines.append(s)
            if s.startswith(("LOG END", "ERROR LOG")):
                break
    head = next((s for s in lines if s.startswith("LOG BEGIN")), None)
    if head is None or lines[-1] != "LOG END":
        raise SystemExit(f"no complete log received: {lines[-1] if lines else 'no answer'}")
    rows = parse(lines)
    want = int(head.split("n=")[1].split()[0])
    if not rows:
        raise SystemExit("the log is empty (no run since power-on)")
    out = ROOT / "outputs" / f"robot_v{a.robot}" / "deploy" / "sessions" / f"{time.strftime('%Y%m%d_%H%M%S')}_log_{a.label}"
    out.mkdir(parents=True, exist_ok=False)
    (out / "run.csv").write_text(",".join(COLS) + "\n" + "\n".join(",".join(f"{x:.4f}" for x in r) for r in rows) + "\n", encoding="ascii")
    text = head + (f"\nWARNING {want - len(rows)} lines lost" if want != len(rows) else "") + "\n" + summary(rows)
    (out / "summary.txt").write_text(text + "\n", encoding="utf-8")
    print(text + f"\nsaved {out}")


if __name__ == "__main__":
    main()
