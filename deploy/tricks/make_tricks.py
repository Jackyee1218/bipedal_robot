r"""Xbox-button tricks: choreography -> joint table for the firmware (``deploy/firmware/src/tricks_table.h``).

    .venv_cad\Scripts\python.exe deploy\tricks\make_tricks.py            # writes the table, prints balance margins and joint speeds
    .venv_cad\Scripts\python.exe deploy\tricks\make_tricks.py --check    # only compares the table with the file (exit 1 if different)

A trick is a list of (seconds, pose). A pose is what the trunk does (roll + = leans right, pitch + = leans forward, z = height of the
hip-roll axes) with both soles where they are; the joint angles come from inverse kinematics on the URDF, the hips shift so that the
centre of mass stays above the soles. Between two poses the firmware moves every joint along a smoothstep. Every trick starts and ends
in the level crouch (``STILL_DEG`` in controller.c)."""
import argparse
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "hardware" / "robot_v3" / "urdf" / "custom_biped_v3.urdf"
OUT = ROOT / "deploy" / "firmware" / "src" / "tricks_table.h"
JOINTS = [f"{s}_{j}" for s in ("left", "right") for j in ("hip_roll", "hip_pitch", "knee", "ankle_pitch")] + ["tail_yaw", "tail_pitch"]
DEFAULT = np.array([0, -3.6, 34, -30.4, 0, -3.6, 34, -30.4, 0, 0.0])  # DEFAULT_POS [deg]
CROUCH = np.array([0, -13, 26, -13, 0, -13, 26, -13, 0, 12.0])  # STILL_DEG: level crouch relative to DEFAULT_POS [deg]
LOWER = np.array([-25, -55, 0, -60] * 2 + [-60, -45.0])
UPPER = np.array([25, 45, 110, 60] * 2 + [60, 60.0])
ANKLE_KEEP = 5.0  # deg kept free before the ankle range: +-60 is a design value, not a measured stop (docs/backlog.md #13)
SOLE = (90.0, 55.0, 8.0, 25.0)  # length, width, outward offset, ankle height [mm]
Z0 = 166.45  # hip-roll axis height of the crouch [mm]


def _vec(s):
    return np.array([float(x) for x in s.split()])


_tree = ET.parse(URDF).getroot()
_links = {ln.get("name"): (float(ln.find("inertial/mass").get("value")), 1000 * _vec(ln.find("inertial/origin").get("xyz")))
          for ln in _tree.findall("link") if ln.find("inertial") is not None}
_joints = [(j.get("name"), j.find("parent").get("link"), j.find("child").get("link"), 1000 * _vec(j.find("origin").get("xyz")),
            _vec(j.find("axis").get("xyz")) if j.find("axis") is not None else None) for j in _tree.findall("joint")]


def rot(axis, deg):
    a, (x, y, z) = math.radians(deg), axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


def masses(tip=0.028, shift=-8.0, scale=0.91):
    """Measured mass layout (simulation/env/scenarios.py _REAL_MASS_NOMINAL_B): tail tip [kg], torso CoM shift [mm], total scale."""
    m = {k: [w * scale, c.copy()] for k, (w, c) in _links.items()}
    m0, c0 = m["tail_pitch_link"]
    dm = (0.060 - tip) * scale
    m["tail_pitch_link"] = [m0 - dm, (m0 * c0 - dm * np.array([-250.0, 0, 0])) / (m0 - dm)]
    m["base"][1][0] += shift
    return m


def fk(q):
    frames, todo = {"base": (np.eye(3), np.zeros(3))}, list(_joints)
    while todo:
        for j in list(todo):
            name, parent, child, origin, axis = j
            if parent in frames:
                r, p = frames[parent]
                frames[child] = (r @ (rot(axis, q[JOINTS.index(name)]) if name in JOINTS else np.eye(3)), r @ origin + p)
                todo.remove(j)
    return frames


def solve_leg(side, body, base, guess):
    """Four joints that put the sole flat on the ground, its centre at world x = 0."""
    o, s, q = (0, 1, guess.copy()) if side == "left" else (4, -1, guess.copy())

    def error(v):
        full = np.zeros(10)
        full[o:o + 4] = v
        r, p = fk(full)[f"{side}_foot"]
        r, p = body @ r, body @ p + base
        c = p + r @ np.array([0, s * SOLE[2], -SOLE[3]])
        return np.array([c[0], c[2], math.degrees(math.asin(-r[2, 0])), math.degrees(math.atan2(r[2, 1], r[2, 2]))])

    for _ in range(40):
        e = error(q)
        if np.abs(e).max() < 1e-6:
            return q
        jac = np.stack([(error(q + d) - e) / 1e-3 for d in np.eye(4) * 1e-3], 1)
        q = q - np.clip(np.linalg.solve(jac, e), -15, 15)
    raise ValueError(f"{side} leg cannot reach this pose")


def pose(roll=0.0, pitch=0.0, z=Z0, yaw=0.0, tail=12.0, ahead=2.5):
    """Joint angles [deg] of a trunk pose with both soles flat. ``ahead``: centre of mass in front of the sole centres [mm]."""
    body, m = rot((0, 1, 0), pitch) @ rot((1, 0, 0), roll), masses()
    q, x = DEFAULT + CROUCH, 13.0
    q[8:] = yaw, tail
    for _ in range(12):
        base = np.array([x, 0.0, z])
        for i, side in enumerate(("left", "right")):
            q[4 * i:4 * i + 4] = solve_leg(side, body, base, q[4 * i:4 * i + 4])
        f = fk(q)
        com = sum(w * (body @ (f[k][0] @ c + f[k][1]) + base) for k, (w, c) in m.items()) / sum(w for w, _ in m.values())
        x -= com[0] - ahead
    lo, hi = LOWER.copy(), UPPER.copy()
    lo[[3, 7]] += ANKLE_KEEP
    if ((q < lo - 1e-6) | (q > hi + 1e-6)).any():
        raise ValueError("joint range: " + ", ".join(f"{n} {v:.0f}" for n, v, a_, b_ in zip(JOINTS, q, lo, hi) if not a_ <= v <= b_))
    return q


def margins(q, roll, pitch):
    """Smallest distance of the centre of mass from the edge of the support area [mm] for four measured / assumed mass layouts."""
    f, body, out = fk(q), rot((0, 1, 0), pitch) @ rot((1, 0, 0), roll), []
    pts = []
    for side, s in (("left", 1), ("right", -1)):
        r, p = f[f"{side}_foot"]
        for x in (SOLE[0] / 2, -SOLE[0] / 2):
            for y in (-SOLE[1] / 2, SOLE[1] / 2):
                pts.append((body @ (r @ np.array([x, s * SOLE[2] + y, -SOLE[3]]) + p))[:2])
    pts = np.array(pts)
    for tip, shift in ((0.028, -8), (0.022, 0), (0.034, -16), (0.050, -19)):
        m = masses(tip, shift)
        c = (sum(w * (body @ (f[k][0] @ v + f[k][1])) for k, (w, v) in m.items()) / sum(w for w, _ in m.values()))[:2]
        # the support area is convex: smallest over directions of (farthest corner - centre of mass)
        d = np.stack([np.cos(np.linspace(0, 2 * np.pi, 360)), np.sin(np.linspace(0, 2 * np.pi, 360))], 1)
        out.append(((pts @ d.T).max(0) - c @ d.T).min())
    return min(out)


def P(**kw):
    return kw


REST = P()


def lean(s):
    """Lean to one side (s = 1: right); the body bobs and the tail wags on the other side as a counterweight."""
    wag = [(0.4, P(roll=s * 11, z=160, yaw=0, tail=34)), (0.4, P(roll=s * 11, z=170, yaw=-s * 40, tail=22))]
    return [(0.8, wag[1][1]), *4 * wag, (0.9, REST)]


# (name, comment, [(seconds, pose), ...]); the firmware adds the move into the crouch before and the settling after a trick.
# Amplitudes: enlarged on 2026-12-31 (user: livelier). Larger rolls were tried as well: 12 deg in the dance is broken off more often. With
# the tail on the side of the lean (first version) the centre of mass moves up to 12 mm to that side and weak robots tip over;
# on the other side it stays within 5 mm.
TRICKS = [
    ("BOW", "Y: bow", [
        (1.0, P(pitch=22, z=166, tail=30)), *[(0.35, P(pitch=22, z=166, yaw=s * 18, tail=30)) for s in (1, -1, 1)],
        (0.3, P(pitch=22, z=166, tail=30)), (1.0, P(pitch=-5, z=173, tail=20)), (0.6, REST)]),
    ("DANCE", "RB: dance", [
        *[(0.58 if k else 0.5, P(roll=s * 10, z=162, yaw=-s * 26, tail=26)) for k, s in enumerate((1, -1) * 3)],  # sway
        (0.5, P(z=156, tail=6)), *3 * [(0.42, P(z=175, tail=34)), (0.42, P(z=156, tail=6))],  # bounce
        *[x for s in (-1, 1, -1, 1) for x in ((0.4, P(roll=s * 10, z=169, yaw=-s * 26, tail=30)), (0.35, P(z=158, tail=14)))],  # both
        (0.8, P(pitch=-8, z=172, tail=30)), *[(0.35, P(pitch=-8, z=172, yaw=s * 18, tail=30)) for s in (1, -1)], (0.9, REST)]),
    # Heel taps (toes on the ground) were tried here on 2026-12-31: with hardware errors 10-24 % leaned too far, however low the heel.
    ("LEAN_LEFT", "D-pad left: lean to the left and wag", lean(-1)),
    ("LEAN_RIGHT", "D-pad right: lean to the right and wag", lean(1)),
]


def build():
    rows, report, crouch = [], [], DEFAULT + CROUCH
    for name, comment, steps in TRICKS:
        q0, keys, worst, speed, total = crouch, [], 1e9, (0.0, ""), 0.0
        for sec, kw in steps:
            if kw:
                q = pose(**kw)
                worst = min(worst, margins(q, kw.get("roll", 0), kw.get("pitch", 0)))
            else:
                q = crouch
            v = 1.5 * np.abs(q - q0) / sec  # smoothstep peak
            speed = max(speed, (float(v.max()), JOINTS[int(v.argmax())]))
            keys.append((round(1000 * sec), np.round(10 * (q - DEFAULT)).astype(int), round(kw.get("pitch", 0)), round(kw.get("roll", 0))))
            q0, total = q, total + sec
        rows.append((name, comment, keys))
        report.append(f"{name:10s} {total:4.1f} s  smallest balance margin {worst:3.0f} mm  fastest joint {speed[0]:3.0f} deg/s ({speed[1]})")
    text = ["/* Generated by deploy/tricks/make_tricks.py -- do not edit. Joint angles relative to DEFAULT_POS [0.1 deg], joint order of",
            "   JOINT_NAMES; pitch / roll: expected trunk lean [deg] (forward / right positive). */", "#pragma once", ""]
    for name, comment, keys in rows:
        text.append(f"static const trick_key KEYS_{name}[] = {{ /* {comment} */")
        text += [f"    {{{ms}, {{{', '.join(map(str, d))}}}, {p}, {r}}}," for ms, d, p, r in keys]
        text.append("};")
    text += ["", "static const trick_def TRICKS[TRICK_COUNT] = {"]
    text += [f'    [TRICK_{n}] = {{"{n}", KEYS_{n}, sizeof(KEYS_{n}) / sizeof(KEYS_{n}[0])}},' for n, _, _ in rows]
    text += ["};", ""]
    return "\n".join(text), report


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    src = (ROOT / "deploy" / "firmware" / "src" / "controller.c").read_text(encoding="utf-8")
    still = [float(v) for v in re.search(r"STILL_DEG\[NUM_JOINTS\] = \{(.*?)\}", src).group(1).split(",")]
    assert still == CROUCH.tolist(), "CROUCH differs from STILL_DEG in controller.c"
    table, lines = build()
    print("\n".join(lines))
    if args.check:
        same = OUT.is_file() and OUT.read_text(encoding="utf-8") == table
        print("table", "up to date" if same else "DIFFERENT: run make_tricks.py")
        sys.exit(0 if same else 1)
    OUT.write_text(table, encoding="utf-8", newline="\n")
    print("wrote", OUT.relative_to(ROOT))
