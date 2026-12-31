r"""Staged hanging test of robot v2 with per-servo voltage / current / load / temperature tables (2026-11-25).
Replaces demo_hanging.ps1 (2026-11-23): same two sequences, plus firmware / servo checks and a report.

Modes:
  play : open-loop slowed preview of the simulated gait: INIT -> PLAY <rate> <loops> -> back to stance -> STOP
  walk : closed-loop policy: INIT -> WALK <vx> <freq> for N s -> STAND -> STOP
Stages (one, or `all` in order):
  check  : board answers, flashed firmware build / model, SCAN finds the 10 servos (ID, voltage, temperature); torque off
  flash  : flash the model's pinned UF2 when the flashed build differs (deploy/firmware/flash_firmware.ps1), check again
  run    : the mode's sequence, then STOP (torque off)
  report : per-servo table (tracking error, voltage, temperature, current / load registers) -> report.md

  .venv_fw\Scripts\python.exe deploy\field_tests\hanging_test.py all                                   # play, v2ft, 0.5x
  .venv_fw\Scripts\python.exe deploy\field_tests\hanging_test.py all --mode walk --model v2slow       # WALK 0.05 1.0, 6 s
  .venv_fw\Scripts\python.exe deploy\field_tests\hanging_test.py all --mode walk --model v2ft --vstop 5.5
  .venv_fw\Scripts\python.exe deploy\field_tests\hanging_test.py report [--session <dir>]

Firmware 0.2 builds (outputs/robot_v2/deploy/firmware_build/, the .uf2 is in git since 2026-12-13 so the laptop can
flash after git pull): v2slow 20261213_224607 (export 20261213_224423, rebuilt on the desktop from the same student and
calibration; playback vx 0.05, 1.0 Hz). v2ft 20261125_155757 (export 20261123_103850) exists only on the old machine:
rebuild it once the v2ft student is back (deploy/export, deploy/firmware/build_firmware.sh) and update MODELS.
Older v2slow build 20261125_155809 (export 20261124_193736) is the same firmware source.
PLAY 0.5 1 = 1.5 s ramp + 8.1 s gait + 1.5 s ramp. INIT can take 11 s (tail hanging at -75 deg); we poll STATUS.
Safety: the robot must hang free and be held; STOP at the end switches torque off (legs and tail drop). Any byte sent
during PLAY aborts it with torque off, so nothing is sent until "PLAY done". On the floor, --vstop below 6.5 V requires
--tethered-floor. An explicit voltage stop setting is restored to 6.5 V after STOP.
Units: volt_raw 0.1 V; current_raw x 6.5 mA is the HLS-series factor, NOT verified for the HD-1910 (backlog #21, E4).
Output: outputs/robot_v2/deploy/sessions/<time>/ console.log, servo_telemetry.csv (per tick, per servo), report.md.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
from gamepad import Gamepad  # noqa: E402  (same folder)
from robot_cli import HEADER as T_HEADER  # noqa: E402  (firmware "T" telemetry columns, deploy/host)

ROOT = Path(__file__).resolve().parents[2]
DEPLOY_OUT = ROOT / "outputs" / "robot_v2" / "deploy"  # set from the model's robot version in main()
JOINTS = ["left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle_pitch", "right_hip_roll", "right_hip_pitch",
          "right_knee", "right_ankle_pitch", "tail_yaw", "tail_pitch"]
SERVO_IDS = list(range(1, 11))
MODELS = {  # robot version, firmware build, default WALK command (inside the model's trained range)
    "v2ft": {"robot": 2, "build": "20261125_155757", "freq": 1.6, "vx": 0.05},
    "v2slow": {"robot": 2, "build": "20261213_224607", "freq": 1.0, "vx": 0.05},
    # robot v3 students (2026-12-15): trained at 0.9-1.1 Hz, 0.03-0.055 m/s.
    # v3 = round 2 student_v3tightvx (best with the measured servo delay); v3r1 = round 1 student_v3 (fallback).
    "v3": {"robot": 3, "build": "20261215_061558", "freq": 1.0, "vx": 0.045},
    "v3r1": {"robot": 3, "build": "20261215_034906", "freq": 1.0, "vx": 0.045},
    # v3r5 = round 5 student_v3swing (2026-12-15: lifts the feet ~14 mm, capture point over the stance foot before lift-off)
    "v3r5": {"robot": 3, "build": "20261215_145337", "freq": 1.0, "vx": 0.045},
    "g2c": {"robot": 3, "vx": 0.05, "freq": 1.5, "vx_range": (0.05, 0.10), "freq_range": (1.5, 2.0),
            "export": "export_student_g2c_20261216_153437_20261217_082716"},
    # g2t2 (2026-12-22, decisions.md #45): g2r trained further to turn in place; "turns" enables the steering keys
    "g2t2": {"robot": 3, "vx": 0.10, "freq": 1.5, "vx_range": (0.05, 0.10), "freq_range": (1.5, 2.0), "turns": True,
             "export": "export_student_g2t2_20261222_230836_20261223_001428"},
    # g2t4 (2026-12-23): g2t2 trained further for gentler turns after it tripped the 5.5 V stop in its first turn on the robot
    "g2t4": {"robot": 3, "vx": 0.10, "freq": 1.5, "vx_range": (0.05, 0.10), "freq_range": (1.5, 2.0), "turns": True,
             "export": "export_student_g2t4_20261223_193514_20261223_195628"},
}
# Released models with their public names (straight-v1, steer-v1, steer-v2): deploy/models/models.json. The training codes still work.
RELEASED = json.loads((ROOT / "deploy" / "models" / "models.json").read_text(encoding="utf-8"))
MODELS.update(RELEASED)
ALIASES = {m["code"]: name for name, m in RELEASED.items()}  # g2r -> straight-v1, g2t8 -> steer-v1
CURRENT_MA_PER_RAW = 6.5  # not verified for HD-1910
V_WARN = 7.0              # idle bus voltage below this: warn before the run
FIELDS = ["q", "target", "volt_raw", "temp", "load_raw", "current_raw"]
RAW_TARGET_FIELDS = [f"raw_target_{j}" for j in JOINTS]
SERVO_HEADER = ["t_ms", "state"] + [f"{f}_{j}" for j in JOINTS for f in FIELDS] + RAW_TARGET_FIELDS
STATE_FAULT = "4"         # controller.c: OFF INIT STAND WALK FAULT
TARGET_STATES = {"1", "2", "3", "PLAY"}  # INIT, STAND, WALK and playback carry live targets.


def model_build(model: str) -> str | None:
    profile = MODELS[model]
    if "build" in profile:
        return profile["build"]
    builds = ROOT / "outputs" / f"robot_v{profile['robot']}" / "deploy" / "firmware_build"
    for info in sorted(builds.glob("*/build_info.txt"), reverse=True):
        text = info.read_text(encoding="utf-8")
        if "XBOX_TRICKS=ON" in text:  # builds with the trick buttons (deploy/tricks) are only flashed by path
            continue
        export = next((line[8:] for line in text.splitlines() if line.startswith("export: ")), "")
        if Path(export.replace("\\", "/")).name == profile["export"] and (info.parent / "biped_runtime.uf2").is_file():
            return info.parent.name
    return None


def find_port() -> str:
    for p in list_ports.comports():
        if "BIPED V2 RUNTIME" in (p.product or "") or "BIPED V2 RUNTIME" in (p.description or ""):
            return p.device
    rp = [p.device for p in list_ports.comports() if p.vid == 0x2E8A]  # Raspberry Pi USB VID (RP2350 board)
    if len(rp) == 1:
        return rp[0]
    sys.exit("[check] FAIL board not found over USB (is the MANGO X4 plugged in?); use --port COMx")


class Board:
    """Serial link; every line goes to console.log when a log file is given."""

    def __init__(self, port: str, log=None) -> None:
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.log = log
        self.buf = b""
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def send(self, cmd: str) -> None:
        if self.log:
            self.log.write(f"{time.time():.3f} >> {cmd}\n")
        self.ser.write((cmd + "\n").encode("ascii"))

    def lines(self, seconds: float):
        """Yield board lines for up to `seconds` (the caller may stop early)."""
        end = time.time() + seconds
        while time.time() < end:
            self.buf += self.ser.read(8192)
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").rstrip("\r")
                if self.log:
                    self.log.write(f"{time.time():.3f} {line}\n")
                yield line

    def ask(self, cmd: str, until: str, seconds: float = 5.0) -> list[str]:
        self.send(cmd)
        out = []
        for line in self.lines(seconds):
            out.append(line)
            if line.startswith(until):
                break
        return out

    def close(self) -> None:
        self.ser.close()


# ---------------------------------------------------------------- stages

def stage_check(port: str, build: str) -> dict:
    print("\n=== Stage 1: board, firmware, servos (torque stays off) ===")
    b = Board(port)
    try:
        status = b.ask("STATUS", "IMU")
        scan = b.ask("SCAN", "SCAN done", 15.0)
    finally:
        b.close()
    info = {"build": None, "model": None, "playback": None, "servos": {}}
    for line in status:
        if line.startswith("STATUS"):
            m = re.search(r"state=(\S+) fault=(\S+)", line)
            info["state"], info["fault"] = (m.group(1), m.group(2)) if m else ("?", "?")
            info["fw"] = " ".join(line.split()[1:3])
            info["io_status"] = re.findall(
                r"\b(?:torque|imu|imu_chip|sync_read|aligned|vstop|keys|key_vx|key_freq|key_delay|key_vstop)=\S+", line)
        if line.startswith("MODEL"):
            info["model"] = line.split()[1]
            m = re.search(r"build=(\S+)", line)
            info["build"] = m.group(1) if m else None
            m = re.search(r"playback=(\d)", line)
            info["playback"] = m.group(1) == "1" if m else None
    for line in scan:
        m = re.match(r"SCAN id=(\d+) .*volt=([\d.]+) temp=(\d+)", line)
        if m:
            info["servos"][int(m.group(1))] = (float(m.group(2)), int(m.group(3)))
    print(f"firmware : {info.get('fw', '?')}  build={info['build']}  (want {build})")
    print(f"model    : {info['model']}  playback={'yes' if info['playback'] else 'no/unknown'}")
    print(f"state    : {info.get('state', '?')}  fault={info.get('fault', '?')}")
    if info.get("io_status"):
        print("status   : " + "  ".join(info["io_status"]))
    print("\n| ID | joint | voltage V | temp C |\n|---|---|---|---|")
    for sid, name in zip(SERVO_IDS, JOINTS):
        v = info["servos"].get(sid)
        print(f"| {sid} | {name} | {v[0]:.1f} | {v[1]} |" if v else f"| {sid} | {name} | MISSING | - |")
    missing = [s for s in SERVO_IDS if s not in info["servos"]]
    info["servos_ok"] = not missing and len(info["servos"]) == len(SERVO_IDS)
    info["build_ok"] = info["build"] == build
    volts = [v for v, _ in info["servos"].values()]
    if not info["servos"]:
        print("[check] FAIL no servo answers: servo power off, or servo cable not on the UART1 (GPIO8/9) connector")
    elif missing:
        print(f"[check] FAIL missing servo IDs {missing}: check the daisy-chain cable before / at those servos")
    else:
        print(f"[check] servos OK: 10/10, voltage {min(volts):.1f}-{max(volts):.1f} V")
        if min(volts) < V_WARN:
            print(f"[check] WARNING idle voltage {min(volts):.1f} V < {V_WARN} V: supply is weak")
    if info["build"] is None:
        print("[check] firmware UNKNOWN (no build reported)")
    else:
        print(f"[check] firmware {'OK' if info['build_ok'] else 'NEEDS FLASH'}")
    return info


def watch_keys(port: str, seconds: float) -> None:
    board = Board(port)
    try:
        status = board.ask("STATUS", "STATUS", 2.0)
        if not any(line.startswith("STATUS ") and "state=OFF" in line and "torque=0" in line for line in status):
            sys.exit("[keys] 控制器必須處於 OFF 且扭矩關閉。")
        deadline = time.monotonic() + seconds
        previous = None
        while time.monotonic() < deadline:
            lines = board.ask("KEYS", "KEYS ", 0.6)
            reading = next((line for line in lines if line.startswith("KEYS ")), None)
            if reading is None:
                detail = next((line for line in lines if line.startswith("ERROR ")), "USB 回應逾時")
                sys.exit(f"[keys] 讀取失敗（{detail}），請確認韌體支援 KEYS。")
            if previous is None:
                print(f"[keys] 逐顆按住約 1 秒再放開，共監看 {seconds:g} 秒。實測按下為 1、放開為 0。", flush=True)
            if reading != previous:
                print(reading, flush=True)
                previous = reading
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        board.close()


def stage_flash(port: str, build: str) -> None:
    uf2 = DEPLOY_OUT / "firmware_build" / build / "biped_runtime.uf2"
    if not uf2.exists():
        sys.exit(f"[flash] FAIL {uf2} not found")
    print(f"\n=== Stage 2: flash {uf2.parent.name} ===")
    script = ROOT / "deploy" / "firmware" / "flash_firmware.ps1"
    r = subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(script), "-Uf2", str(uf2),
                        "-Port", port])
    if r.returncode != 0:
        sys.exit("[flash] FAIL flashing did not complete (see output above)")
    time.sleep(2.0)


def t_to_servo_row(line: str) -> list[str] | None:
    """Firmware 0.2 'T' line -> SERVO_HEADER row (None for older firmware without per-servo voltage)."""
    v = dict(zip(T_HEADER, line.split()[1:]))
    if f"temp_{JOINTS[-1]}" not in v:
        return None
    row = [v["t_ms"], v["state"]]
    for j in JOINTS:
        row += [v[f"q_{j}"], v[f"target_{j}"], v[f"volt_raw_{j}"], v[f"temp_{j}"], v[f"load_raw_{j}"],
                v[f"current_raw_{j}"]]
    return row + [v.get(field, "").replace("nan", "") for field in RAW_TARGET_FIELDS]


def init_to_stand(b: Board, pre: list[str]) -> None:
    for cmd in ["ALIGN"] + pre + ["INIT"]:
        b.send(cmd)
        for line in b.lines(1.0):
            print(line)
            if line.startswith("ERROR"):
                raise RuntimeError(line)
    t_end = time.time() + 25.0
    while time.time() < t_end:
        b.send("STATUS")
        for line in b.lines(1.0):
            if line.startswith("ERROR") or ("fault=" in line and "fault=NONE" not in line):
                raise RuntimeError(line)
            if line.startswith("STATUS"):
                print(f"[run] INIT ... {line.split()[3]}")
                if "state=STAND" in line:
                    return
    raise RuntimeError("INIT did not reach STAND in 25 s")


def key_pressed() -> str | None:
    """A key pressed in this console window (Windows), else None; never blocks."""
    try:
        import msvcrt
    except ImportError:
        return None
    if not msvcrt.kbhit():
        return None
    ch = msvcrt.getwch()
    return ch if ch not in ("\x00", "\xe0") else (msvcrt.getwch() and "?")


ENTER_KEYS = ("\r", "\n")
TORQUE_OFF_KEYS = ("\x1b", "x")  # during WALK: Esc / x = immediate STOP; Space / Enter = STAND


def hold_until_key(b: Board, w, prompt: str, accepted: tuple[str, ...] | None = None) -> str:
    """Keep logging telemetry while the robot holds its pose until an accepted key."""
    print(prompt, flush=True)
    while True:
        for line in b.lines(0.1):
            if line.startswith("T "):
                row = t_to_servo_row(line)
                if row:
                    w.writerow(row)
                    if row[1] == STATE_FAULT:
                        raise RuntimeError("FAULT while standing (see console.log)")
            elif line.startswith("ERROR"):
                raise RuntimeError(line)
        k = key_pressed()
        if k and (accepted is None or k.lower() in accepted):
            return k.lower()


def countdown(b: Board, w, seconds: int = 3) -> str | None:
    """Log telemetry during the countdown and return the key that cancelled it, if any."""
    for n in range(seconds, 0, -1):
        print(f"\r[run] WALK in {n} s (Esc / x / q cancels)   ", end="", flush=True)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            for line in b.lines(0.05):
                if line.startswith("T "):
                    row = t_to_servo_row(line)
                    if row:
                        w.writerow(row)
                        if row[1] == STATE_FAULT:
                            raise RuntimeError("FAULT while standing (see console.log)")
            key = key_pressed()
            if key and key not in ENTER_KEYS:
                print()
                return key
    print()
    return None


MAX_CONTINUOUS_S = 300.0  # --seconds 0: walk until a key, at most this long (battery)
TURN_KEY_DEG = 30.0  # one press of a / d moves the target heading by this much
TURN_KEY_GAP_S = 0.25  # ignore the key repeat of a held key


def steer(b: Board, key: str, a, state: dict) -> bool:
    """Steering keys of a model that can turn: a / d = target heading left / right, s = march in place, w = walk on."""
    if not MODELS[a.model].get("turns") or key not in ("a", "d", "s", "w"):
        return False
    if key in ("a", "d"):
        if time.time() - state["t"] >= TURN_KEY_GAP_S:
            state["head"] = (state["head"] + (TURN_KEY_DEG if key == "a" else -TURN_KEY_DEG) + 180.0) % 360.0 - 180.0
            b.send(f"HEAD {state['head']:.0f}")
        state["t"] = time.time()
    else:
        b.send(f"SET {a.vx if key == 'w' else 0} {a.freq}")
    return True



def stage_run(port: str, a) -> Path:
    if a.mode == "play":
        gait_s = 202 / 50.0 / a.rate * a.loops
        desc = f"PLAY {a.rate} x{a.loops}: gait {gait_s:.1f} s, about {gait_s + 3:.1f} s with the ramps"
    else:
        span = f"until a key (max {MAX_CONTINUOUS_S:.0f} s)" if a.seconds == 0 else f"for {a.seconds} s"
        desc = f"WALK vx={a.vx} m/s freq={a.freq} Hz clearance={a.clearance} m {span}, voltage stop {a.vstop or 6.5} V"
        if a.zero_heading_error:
            desc += ", heading_error=0"
    floor = a.place == "floor"
    if floor:
        desc += ", ON THE FLOOR (hand catching)"
    print(f"\n=== Stage 3: {a.model} {desc} ===")
    if a.vstop is not None and a.vstop < 6.5:
        setup = "floor with a safety tether" if floor else "hanging free"
        print(f"[run] Voltage stop set to {a.vstop} V for this test ({setup})")
    if not a.yes:
        q = ("Floor test: hold the robot in the air for INIT (legs move to the stance), then you put it down. "
             "Type yes to start: " if floor else
             "Robot hanging free (feet and tail touch nothing) and held by someone? Type yes to start: ")
        ans = input(q)
        if ans.strip().lower() != "yes":
            sys.exit("[run] cancelled")
    pad = Gamepad(a.vx, a.freq) if a.gamepad else None
    if pad and pad.index is None:
        sys.exit("[run] FAIL no gamepad found: pair it with this computer first, then test it with gamepad.py")
    out = DEPLOY_OUT / "sessions" / datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    log = (out / "console.log").open("w", encoding="utf-8", buffering=1)
    (out / "test.txt").write_text(f"hanging_test {a.mode} place={a.place} model={a.model} build={a.build} {desc}\n",
                                  encoding="utf-8")
    fcsv = (out / "servo_telemetry.csv").open("w", encoding="utf-8", newline="")
    w = csv.writer(fcsv)
    w.writerow(SERVO_HEADER)
    b = Board(port, log)
    print(f"[run] session {out}")
    result = "no result"
    try:
        init_to_stand(b, [f"VSTOP {a.vstop}"] if a.vstop else [])
        if a.mode == "play":
            b.send("TELEM 1")  # PLAY prints one PLT line per tick while telemetry is on
            list(b.lines(0.3))
            b.send(f"PLAY {a.rate} {a.loops}")
            for line in b.lines(202 / 50.0 / a.rate * a.loops + 13.0):
                if line.startswith("PLT "):
                    p = line.split()
                    w.writerow([p[1], "PLAY"] + p[3:] + [""] * len(RAW_TARGET_FIELDS))
                elif line.startswith("PL "):
                    p = line.split()
                    print(f"\r[run] t={int(p[1]) / 1000:5.1f} s  frame={p[2]:>3}  v_min={p[3]} V  "
                          f"max_err={p[4]} deg ({p[5]})   ", end="", flush=True)
                elif not line.startswith("T "):
                    print("\n" + line)
                if line.startswith(("PLAY done", "ERROR")):
                    result = line
                    break
        else:
            b.send("TELEM 1")
            list(b.lines(0.3))
            where = ("Put the robot on the floor, let go, keep your hands close." if floor
                     else "Keep the feet and tail hanging free.")
            k = hold_until_key(b, w, f"[run] STAND (fixed stance). {where} Press Enter to WALK after a 3 s countdown, "
                                     "Esc / x / q to cancel. During the walk: Space / Enter = back to STAND (torque on), "
                                     "Esc / x = torque OFF at once.", accepted=ENTER_KEYS + TORQUE_OFF_KEYS + ("q",))
            if k not in ENTER_KEYS:
                raise RuntimeError(f"cancelled before WALK (key={k!r})")
            cancel_key = countdown(b, w)
            if cancel_key is not None:
                raise RuntimeError(f"cancelled during the countdown (key={cancel_key!r})")
            walk_cmd = f"WALK {0 if pad else a.vx} {a.freq}"  # gamepad: march in place until the stick is pushed
            if a.clearance:
                walk_cmd += f" {a.clearance}"
            if a.zero_heading_error:
                walk_cmd += " ZERO_HEADING"
            b.send(walk_cmd)
            t_walk = time.time()
            faulted = False
            key_stop = False
            torque_off = False
            steering = {"head": 0.0, "t": 0.0}
            if MODELS[a.model].get("turns"):
                if pad:
                    print("[run] gamepad: left stick = direction and walk, released = march in place, any pad button = STAND")
                else:
                    print("[run] steering: a / d = 30 deg left / right, s = march in place, w = walk on; any other key stops")
            for line in b.lines(MAX_CONTINUOUS_S if a.seconds == 0 else a.seconds):
                k = key_pressed()
                if pad and time.time() - t_walk > 1.0:  # the first second is the start of the gait
                    cmds, stop = pad.poll(time.time())
                    for c in cmds:
                        b.send(c)
                    if stop:
                        print(f"\n[run] {stop}: back to STAND")
                        key_stop = True
                        break
                if k and (pad or not steer(b, k.lower(), a, steering)):
                    key_stop = True
                    if k.lower() in TORQUE_OFF_KEYS:
                        b.send("STOP")  # torque off now; the finally block sends STOP again
                        torque_off = True
                    break
                if line.startswith("T "):
                    row = t_to_servo_row(line)
                    if row is None:
                        raise RuntimeError("telemetry without per-servo voltage: firmware older than 0.2")
                    w.writerow(row)
                    vmin = min(int(row[4 + 6 * k]) for k in range(len(JOINTS))) / 10
                    print(f"\r[run] t={time.time() - t_walk:4.1f} s  v_min={vmin:.1f} V   ", end="", flush=True)
                    if row[1] == STATE_FAULT:
                        faulted = True
                else:
                    print("\n" + line)
                    if line.startswith("ERROR"):
                        raise RuntimeError(line)
                if faulted:
                    break
            if faulted:
                result = f"FAULT after {time.time() - t_walk:.2f} s (see console.log)"
            elif torque_off:
                result = f"WALK stopped by Esc after {time.time() - t_walk:.1f} s: torque OFF"
                for line in b.lines(0.5):
                    if line.startswith("T "):
                        row = t_to_servo_row(line)
                        if row:
                            w.writerow(row)
            else:
                walked = time.time() - t_walk
                b.send("STAND")
                for line in b.lines(1.5):
                    if line.startswith("T "):
                        row = t_to_servo_row(line)
                        if row:
                            w.writerow(row)
                result = (f"WALK stopped by key after {walked:.1f} s, STAND" if key_stop
                          else f"WALK {walked:.1f} s done (time limit), STAND")
                if floor:
                    hold_until_key(b, w, "\n[run] STAND. Hold the robot, then press any key: torque goes OFF (legs go limp).")
    except KeyboardInterrupt:
        result = "interrupted (Ctrl-C)"
    except RuntimeError as e:
        result = f"stopped: {e}"
    finally:
        try:
            b.send("STOP")
            list(b.lines(0.5))
            if a.vstop is not None:
                replies = b.ask("VSTOP 6.5", "ACK VSTOP 6.50", 2.0)
                if not any(line.startswith("ACK VSTOP 6.50") for line in replies):
                    raise RuntimeError("Could not verify restoration of the 6.5 V voltage stop. Restart the board.")
                print("[run] Voltage stop restored to 6.5 V")
        finally:
            b.close()
            fcsv.close()
            log.write(f"{time.time():.3f} ## RESULT {result}\n")
            log.close()
    print(f"\n[run] {result}")
    print("[run] STOP sent: torque off")
    print(f"[run] mirror replay: deploy\\viewer\\serve.py --version {MODELS[a.model]['robot']}, pick session {out.name}")
    return out


def stage_report(session: Path) -> None:
    print(f"\n=== Stage 4: report {session} ===")
    path = session / "servo_telemetry.csv"
    with path.open(encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r.get("t_ms")]
    if not rows:
        sys.exit(f"[report] no telemetry rows in {path}")
    test = (session / "test.txt").read_text(encoding="utf-8").strip() if (session / "test.txt").exists() else ""
    result = next((l.split("## RESULT ", 1)[1] for l in (session / "console.log").read_text(encoding="utf-8")
                   .splitlines() if "## RESULT " in l), "no result line")
    dur = (int(rows[-1]["t_ms"]) - int(rows[0]["t_ms"])) / 1000
    k = CURRENT_MA_PER_RAW / 1000
    target_rows = [r for r in rows if r["state"] in TARGET_STATES]

    def col(j: str, f: str) -> list[float]:
        return [float(r[f"{f}_{j}"]) for r in rows]

    def mean(xs: list[float]) -> float:
        return sum(xs) / len(xs)

    lines = [f"# Hanging test {session.name}", "", f"- {test}", f"- result: {result}",
             f"- samples: {len(rows)} over {dur:.1f} s",
             f"- tracking error uses {len(target_rows)} samples with active targets; voltage and current include all samples",
             f"- A* = current_raw x {CURRENT_MA_PER_RAW} mA (HLS factor, **not verified** for HD-1910)", "",
             "| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw "
             "| I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    tot = [0.0] * len(rows)
    vmin_tick = [99.0] * len(rows)
    for j in JOINTS:
        err = [abs(float(r[f"q_{j}"]) - float(r[f"target_{j}"])) * 57.2958 for r in target_rows]
        max_err, mean_err = (f"{max(err):.2f}", f"{mean(err):.2f}") if err else ("—", "—")
        delta = [abs(float(r[f"raw_target_{j}"]) - float(r[f"target_{j}"])) * 57.2958 for r in target_rows
                 if r.get(f"raw_target_{j}") not in (None, "", "nan")]
        max_delta = f"{max(delta):.2f}" if delta else "—"
        v = [x * 0.1 for x in col(j, "volt_raw")]
        cur = [abs(x) for x in col(j, "current_raw")]
        load = [abs(x) for x in col(j, "load_raw")]
        for i, c in enumerate(cur):
            tot[i] += c
            vmin_tick[i] = min(vmin_tick[i], v[i])
        lines.append(f"| {j} | {max_err} | {mean_err} | {min(v):.1f} | {mean(v):.2f} "
                     f"| {max(col(j, 'temp')):.0f} | {mean(cur):.0f} | {max(cur):.0f} | {mean(cur) * k:.2f} "
                     f"| {max(cur) * k:.2f} | {mean(load):.0f} | {max(load):.0f} | {max_delta} |")
    lines += ["", "| whole robot | value |", "|---|---|",
              f"| bus voltage min / mean (lowest servo each tick) | {min(vmin_tick):.1f} / {mean(vmin_tick):.2f} V |",
              f"| summed current mean / peak (raw) | {mean(tot):.0f} / {max(tot):.0f} |",
              f"| summed current mean / peak (A*, unverified) | {mean(tot) * k:.2f} / {max(tot) * k:.2f} A |"]
    text = "\n".join(lines) + "\n"
    (session / "report.md").write_text(text, encoding="utf-8")
    print(text)
    print(f"[report] saved {session / 'report.md'}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["all", "check", "flash", "run", "report", "keys"])
    ap.add_argument("--mode", choices=["play", "walk"], default="play")
    ap.add_argument("--model", choices=sorted(MODELS), default="v2ft", type=lambda m: ALIASES.get(m, m),
                    help="released: straight-v1 (= g2r), steer-v1 (= g2t8), steer-v2 (= g2u18); the others are older test versions")
    ap.add_argument("--build", help="override the model's firmware_build/<name>")
    ap.add_argument("--port")
    ap.add_argument("--rate", type=float, default=0.5, help="play: 0.05-1.0")
    ap.add_argument("--loops", type=int, default=1, choices=range(1, 6), help="play: gait repetitions")
    ap.add_argument("--vx", type=float, help="walk: m/s (default 0.05; v3 0.045)")
    ap.add_argument("--freq", type=float, help="walk: Hz (default v2ft 1.6, v2slow 1.0, v3 1.0)")
    ap.add_argument("--place", choices=["hang", "floor"], default="hang",
                    help="walk: hang = hanging free (default); floor = on the floor with someone catching by hand: STAND "
                         "until Enter, any key stops the walk, torque stays on until a key after the walk")
    ap.add_argument("--tethered-floor", action="store_true", help="allow a lower voltage stop for a tethered floor walk")
    ap.add_argument("--seconds", type=float, default=6.0, help=f"walk: 1-30 s, or 0 = until a key (max {MAX_CONTINUOUS_S:.0f} s)")
    # Swing-apex command. Default 0 = plain "WALK vx freq" (user 2026-12-14: real-robot tests must not rely on it; the next
    # model learns its foot lift without the command). The current students were trained with 0.01-0.035 m; simulated
    # v2slow at 0.05 m/s, 1.0 Hz: soles touch in 18% of walking frames with 0, 0% with 0.035 (deploy/viewer/README.md).
    ap.add_argument("--clearance", type=float, default=0.0, help="walk: swing apex command 0-0.035 m (default 0: not sent)")
    ap.add_argument("--vstop", type=float, help="voltage stop 5.5-7.0 V (firmware default 6.5 V)")
    ap.add_argument("--gamepad", action="store_true", help="walk: steer with a gamepad connected to this computer (gamepad.py)")
    ap.add_argument("--zero-heading-error", action="store_true", help="feed zero heading error to the policy for this WALK")
    ap.add_argument("--session", type=Path, help="report: session folder (default newest)")
    ap.add_argument("--yes", action="store_true", help="skip the 'robot is hanging' question")
    a = ap.parse_args()
    global DEPLOY_OUT
    DEPLOY_OUT = ROOT / "outputs" / f"robot_v{MODELS[a.model]['robot']}" / "deploy"
    profile = MODELS[a.model]
    a.freq = profile["freq"] if a.freq is None else a.freq
    a.vx = profile["vx"] if a.vx is None else a.vx
    if "vx_range" in profile and a.stage in ("all", "run"):
        if a.mode != "walk":
            ap.error(f"{a.model} has no playback data; use --mode walk")
        vx_min, vx_max = profile["vx_range"]
        freq_min, freq_max = profile["freq_range"]
        if not (vx_min <= a.vx <= vx_max and freq_min <= a.freq <= freq_max and a.clearance == 0):
            ap.error(f"{a.model} WALK requires {vx_min}–{vx_max} m/s, {freq_min}–{freq_max} Hz and no clearance override")
    if a.place == "floor" and a.mode != "walk":
        ap.error("--place floor needs --mode walk")
    if a.zero_heading_error and a.mode != "walk":
        ap.error("--zero-heading-error needs --mode walk")
    if a.gamepad and (a.mode != "walk" or not profile.get("turns") or a.zero_heading_error):
        ap.error("--gamepad needs --mode walk, a model that can turn (steer-v1, steer-v2, g2t2, g2t4) and normal heading correction")
    if a.tethered_floor and a.place != "floor":
        ap.error("--tethered-floor needs --place floor")
    if not 0.05 <= a.rate <= 1.0 or not (1 <= a.seconds <= 30 or a.seconds == 0) or (a.vstop is not None and not 5.5 <= a.vstop <= 7.0):
        ap.error("ranges: --rate 0.05-1.0, --seconds 1-30 or 0, --vstop 5.5-7.0")
    if a.place == "floor" and a.vstop is not None and a.vstop < 6.5 and not a.tethered_floor:
        ap.error("--vstop below 6.5 V on the floor needs --tethered-floor")

    if a.stage == "report":
        s = a.session or max((p.parent for p in (DEPLOY_OUT / "sessions").glob("*/servo_telemetry.csv")),
                             key=lambda p: p.name)
        stage_report(s)
        return
    if a.stage == "keys":
        if a.seconds == 0:
            ap.error("keys requires --seconds between 1 and 30")
        watch_keys(a.port or find_port(), a.seconds)
        return
    a.build = a.build or model_build(a.model)
    if a.build is None:
        sys.exit(f"[check] no firmware build for {a.model}; use v3_test.cmd to build it")
    port = a.port or find_port()
    if a.stage == "flash":
        stage_flash(port, a.build)
        stage_check(port, a.build)
        return
    info = stage_check(port, a.build)
    if a.stage == "check":
        return
    if not info["build_ok"]:
        if a.stage != "all":
            sys.exit("[run] firmware is not the expected build: run the flash stage first (or `all`)")
        stage_flash(port, a.build)
        port = a.port or find_port()
        info = stage_check(port, a.build)
        if not info["build_ok"]:
            sys.exit("[flash] FAIL board still reports another build")
    if not info["servos_ok"]:
        sys.exit("[run] not started: servos missing (stage 1)")
    session = stage_run(port, a)
    with (session / "servo_telemetry.csv").open(encoding="utf-8") as f:
        has_rows = sum(1 for _ in f) > 1
    if has_rows:
        stage_report(session)


if __name__ == "__main__":
    main()
