"""Level calibration of the external MPU6050 of robot v3: find how far the IMU is tilted on the robot and correct the header that
the firmware is built with (robot_v3_mpu6050.h). Never switches the torque on.

    .venv_fw/Scripts/python.exe deploy/calibration/imu_level.py              # real robot over USB (menu item i of v3_test.cmd)
    .venv_fw/Scripts/python.exe deploy/calibration/imu_level.py --practice   # invented robot, no hardware, changes no project file
    .venv_fw/Scripts/python.exe deploy/calibration/imu_level.py --selftest

The body tilt itself is measured with a phone level on the top plate, so a robot that really leans is not "corrected" away. The
new matrix is R * (matrix the board was built with), R = the smallest rotation from the measured to the true gravity direction
(a turn of the IMU about the vertical axis cannot be seen this way). The board keeps its old matrix until it is flashed again;
robot_v3_mpu6050_history.json records every change, so a second run before flashing does not correct twice."""
from __future__ import annotations

import argparse
import json
import math
import random
import re
import shutil
import statistics
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
HEADER, HISTORY = "robot_v3_mpu6050.h", "robot_v3_mpu6050_history.json"
SMALL_DEG, LARGE_DEG = 0.5, 15.0  # below: leave it; above: the IMU is loose or mounted differently
STEADY_DEG = 0.3
IDENTICAL = 10  # exit code: nothing changed

Mat = list[list[float]]


def matmul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def apply(m: Mat, v: list[float]) -> list[float]:
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def transpose(m: Mat) -> Mat:
    return [list(r) for r in zip(*m)]


def gravity(lean: float, roll: float) -> list[float]:
    """Gravity direction in the body frame (+X forward, +Y left, +Z up); lean + = nose down, roll + = right side down [deg]."""
    p, r = math.radians(lean), math.radians(roll)
    return [math.sin(p), -math.cos(p) * math.sin(r), -math.cos(p) * math.cos(r)]


def angles(g: list[float]) -> tuple[float, float]:
    n = math.sqrt(sum(x * x for x in g))
    return math.degrees(math.asin(max(-1.0, min(1.0, g[0] / n)))), math.degrees(math.atan2(-g[1], -g[2]))


def rotation_between(a: list[float], b: list[float]) -> Mat:
    """Smallest rotation R with R a = b (both normalised here)."""
    na, nb = (math.sqrt(sum(x * x for x in v)) for v in (a, b))
    a, b = [x / na for x in a], [x / nb for x in b]
    v = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    c = sum(x * y for x, y in zip(a, b))
    if c < 0.0:
        raise ValueError("more than 90 deg apart")
    k = [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
    k2 = matmul(k, k)
    return [[(i == j) + k[i][j] + k2[i][j] / (1.0 + c) for j in range(3)] for i in range(3)]


def tilt_between(a: list[float], b: list[float]) -> float:
    na, nb = (math.sqrt(sum(x * x for x in v)) for v in (a, b))
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b)) / na / nb))))


# ---------------------------------------------------------------- header and history

def read_header(path: Path) -> Mat:
    body = re.search(r"MPU6050_SENSOR_TO_BODY\[3\]\[3\]\s*=\s*\{(.*?)\};", path.read_text(encoding="utf-8"), re.S)
    x = [float(v) for v in re.findall(r"(-?\d+\.\d+)f", body.group(1))] if body else []
    if len(x) != 9:
        sys.exit(f"讀不懂校正檔 {path}")
    return [x[0:3], x[3:6], x[6:9]]


def write_header(path: Path, m: Mat, note: str) -> None:
    rows = "\n".join("    {" + ", ".join(f"{v: .6f}f" for v in r) + "}," for r in m)
    path.write_text(f"#pragma once\n\n/* Robot v3, external MPU6050. {note}\n"
                    " * Written by deploy/calibration/imu_level.py; earlier values are in robot_v3_mpu6050_history.json.\n"
                    " * Body axes: +X forward, +Y left, +Z up. Applies to gyro and accelerometer. */\n"
                    f"static const float MPU6050_SENSOR_TO_BODY[3][3] = {{\n{rows}\n}};\n", encoding="utf-8", newline="\n")


def read_history(folder: Path) -> list[dict]:
    p = folder / HISTORY
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else []


def board_matrix(folder: Path, build: str) -> tuple[Mat, bool]:
    """(matrix compiled into the board's firmware, calibration already changed since that build). Builds and calibrations are both
    named by local time, YYYYMMDD_HHMMSS."""
    later = [e for e in read_history(folder) if e["time"] > build]
    return (later[0]["before"], True) if later else (read_header(folder / HEADER), False)


# ---------------------------------------------------------------- boards

class PracticeBoard:
    """Answers like the firmware (STATUS, TELEM) for an invented robot; lean / roll = true body tilt, mount = true IMU tilt."""

    def __init__(self, folder: Path, build: str, body: tuple[float, float], mount: tuple[float, float], shake: float = 0.0,
                 realtime: bool = True, seed: int | None = None) -> None:
        self.nominal = read_header(folder / HEADER)
        self.compiled = board_matrix(folder, build)[0]
        self.build, self.body, self.shake, self.realtime = build, body, shake, realtime
        # the true sensor-to-body matrix differs from the first header by the mounting tilt
        self.true = matmul(rotation_between(gravity(*mount), gravity(0.0, 0.0)), self.nominal)
        self.rng, self.k, self.telemetry, self.settle_after = random.Random(seed), 0, False, None

    def reflash(self, folder: Path, build: str) -> None:
        self.compiled, self.build = read_header(folder / HEADER), build

    def seen(self, lean: float, roll: float) -> list[float]:
        return apply(self.compiled, apply(transpose(self.true), gravity(lean, roll)))

    def send(self, cmd: str) -> None:
        if cmd.startswith("TELEM"):
            self.telemetry = cmd.endswith("1")

    def ask(self, cmd: str, until: str, seconds: float = 5.0) -> list[str]:
        g = self.seen(*self.body)
        return ["STATUS BIPED_V2_RUNTIME 0.2 state=STAND fault=NONE joint=-1 torque=1 calib_verified=1 imu=1 imu_chip=MPU6050",
                f"MODEL practice vx=0..0.100 build={self.build} playback=0", "IMU gravity={:.3f} {:.3f} {:.3f} heading_deg=0.0".format(*g)]

    def lines(self, seconds: float):
        for _ in range(int(seconds * 50)):
            if self.realtime:
                time.sleep(0.02)
            self.k += 1
            s = 0.0 if self.settle_after is not None and self.k > self.settle_after else self.shake * math.sin(0.25 * self.k)
            g = [x + self.rng.gauss(0.0, 0.0015) for x in self.seen(self.body[0] + s, self.body[1] + 0.6 * s)]
            if self.telemetry:
                yield f"T {self.k * 20} 2 8000 6300 2 0.0010 0.0010 0.0010 " + " ".join(f"{x:.4f}" for x in g) + " 0.0000 0.000"

    def close(self) -> None:
        pass


# ---------------------------------------------------------------- measurement

def board_info(b) -> dict:
    text = "\n".join(b.ask("STATUS", "IMU"))
    get = lambda k: (re.search(rf"\b{k}=(\S+)", text) or [None, None])[1]  # noqa: E731
    return {"state": get("state"), "chip": get("imu_chip"), "imu": get("imu"), "build": get("build")}


def measure(b, seconds: float = 6.0) -> tuple[list[float], str | None]:
    """(mean gravity direction, reason why it cannot be used or None)"""
    b.send("TELEM 1")
    rows, states = [], set()
    try:
        for line in b.lines(seconds + 1.0):
            f = line.split()
            if f[:1] == ["T"] and len(f) >= 12:
                try:
                    rows.append([float(x) for x in f[9:12]])
                    states.add(int(f[2]))
                except ValueError:
                    pass  # a line cut in transit
    finally:
        b.send("TELEM 0")
    rows = rows[50:]  # the first second
    if len(rows) < 100:
        return [0.0, 0.0, -1.0], "板子沒有送出足夠的 IMU 資料，請檢查 USB 線後再試。"
    mean = [statistics.fmean(c) for c in zip(*rows)]
    if states & {1, 3}:
        return mean, "機器人正在動，請先讓他停在站姿。"
    half = len(rows) // 2
    drift = tilt_between([statistics.fmean(c) for c in zip(*rows[:half])], [statistics.fmean(c) for c in zip(*rows[half:])])
    spread = max(statistics.pstdev(a) for a in zip(*(angles(r) for r in rows)))
    if spread > STEADY_DEG or drift > STEADY_DEG:
        return mean, f"量測時機身在晃（晃動 {spread:.1f}°、漂移 {drift:.1f}°），請扶穩或等他靜止再量一次。"
    return mean, None


def words(lean: float, roll: float) -> str:
    a = "左右水平" if abs(roll) < 0.05 else f"{'右' if roll > 0 else '左'}邊低 {abs(roll):.1f}°"
    return a + "、" + ("前後水平" if abs(lean) < 0.05 else f"{'前' if lean > 0 else '後'}傾 {abs(lean):.1f}°")


def correct(folder: Path, build: str, measured: list[float], body: tuple[float, float]) -> tuple[str, float, Mat, Mat]:
    """('ok' | 'small' | 'large', IMU tilt [deg], matrix the board uses, corrected matrix)"""
    base, _ = board_matrix(folder, build)
    true = gravity(*body)
    tilt = tilt_between(measured, true)
    if tilt > LARGE_DEG:
        return "large", tilt, base, base
    return ("small" if tilt < SMALL_DEG else "ok"), tilt, base, matmul(rotation_between(measured, true), base)


def save(folder: Path, build: str, before: Mat, after: Mat, measured: list[float], body: tuple[float, float], stamp: str | None = None) -> None:
    stamp = stamp or datetime.now().strftime("%Y%m%d_%H%M%S")
    lean, roll = angles(measured)
    history = read_history(folder)
    history.append({"time": stamp, "board_build": build, "imu_read_lean_roll_deg": [round(lean, 2), round(roll, 2)],
                    "phone_lean_roll_deg": list(body), "before": before, "after": [[round(v, 6) for v in r] for r in after]})
    (folder / HISTORY).write_text(json.dumps(history, indent=1) + "\n", encoding="utf-8", newline="\n")
    write_header(folder / HEADER, after, f"Level calibration {stamp} (board build {build}).")


# ---------------------------------------------------------------- dialogue

class Quit(Exception):
    pass


def ask(prompt: str) -> str:
    try:
        x = input(prompt).strip().lower()
    except EOFError:
        raise Quit from None
    if x == "q":
        raise Quit
    return x


def ask_side(question: str, plus: str, minus: str, plus_name: str, minus_name: str) -> float:
    """0 or a signed angle; the side is asked in words so no sign convention has to be known."""
    while True:
        side = ask(f"{question}（Enter＝水平，{plus}＝{plus_name}，{minus}＝{minus_name}，q＝離開） ")
        if side == "":
            return 0.0
        if side in (plus, minus):
            break
        print(f"請按 Enter、{plus} 或 {minus}。")
    while True:
        try:
            deg = abs(float(ask("  低幾度？ ")))
        except ValueError:
            deg = 99.0
        if deg <= 10.0:
            return deg if side == plus else -deg
        print("請輸入 0 到 10 的數字。超過 10° 請先把機器人放平。")


def session(b, folder: Path, phone: tuple[float, float] | None, check_only: bool) -> int:
    """phone: what the pretended phone shows (lean, roll), practice only"""
    info = board_info(b)
    if not info["build"]:
        print("板子沒有回應，或韌體太舊。請先用選單第 1 項檢查。")
        return 1
    if info["chip"] != "MPU6050" or info["imu"] != "1":
        print(f"板子目前沒有在用外接的 MPU6050（回報 {info['chip']}、imu={info['imu']}），這支程式無法校正。")
        return 1
    if info["state"] in ("WALK", "INIT"):
        print("機器人正在動。請先讓他回站姿（板鍵短按一下，或手把 B），再重新執行。")
        return 1
    print(f"已連上板子，韌體 {info['build']}，狀態 {info['state']}。")
    if board_matrix(folder, info["build"])[1]:
        print("注意：上次校正後還沒燒錄新韌體，板子用的仍是舊校正。這次會從舊校正重新算，不會修正兩次。")
    print("\n【步驟 1／4】鎖緊 IMU，讓機器人站好")
    print("  檢查 IMU 有沒有鬆動。板鍵短按一下（或手把按 A）進站姿，雙腳踩平不動。這支程式不會開關扭矩。")
    if phone:
        print("  （練習：這一步不用做）")
    ask("  好了按 Enter（隨時可輸入 q 離開） ")
    print("\n【步驟 2／4】用手機量機身歪幾度")
    print("  打開手機水平儀，平放在機器人頂部平台。")
    while True:
        if phone:
            keys = [(("右", "r"), ("左", "l")), (("前", "f"), ("後", "b"))]
            typed = [f"{'左右' if n == 0 else '前後'}輸入 {k[v < 0][1]}，再輸入 {abs(v):g}" if v else f"{'左右' if n == 0 else '前後'}直接按 Enter"
                     for n, (k, v) in enumerate(zip(keys, (phone[1], phone[0])))]
            print(f"  （練習：假裝手機顯示「{words(*phone)}」。{'；'.join(typed)}）")
        roll = ask_side("  左右方向，哪邊比較低？", "r", "l", "右邊低", "左邊低")
        lean = ask_side("  前後方向，哪邊比較低？", "f", "b", "前面低", "後面低")
        if phone is None or max(abs(lean - phone[0]), abs(roll - phone[1])) < 0.05:
            break
        print("  和手機顯示的不一樣，再輸入一次。")
    print("\n【步驟 3／4】量 IMU")
    while True:
        ask("  拿開手機，讓機器人不動，按 Enter 開始量 7 秒。 ")
        print("  量測中…", flush=True)
        measured, problem = measure(b)
        if problem is None:
            break
        print(f"  {problem}")
    status, tilt, before, after = correct(folder, info["build"], measured, (lean, roll))
    seen = angles(measured)
    print(f"  手機量到　{words(lean, roll)}\n  IMU 讀到 　{words(*seen)}\n  IMU 歪了　 {tilt:.1f}°")
    if status == "large":
        print(f"\n超過 {LARGE_DEG:.0f}°，不像安裝誤差。可能是 IMU 鬆脫、裝反，或手機方向看反了。沒有修改校正檔。")
        return 1
    if status == "small":
        print(f"\n小於 {SMALL_DEG}°，不需要校正。沒有修改校正檔。")
        return IDENTICAL
    if check_only:
        print("\n只檢查，沒有修改校正檔。")
        return IDENTICAL
    print("\n【步驟 4／4】寫入新校正")
    if ask("  要寫入新的校正檔嗎？(y/n) ") != "y":
        print("沒有修改校正檔。")
        return IDENTICAL
    save(folder, info["build"], before, after, measured, (lean, roll))
    print(f"  已寫入{'練習用的' if phone else ''}校正檔。")
    return 0


def practice(case: str) -> int:
    """case: normal | shake (moves during the first measurement) | loose (IMU tilted too far)"""
    print("=== IMU 水平校正（練習：假的機器人，不會改到專案檔案）===")
    rng = random.Random()
    mount = (20.0, 12.0) if case == "loose" else (rng.uniform(-4, 4), rng.choice((-1, 1)) * rng.uniform(4, 8))
    body = (0.0, rng.choice((-1, 1)) * float(rng.randint(1, 3)))
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        shutil.copy(HERE / HEADER, folder / HEADER)
        b = PracticeBoard(folder, "20260101_000000", body, mount, 2.0 if case == "shake" else 0.0)
        if case == "shake":
            b.settle_after = 350  # one measurement
        if session(b, folder, body, False) != 0:
            return 0
        print("\n實機到這裡會接著編譯和燒錄。練習就當作已經燒好了，再量一次：\n  量測中…", flush=True)
        b.reflash(folder, "20991231_000000")
        after, _ = measure(b)
        print(f"  手機量到　{words(*body)}\n  IMU 讀到 　{words(*angles(after))}\n  剩下誤差　 {tilt_between(after, gravity(*body)):.1f}°")
    print("\n練習完成。實機打開 v3_test.cmd 按 i，步驟一樣。")
    return 0


def selftest() -> int:
    failed = 0

    def check(name: str, ok: bool, detail: str = "") -> None:
        nonlocal failed
        failed += not ok
        print(("PASS  " if ok else "FAIL  ") + name + (f"  {detail}" if detail else ""))

    check("angle convention", all(abs(x - y) < 1e-9 for x, y in zip(angles(gravity(3.0, 7.0)), (3.0, 7.0))))
    worst = body_error = 0.0
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        for i, (mount, body) in enumerate([((4, 7.5), (0, 0)), ((-4, -8), (3, -2)), ((0, 6), (0, 0)), ((3, 0), (-2, 1.5))]):
            shutil.copy(HERE / HEADER, folder / HEADER)
            (folder / HISTORY).unlink(missing_ok=True)
            b = PracticeBoard(folder, "20260101_000000", body, mount, realtime=False, seed=i)
            g, problem = measure(b)
            status, _, before, after = correct(folder, b.build, g, body)
            assert problem is None and status == "ok", (problem, status)
            save(folder, b.build, before, after, g, body, "20260102_000000")
            # again before flashing: the board still reads the same, the result must not change (no double correction)
            again = correct(folder, b.build, measure(b)[0], body)[3]
            worst = max(worst, max(abs(x - y) for r, s in zip(after, again) for x, y in zip(r, s)))
            b.reflash(folder, "20260103_000000")
            for pose in ((0, 0), (10, 0), (0, -10), (-6, 8)):  # also right when the robot leans while walking
                body_error = max(body_error, tilt_between(b.seen(*pose), gravity(*pose)))
            check(f"after flashing nothing is left, IMU tilt {mount}, body {body}", correct(folder, b.build, measure(b)[0], body)[0] == "small")
            m = read_header(folder / HEADER)
            unit = matmul(m, transpose(m))
            check("  still a rotation", max(abs(unit[r][c] - (r == c)) for r in range(3) for c in range(3)) < 1e-5)
        check("second run before flashing gives the same matrix", worst < 1e-3, f"{worst:.5f}")
        check("error in other poses below 0.5 deg", body_error < 0.5, f"{body_error:.2f}")
        shutil.copy(HERE / HEADER, folder / HEADER)
        (folder / HISTORY).unlink(missing_ok=True)
        check("shaking robot refused", measure(PracticeBoard(folder, "2026", (0, 0), (0, 6), 2.0, False, 1))[1] is not None)
        check("large tilt refused", correct(folder, "2026", PracticeBoard(folder, "2026", (0, 0), (20, 12), 0.0, False).seen(0, 0), (0, 0))[0] == "large")
        check("leaning body with a straight IMU is not corrected", correct(folder, "2026", gravity(3.0, 7.0), (3.0, 7.0))[0] == "small")
    print("ALL PASSED" if not failed else f"{failed} FAILED")
    return int(failed > 0)


def main() -> int:
    for s in (sys.stdout, sys.stdin):
        s.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--practice", nargs="?", const="normal", choices=("normal", "shake", "loose"))
    ap.add_argument("--check", action="store_true", help="measure only, change nothing")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    try:
        if a.practice:
            return practice(a.practice)
        sys.path.insert(0, str(HERE.parent / "field_tests"))
        from hanging_test import Board, find_port

        print("=== IMU 水平校正 ===")
        b = Board(a.port or find_port())
        try:
            return session(b, HERE, None, a.check)
        finally:
            b.close()
    except (Quit, KeyboardInterrupt):
        print("\n已離開，沒有修改校正檔。")
        return IDENTICAL


if __name__ == "__main__":
    sys.exit(main())
