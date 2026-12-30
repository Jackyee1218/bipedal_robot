"""Interactive check and walking tests for robot v3, launched by v3_test.cmd."""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

from gamepad import find_pad
from hanging_test import MODELS, RELEASED, model_build

ROOT = Path(__file__).resolve().parents[2]
HT = str(ROOT / "deploy" / "field_tests" / "hanging_test.py")
ENV = {**os.environ, "CUSTOM_BIPED_VERSION": "3", "PYTHONIOENCODING": "utf-8"}
OLD_MODELS = ("g2t4", "g2t2", "g2c", "v3r5")  # only with "v3_test.cmd --old"
MODEL_CHOICES = (*RELEASED, *(OLD_MODELS if "--old" in sys.argv[1:] else ()))
STATUS = {"untested": "只在模擬中測過，還沒上實機，請先懸空測試；可轉向，支援藍牙",
          "frozen": "已凍結，實機驗證可直走，不會轉向，不支援藍牙", "experimental": "測試中，實機未通過：前進會抖；可轉向，支援 Xbox 藍牙"}
DEFAULT_SECONDS = 1

MENU = """
================ robot v3 實機測試 ================
 模型 {model}（{status}）
 韌體 {build}
 1  檢查板子、IMU 和 10 顆馬達（扭矩關閉）
 2  懸空走路
 3  地上走路
 k  讀取 KEY1／KEY2（扭矩關閉）
 g  測試手把（不會動到機器人）
 i  IMU 水平校正（不會開關扭矩）
 p  練習 IMU 校正（不用接機器人）
 m  切換模型（straight-v1 直走／steer-v1、steer-v2 轉向與藍牙）
 b  設定板上按鍵（steer-v1、steer-v2 另有 Xbox 藍牙），編譯並選擇是否燒錄（需要工具鏈）
 q  離開
"""


def ask_setting(label: str, default: float, limits: tuple[float, float]) -> float | None:
    low, high = limits
    while True:
        value = input(f"{label}（{low:g}–{high:g}，Enter 用 {default:g}，q 取消） ").strip().lower()
        if value == "q":
            return None
        if not value:
            return default
        try:
            number = float(value)
        except ValueError:
            print("請輸入數字。")
            continue
        if low <= number <= high:
            return number
        print(f"請輸入 {low:g} 到 {high:g} 之間的數字。")


def build_model(model: str) -> str | None:
    if "export" not in MODELS[model]:
        print(f"{model} 使用已編譯好的韌體，不需要編譯。")
        return
    profile = MODELS[model]
    export = Path("outputs/robot_v3/deploy") / profile["export"]
    if not (ROOT / export / "policy_int8.h").is_file():
        print(f"找不到 {model} 匯出，請先同步 robot-v3 分支。")
        return
    git_bash = Path(os.environ.get("ProgramFiles", "C:/Program Files")) / "Git/bin/bash.exe"
    bash = str(git_bash) if git_bash.is_file() else shutil.which("bash")
    if not bash:
        print("找不到 Bash，請參考 deploy/firmware/README.md 準備工具鏈。")
        return
    settings = []
    for label, flag, default, limits in (
        ("板上按鍵速度（m/s）", "BUTTON_WALK_VX", profile["vx"], profile["vx_range"]),
        ("板上按鍵步頻（Hz）", "BUTTON_WALK_FREQ", profile["freq"], profile["freq_range"]),
        ("板上按鍵低壓停機門檻（V）", "BUTTON_VSTOP", 5.5, (5.5, 7.0)),
        ("第二次按鍵後倒數（秒）", "BUTTON_COUNTDOWN_S", 3.0, (1.0, 30.0)),
    ):
        value = ask_setting(label, default, limits)
        if value is None:
            return None
        settings.append(f"-D{flag}={value:g}")
    if profile.get("turns"):
        while True:
            ble = input("Xbox 藍牙直連（Enter 啟用、n 關閉、q 取消） ").strip().lower()
            if ble == "q":
                return None
            if ble in ("", "y", "n"):
                break
            print("請按 Enter、輸入 n 或 q。")
        if ble != "n":
            vx = ask_setting("Xbox 前進速度（m/s）", profile["vx"], profile["vx_range"])
            if vx is None:
                return None
            freq = ask_setting("Xbox 步頻（Hz）", profile["freq"], profile["freq_range"])
            if freq is None:
                return None
            settings.extend(["-DXBOX_BLE=ON", f"-DXBOX_WALK_VX={vx:g}", f"-DXBOX_WALK_FREQ={freq:g}"])
    while True:
        value = input("IMU（Enter 用外接 MPU6050，2 用板載 BMI270，q 取消） ").strip().lower()
        if value == "q":
            return None
        if value in ("", "2"):
            break
        print("請按 Enter、輸入 2 或 q。")
    imu_args = ["-DUSE_MPU6050=OFF"]
    if not value:
        calibration = (ROOT / "deploy/calibration/robot_v3_mpu6050.h").as_posix()
        imu_args = ["-DUSE_MPU6050=ON", f"-DMPU6050_CALIBRATION_HEADER:FILEPATH={calibration}"]
    subprocess.run([bash, "deploy/firmware/build_host_tests.sh", export.as_posix()], cwd=ROOT, env=ENV, check=True)
    result = subprocess.run([bash, "deploy/firmware/build_firmware.sh", export.as_posix(), *imu_args,
                             "-DWALK_START_MAX_DEG_S=60", "-DWALK_START_TICKS=25", "-DWALK_RATE_RAMP_TICKS=15",
                             "-DWALK_MAX_DEG_S=300", *settings], cwd=ROOT, env=ENV, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
    print(result.stdout, end="", flush=True)
    result.check_returncode()
    artifact = next((line.removeprefix("[firmware] ") for line in result.stdout.splitlines()
                     if line.startswith("[firmware] ") and line.endswith("/biped_runtime.uf2")), None)
    if artifact:
        return Path(artifact).parent.name
    print("編譯完成，但找不到程式回報的 UF2 路徑。")
    return None


def run(model: str, build: str, stage: str, *args: str, watch: str | None = None) -> bool:
    """Keep the child attached to the console so Ctrl-C can trigger its STOP cleanup."""
    cmd = [stage, "--model", model, "--build", build, *args]
    print(f"\n> hanging_test.py {' '.join(cmd)}\n", flush=True)
    kw = {} if watch is None else dict(stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True, encoding="utf-8", errors="replace")
    process = subprocess.Popen([sys.executable, "-u", HT, *cmd], env=ENV, cwd=ROOT, **kw)
    seen = False
    while True:
        try:
            if process.stdout is not None and watch is not None:
                for line in process.stdout:
                    print(line, end="", flush=True)
                    seen |= watch in line
            process.wait()
            return seen
        except KeyboardInterrupt:
            print("\n（等待測試程式完成停止程序）", flush=True)


def check(model: str, build: str) -> None:
    if run(model, build, "check", watch="NEEDS FLASH"):
        print("燒錄前必須先關扭矩：燒錄不會關掉馬達，之後 STOP 也關不掉，只能拔電池（docs/backlog.md #47）。")
        print("還站著就先托穩機身，關扭矩或拔掉電池。做法見 deploy/OPERATION.md 第 6 節。")
        answer = input(f"板上版本不同。扭矩已關，要燒錄 {build} 嗎？(y/n) ").strip().lower()
        if answer == "y":
            run(model, build, "flash")


def ask_duration() -> str | None:
    while True:
        value = input(f"走幾秒？（1–30 秒；0＝一直走到按鍵，最長 5 分鐘；Enter 用 {DEFAULT_SECONDS} 秒；q 取消） ").strip().lower()
        if value == "q":
            return None
        if not value:
            return str(DEFAULT_SECONDS)
        try:
            seconds = float(value)
        except ValueError:
            seconds = -1.0
        if 1 <= seconds <= 30 or seconds == 0:
            return str(seconds)
        print("請輸入 1 到 30 之間的秒數，或 0。")


def walk(model: str, build: str, place: str) -> None:
    seconds = ask_duration()
    if seconds is None:
        return
    voltage_stop = "6.5"
    extra_args = []
    if place == "floor":
        while True:
            value = input("低壓停機門檻（Enter 用 6.5 V，有安全繩可輸入 5.5，q 取消） ").strip().lower()
            if value == "q":
                return
            if value in ("", "6.5", "5.5"):
                break
            print("請輸入 6.5、5.5 或 q。")
        if value == "5.5":
            voltage_stop = value
            extra_args = ["--tethered-floor", "--vstop", voltage_stop]
        while True:
            value = input("航向修正（Enter 保持開啟，0 關閉修正，q 取消） ").strip().lower()
            if value == "q":
                return
            if value == "":
                break
            if value == "0":
                extra_args.append("--zero-heading-error")
                break
            print("請按 Enter、輸入 0 或 q。")
        print("先讓機身懸空進入站姿。雙腳踩穩後按 Enter，倒數 3 秒才開始走（按 Esc、x 或 q 可取消）。")
        print("走路中：空白鍵或 Enter＝回站姿（扭矩保持開）；Esc 或 x＝立刻關扭矩。回站姿後先托穩機身，再按任意鍵關閉扭矩。")
    else:
        print("托穩機身，讓雙腳和尾巴保持懸空。按 Enter 後倒數 3 秒才開始走（按 Esc、x 或 q 可取消）。")
        print("走路中：空白鍵或 Enter＝回站姿（扭矩保持開）；Esc 或 x＝立刻關扭矩。")
    profile = MODELS[model]
    print(f"走路指令為 {profile['vx']} m/s、{profile['freq']} Hz，低壓停機門檻為 {voltage_stop} V。")
    if profile.get("turns") and "--zero-heading-error" not in extra_args and find_pad() is not None:
        if input("找到手把。要用手把操控嗎？(y/n) ").strip().lower() == "y":
            extra_args.append("--gamepad")
    if "--gamepad" in extra_args:
        print("手把：左搖桿推哪邊就往哪邊走（以起步方向為前），放開＝原地踏步，按手把任一顆按鍵＝回站姿。")
        print("電腦鍵盤：Esc 或 x＝立刻關扭矩，其他鍵＝回站姿。")
    elif profile.get("turns"):
        print("這個模型會轉向：走路中 A／D＝左轉／右轉 30°，S＝原地踏步，W＝繼續前進，其他鍵才是停止。")
    print("走路前會檢查板子與韌體。若版本不同，先回選單用第 1 項處理。")
    run(model, build, "run", "--mode", "walk", "--place", place, "--seconds", seconds, *extra_args)


def level_imu(model: str, practice: bool = False) -> None:
    """IMU level calibration; the board uses the new values only after a build and a flash."""
    script = str(ROOT / "deploy/calibration/imu_level.py")
    result = subprocess.run([sys.executable, "-u", script, *(["--practice"] if practice else [])], cwd=ROOT, env=ENV)
    if practice or result.returncode != 0:
        return
    print("新校正要重新編譯並燒錄才會生效。燒錄前先托穩機身並關扭矩，或拔掉電池。")
    if input(f"現在編譯 {model} 嗎？(y/n) ").strip().lower() == "y":
        built = build_model(model)
        if built:
            check(model, built)
    else:
        print("之後按 m 選模型、按 b 編譯並燒錄即可。")


def main() -> None:
    model = MODEL_CHOICES[0]
    while True:
        build = "20261215_211651" if model == "v3r5" else model_build(model)
        status = STATUS.get(MODELS[model].get("status"), "舊測試版，代號 " + model)
        print(MENU.format(model=model, status=status, build=build or "待編譯"))
        try:
            choice = input("請選擇 1、2、3、k、g、i、p、m、b 或 q。 ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        try:
            if choice == "q":
                return
            if choice == "m":
                model = MODEL_CHOICES[(MODEL_CHOICES.index(model) + 1) % len(MODEL_CHOICES)]
            elif choice == "b":
                built = build_model(model)
                if built:
                    check(model, built)
            elif choice == "g":
                subprocess.run([sys.executable, str(ROOT / "deploy/field_tests/gamepad.py")], cwd=ROOT, env=ENV)
            elif choice in ("i", "p"):
                level_imu(model, choice == "p")
            elif choice == "k":
                run(model, build or "", "keys", "--seconds", "20")
            elif choice in ("1", "2", "3") and build is None:
                print(f"請先按 b 編譯 {model} 韌體。")
            elif choice == "1":
                check(model, build)
            elif choice in ("2", "3"):
                walk(model, build, "hang" if choice == "2" else "floor")
            else:
                print("請輸入 1、2、3、k、g、i、p、m、b 或 q。")
        except subprocess.CalledProcessError as error:
            print(f"編譯或主機測試失敗（結束碼 {error.returncode}）。")
        except EOFError:
            return
        except KeyboardInterrupt:
            print("\n已中斷，回到選單。")


if __name__ == "__main__":
    main()
