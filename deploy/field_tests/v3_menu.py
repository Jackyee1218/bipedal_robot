"""Interactive check and walking tests for robot v3, launched by v3_test.cmd."""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HT = str(ROOT / "deploy" / "field_tests" / "hanging_test.py")
ENV = {**os.environ, "CUSTOM_BIPED_VERSION": "3", "PYTHONIOENCODING": "utf-8"}
MODEL = "v3r5"
BUILD = "20261215_211651"
DEFAULT_SECONDS = 1

MENU = f"""
================ robot v3 實機測試 ================
 韌體 {BUILD}（MPU6050，第 5 輪）
 1  檢查板子、IMU 和 10 顆馬達（扭矩關閉）
 2  懸空走路
 3  地上走路
 q  離開
"""


def run(stage: str, *args: str, watch: str | None = None) -> bool:
    """Keep the child attached to the console so Ctrl-C can trigger its STOP cleanup."""
    cmd = [stage, "--model", MODEL, "--build", BUILD, *args]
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


def check() -> None:
    if run("check", watch="NEEDS FLASH"):
        answer = input(f"板上版本不同。要燒錄 {BUILD} 嗎？(y/n) ").strip().lower()
        if answer == "y":
            run("flash")


def ask_duration() -> str | None:
    while True:
        value = input(f"走幾秒？（1–30 秒，Enter 用 {DEFAULT_SECONDS} 秒，q 取消） ").strip().lower()
        if value == "q":
            return None
        if not value:
            return str(DEFAULT_SECONDS)
        try:
            seconds = float(value)
        except ValueError:
            seconds = 0.0
        if 1 <= seconds <= 30:
            return str(seconds)
        print("請輸入 1 到 30 之間的秒數。")


def walk(place: str) -> None:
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
        print("先讓機身懸空進入站姿。雙腳踩穩後按 Enter 才開始走。")
        print("走路中按任意鍵回站姿。結束時先托穩機身，再按任意鍵關閉扭矩。")
    else:
        print("托穩機身，讓雙腳和尾巴保持懸空，直到扭矩關閉。")
    print(f"走路指令為 0.045 m/s、1.0 Hz，低壓停機門檻為 {voltage_stop} V。")
    print("走路前會檢查板子與韌體。若版本不同，先回選單用第 1 項處理。")
    run("run", "--mode", "walk", "--place", place, "--seconds", seconds, *extra_args)


def main() -> None:
    while True:
        print(MENU)
        try:
            choice = input("請選擇 1、2、3 或 q。 ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        try:
            if choice == "q":
                return
            if choice == "1":
                check()
            elif choice in ("2", "3"):
                walk("hang" if choice == "2" else "floor")
            else:
                print("請輸入 1、2、3 或 q。")
        except EOFError:
            return
        except KeyboardInterrupt:
            print("\n已中斷，回到選單。")


if __name__ == "__main__":
    main()
