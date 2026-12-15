r"""Robot v3 test-day menu (2026-12-15): every test with fixed, safe settings; no command-line parameters.

  deploy\field_tests\v3_test.cmd          (double-click, or run from a terminal; uses .venv_fw)

Each item calls the existing tools with CUSTOM_BIPED_VERSION=3 (sessions go to outputs/robot_v3/deploy/):
  1 check     hanging_test.py check (torque off); offers to flash the v3 firmware when the board has another build
  2 probe     calibration/joint_probe.py: hand-move the 10 joints in order (torque off) -> ID / direction table
  3 play      hanging_test.py all --mode play --model <current> (open-loop replay of the simulated v3 gait at 0.5x, hanging)
  4 walk hang hanging_test.py all --mode walk --model <current> (closed-loop policy 0.045 m/s, 1.0 Hz, 6 s, hanging)
  5 walk floor  same on the floor, catching by hand: STAND until Enter, any key stops, max 15 s
  6 report    hanging_test.py report --model <current> (newest session)
  7 viewer    viewer/serve.py --version 3 in its own window (replay / live mirror)
  8 model     cycle v3r5 (round 5, lifts the feet ~14 mm, default since 12-15 15:05) -> v3 (round 2) -> v3r1 (round 1); 1 then
              offers to flash
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PY = sys.executable
HT = str(ROOT / "deploy" / "field_tests" / "hanging_test.py")
ENV = {**os.environ, "CUSTOM_BIPED_VERSION": "3", "PYTHONIOENCODING": "utf-8"}
MODEL_NAMES = {"v3": "第 2 輪模型（抬腳只有約 2 mm，凹凸地面較穩）", "v3r5": "第 5 輪模型（預設，抬腳約 14 mm、重心先移到支撐腳）",
               "v3r1": "第 1 輪模型（備用）"}
MODEL_CYCLE = ["v3r5", "v3", "v3r1"]  # item 8 order
model = "v3r5"  # hanging_test.py MODELS key; item 8 switches it (user 12-15 15:05: round 5 by default)

MENU = """
================ robot v3 實機測試 ================
 目前模型：{model}
 1  檢查：板子、韌體版本、10 顆馬達（扭矩關）
 2  馬達 ID／方向確認：依序手扳 10 個關節（扭矩關）
 3  懸空：開迴路回放模擬的 v3 步態，0.5 倍速（約 11 秒）
 4  懸空：v3 模型走路 0.045 m/s、1.0 Hz、6 秒
 5  地上：v3 模型走路 0.045 m/s、1.0 Hz、最多 15 秒（手在旁邊接）
 6  報表：最近一次測試，每顆馬達的誤差、電壓、溫度、電流
 7  鏡像：開啟檢視器（另一個視窗；重播或即時跟隨）
 8  切換模型：第 5 輪（預設，抬腳）→ 第 2 輪 → 第 1 輪，切換後要先按 1 燒錄
 q  離開
建議順序：1 → 2（換腳掌後第一次）→ 3 → 4 → 5；每次跑完都可以按 6、7。
"""

PROBE_HELP = """
扭矩關閉，馬達不出力，可以用手扳。依照下面的順序，一次只動一個關節：
  先往指定方向扳約 30°、再扳回原位，停 2 秒以上，再換下一個。
   1 右 hip roll（右腳往外＝往右）      6 左 hip pitch（腿往後）
   2 右 hip pitch（腿往後）              7 左 knee（彎膝，小腿往後）
   3 右 knee（彎膝，小腿往後）           8 左 ankle（腳尖往下）
   4 右 ankle（腳尖往下）                9 尾巴 yaw（尾巴尖往右）
   5 左 hip roll（左腳往外＝往左）      10 尾巴 pitch（尾巴尖往上）
兩邊 hip roll 都先往外扳（往內會互撞）。畫面會顯示「motion #n (expected: ...)」確認抓到第幾個；
10 個做完、靜止 4 秒後自動結束並印出對照表（最多 5 分鐘）：
  moved id ＝ 實際動到的馬達 ID、calib id ＝ 校正檔記錄的 ID、sign ＝ 方向；不一致時備註欄會寫 ID DIFFERS／SIGN DIFFERS。
"""

FLOOR_HELP = """
地上測試（沒有安全繩，手在旁邊接）：
  1. 先把機器人拿在空中，輸入 yes：腿和尾巴會慢慢移到站姿（INIT，最多約 11 秒）。
  2. 站姿好了以後放到地上、放手，手留在旁邊。畫面提示後按 Enter 開始走；按 q 取消。
  3. 走路中按任何鍵就停下來回到站姿；最多走 15 秒。電壓低於 6.5 V 或誤差過大時韌體會自動停機（扭矩關，會軟倒）。
  4. 結束後是站姿、扭矩還開著：先扶住機器人，再按任何鍵關扭矩（腿會軟掉）。
"""


def run(args: list[str], watch: str | None = None) -> bool:
    """Run a tool in this console; returns True when `watch` appeared in its output.

    Ctrl-C reaches the tool too (same console); the menu keeps waiting so the tool can send STOP (torque off) and
    exit by itself -- subprocess.run would kill it 0.25 s after Ctrl-C."""
    print(f"\n> {' '.join(Path(a).name if a.endswith('.py') else a for a in args)}\n", flush=True)
    kw = {} if watch is None else dict(stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                       errors="replace", bufsize=1)
    p = subprocess.Popen([PY, *args], env=ENV, cwd=ROOT, **kw)
    seen = False
    while True:
        try:
            if watch is not None:
                for line in p.stdout:
                    print(line, end="", flush=True)
                    seen |= watch in line
            p.wait()
            return seen
        except KeyboardInterrupt:
            print("\n（Ctrl-C：等測試程式送出 STOP、自己結束）", flush=True)


def board_port() -> str | None:
    """The board's COM port (same search as hanging_test: USB name, else the only Raspberry Pi USB device)."""
    sys.path.insert(0, str(ROOT / "deploy" / "field_tests"))
    from hanging_test import find_port
    try:
        return find_port()
    except SystemExit as e:
        print(e)
        return None


def check() -> None:
    if run([HT, "check", "--model", model], watch="NEEDS FLASH"):
        if input(f"\n板子上不是{MODEL_NAMES[model]}的韌體，要現在燒錄嗎？(y/n) ").strip().lower() == "y":
            run([HT, "flash", "--model", model])


def main() -> None:
    global model
    os.system("")  # enable ANSI handling in the Windows console
    while True:
        print(MENU.format(model=MODEL_NAMES[model]))
        c = input("選擇：").strip().lower()
        try:
            if c == "1":
                check()
            elif c == "2":
                print(PROBE_HELP)
                port = board_port()
                if port and input("準備好了按 Enter 開始（q 取消）").strip().lower() != "q":
                    run([str(ROOT / "deploy" / "calibration" / "joint_probe.py"), "--port", port, "--auto-stop"])
            elif c == "3":
                print("\n懸空回放：模擬中 v3 模型走路的關節角度，以 0.5 倍速播放（不跑模型、不看 IMU）。")
                run([HT, "all", "--mode", "play", "--model", model, "--rate", "0.5"])
            elif c == "4":
                print("\n懸空走路：板上跑 v3 模型（閉迴路，讀 IMU 和馬達），腳不碰地。")
                run([HT, "all", "--mode", "walk", "--model", model, "--vx", "0.045", "--freq", "1.0", "--seconds", "6"])
            elif c == "5":
                print(FLOOR_HELP)
                run([HT, "all", "--mode", "walk", "--place", "floor", "--model", model, "--vx", "0.045", "--freq", "1.0",
                     "--seconds", "15"])
            elif c == "6":
                run([HT, "report", "--model", model])
            elif c == "7":
                subprocess.Popen([PY, str(ROOT / "deploy" / "viewer" / "serve.py"), "--version", "3"], env=ENV, cwd=ROOT,
                                 creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0))
                print("\n檢視器在另一個視窗啟動，瀏覽器會打開 http://127.0.0.1:8792；下拉選單選最新的 session。"
                      "\n要邊測邊看就勾「跟隨最新資料」。關掉那個視窗就會結束檢視器。")
            elif c == "8":
                model = MODEL_CYCLE[(MODEL_CYCLE.index(model) + 1) % len(MODEL_CYCLE)]
                print(f"\n改用{MODEL_NAMES[model]}。先按 1 檢查，板子上的韌體不同時會問要不要燒錄。")
                continue
            elif c == "q":
                return
            else:
                print("請輸入 1–8 或 q")
        except KeyboardInterrupt:
            print("\n（已中斷，回到選單）")
        input("\n按 Enter 回到選單")


if __name__ == "__main__":
    main()
