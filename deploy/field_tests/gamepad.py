"""Gamepad on the laptop -> steering commands of a robot model that can turn (hanging_test.py --gamepad).

The pad is paired with (or plugged into) the laptop; the commands go to the board over USB. Windows joystick API (winmm), so no
package is needed. Left stick: its direction is the walking direction relative to the walk start (up = straight on, left = 90 deg
left, down = turn around), pushed = walk, released = march in place and keep the direction. Any button or a lost pad = stop (STAND).

    .venv_fw/Scripts/python.exe deploy/field_tests/gamepad.py     # shows the commands, needs no robot
"""
from __future__ import annotations

import ctypes
import math
import sys
import time

DEAD_ZONE = 0.5   # stick travel (0-1) below which it counts as released
STEP_DEG = 15     # directions are rounded to this
MIN_GAP_S = 0.15  # at most one command per this time


class _Info(ctypes.Structure):  # JOYINFOEX
    _fields_ = [(n, ctypes.c_uint32) for n in ("size", "flags", "x", "y", "z", "r", "u", "v", "buttons", "button_number", "pov", "res1", "res2")]


def read_pad(index: int) -> tuple[float, float, int] | None:
    """(right, forward, button bits) of the left stick, -1..1; None when the pad does not answer."""
    info = _Info(size=ctypes.sizeof(_Info), flags=0xFF)  # JOY_RETURNALL
    if ctypes.windll.winmm.joyGetPosEx(index, ctypes.byref(info)) != 0:
        return None
    return info.x / 32767.5 - 1.0, 1.0 - info.y / 32767.5, info.buttons


def find_pad(read=read_pad) -> int | None:
    return next((i for i in range(16) if read(i) is not None), None)


class Gamepad:
    def __init__(self, vx: float, freq: float, index: int | None = None, read=read_pad) -> None:
        self.read, self.vx, self.freq = read, vx, freq
        self.index = find_pad(read) if index is None else index
        self.head, self.walking, self.t_sent = 0, False, 0.0
        self.armed = False  # a button that is already down at the start does not stop the walk

    def poll(self, now: float) -> tuple[list[str], str | None]:
        """(firmware commands to send, reason to stop or None)"""
        state = self.read(self.index) if self.index is not None else None
        if state is None:
            return [], "gamepad lost"
        x, y, buttons = state
        if not buttons:
            self.armed = True
        elif self.armed:
            return [], "gamepad button"
        push = math.hypot(x, y)
        walking = push > (DEAD_ZONE - 0.1 if self.walking else DEAD_ZONE)
        if walking != self.walking and not walking:  # released: stop walking at once
            self.walking = False
            self.t_sent = now
            return [f"SET 0 {self.freq}"], None
        if not walking or now - self.t_sent < MIN_GAP_S:
            return [], None
        out = []
        angle = math.degrees(math.atan2(-x, y))  # up 0, left positive
        off = (angle - self.head + 180.0) % 360.0 - 180.0
        if abs(off) > 0.7 * STEP_DEG:  # more than half a step: no flicker between two directions
            self.head = (round(angle / STEP_DEG) * STEP_DEG + 180) % 360 - 180
            out.append(f"HEAD {self.head}")
        if not self.walking:
            self.walking = True
            out.append(f"SET {self.vx} {self.freq}")
        if out:
            self.t_sent = now
        return out, None


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8")
    pad = Gamepad(0.10, 1.5)
    if pad.index is None:
        sys.exit("找不到手把。請先在 Windows 的「設定 → 藍牙與裝置」配對，或接上 USB 線。")
    print(f"找到手把 {pad.index}。推動左搖桿看看，按手把任一顆按鍵結束。（這裡不會送指令給機器人）")
    while True:
        cmds, stop = pad.poll(time.time())
        if stop:
            sys.exit("手把斷線。" if stop == "gamepad lost" else "手把按鍵正常，測試結束。")
        state = pad.read(pad.index) or (0.0, 0.0, 0)
        turn = "直走" if pad.head == 0 else f"左 {pad.head}°" if pad.head > 0 else f"右 {-pad.head}°"
        print(f"\r左右 {state[0]:+.2f}  前後 {state[1]:+.2f}  方向 {turn}  {'前進' if pad.walking else '原地踏步'}        ", end="", flush=True)
        time.sleep(0.03)


if __name__ == "__main__":
    main()
