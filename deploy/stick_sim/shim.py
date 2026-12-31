"""PC build of the board's control code (fw_shim.c) and its interface, for drive.py and deploy/tricks/eval_tricks.py.
Needs gcc (MSYS2 UCRT64)."""
import ctypes
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
NJ = 10
F10 = ctypes.c_float * NJ
F3 = ctypes.c_float * 3
A, B, X, Y, RB, RIGHT, LEFT = 0x01, 0x02, 0x08, 0x10, 0x80, 0x200, 0x800  # xbox_control.h
TRICK_BUTTONS = {"BOW": Y, "DANCE": RB, "LEAN_LEFT": LEFT, "LEAN_RIGHT": RIGHT}
XINPUT = {0x1000: A, 0x2000: B, 0x4000: X, 0x8000: Y, 0x0200: RB, 0x0008: RIGHT, 0x0004: LEFT}


class ShimIn(ctypes.Structure):
    _fields_ = [("q", F10), ("qd", F10), ("ang_vel", F3), ("gravity", F3), ("heading", ctypes.c_float), ("right", ctypes.c_float),
                ("forward", ctypes.c_float), *((n, ctypes.c_uint32) for n in ("buttons", "new_report", "now_ms", "connected")),
                *((n, ctypes.c_float) for n in ("vx", "freq", "delay_s", "v_min"))]


class ShimOut(ctypes.Structure):
    _fields_ = [("target", F10), ("lean", ctypes.c_float * 2), *((n, ctypes.c_float) for n in ("cmd_vx", "target_heading", "walk_heading0", "t_state", "countdown_left")),
                *((n, ctypes.c_int32) for n in ("torque", "state", "fault", "turning", "moving", "armed", "owned", "age_ms", "action", "still",
                                                "trick", "trick_key", "trick_cancelled", "refused", "calm", "trick_broken"))]


def build_shim(export: Path):
    """``export``: an export folder (robot_config.h, policy_int8.h). Compiles with the settings of the firmware builds."""
    gcc = next((g for g in (Path(d) / "msys64/ucrt64/bin/gcc.exe" for d in ("D:/", "C:/")) if g.is_file()), None)
    if gcc is None:
        sys.exit("gcc (MSYS2 UCRT64) not found")
    src = ROOT / "deploy" / "firmware" / "src"
    dll = ROOT / "outputs" / "robot_v3" / "deploy" / "host_tests" / f"stick_sim_{os.getpid()}.dll"
    dll.parent.mkdir(parents=True, exist_ok=True)
    for old in dll.parent.glob("stick_sim_*.dll"):
        try:
            old.unlink()
        except OSError:
            pass  # still used by another run
    # the rate limits are those of the firmware builds (build_info.txt)
    cmd = [str(gcc), "-shared", "-static", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DPOLICY_INT8", "-DXBOX_TRICKS", "-DWALK_START_MAX_DEG_S=60",
           "-DWALK_START_TICKS=25", "-DWALK_RATE_RAMP_TICKS=15", "-DWALK_MAX_DEG_S=300", f"-I{src}", f"-I{export}", str(HERE / "fw_shim.c"),
           *(str(src / f) for f in ("controller.c", "xbox_control.c", "tricks.c", "policy.c", "obs.c", "attitude.c", "joints.c")), "-lm", "-o", str(dll)]
    subprocess.run(cmd, check=True, env={**os.environ, "PATH": f"{gcc.parent};{os.environ['PATH']}"})
    return _load(dll)


def _load(dll):
    lib = ctypes.CDLL(str(dll))
    lib.shim_refusal.restype = lib.shim_trick_name.restype = ctypes.c_char_p
    return lib


class ShimPool:
    """Many robots on several threads. policy.c works in static buffers, so every thread gets its own copy of the DLL and a fixed
    block of robots; the results are the same as with one thread."""

    def __init__(self, export: Path, n: int, threads: int = 6):
        first = build_shim(export)
        path = Path(first._name)
        copies = [path.with_name(f"{path.stem}_{k}.dll") for k in range(1, threads)]
        for c in copies:
            shutil.copyfile(path, c)
        self.libs, self.n, self.block = [first, *map(_load, copies)], n, -(-n // threads)
        self.pool = ThreadPoolExecutor(threads)

    def reset_one(self, i):
        self.libs[i // self.block].shim_reset_one(i % self.block)

    def refusal(self, i):
        return self.libs[i // self.block].shim_refusal(i % self.block)

    def step(self, cin, cout):
        def part(k):
            a, b = k * self.block, min((k + 1) * self.block, self.n)
            if a < b:  # ctypes releases the interpreter lock during the call
                self.libs[k].shim_step_many(ctypes.byref(cin[a]), ctypes.byref(cout[a]), b - a)
        list(self.pool.map(part, range(len(self.libs))))
