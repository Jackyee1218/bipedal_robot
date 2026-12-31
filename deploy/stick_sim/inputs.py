"""Who holds the stick in drive.py: an Xbox pad (XInput) or the keyboard of the web page. No Isaac here (test_inputs.py).

Every ``read`` returns None (nobody connected) or (right, forward, buttons, new_report), as the board gets it over Bluetooth."""
import collections
import ctypes
import math
import time

from shim import RB, RIGHT, LEFT, XINPUT, A, B, X, Y

KEY_BUTTONS = {"A": A, "B": B, "X": X, "Y": Y, "RB": RB, "LEFT": LEFT, "RIGHT": RIGHT}


class XState(ctypes.Structure):
    _fields_ = [("packet", ctypes.c_uint32), ("buttons", ctypes.c_uint16), ("lt", ctypes.c_uint8), ("rt", ctypes.c_uint8),
                *((n, ctypes.c_int16) for n in ("lx", "ly", "rx", "ry"))]


class Pad:
    """XInput: the packet number changes only when the pad reports something new, like the Bluetooth reports on the board."""

    def __init__(self):
        self.dll, self.index, self.packet, self.next_scan = ctypes.windll.xinput1_4, None, None, 0.0

    def read(self):
        st = XState()
        if self.index is None:
            if time.time() < self.next_scan:
                return None
            self.next_scan = time.time() + 1.0
            self.index = next((i for i in range(4) if self.dll.XInputGetState(i, ctypes.byref(st)) == 0), None)
            if self.index is None:
                return None
        if self.dll.XInputGetState(self.index, ctypes.byref(st)) != 0:
            self.index = None
            return None
        new, self.packet = st.packet != self.packet, st.packet
        b = sum(bit for x, bit in XINPUT.items() if st.buttons & x)
        return (st.lx + 0.5) / 32767.5, (st.ly + 0.5) / 32767.5, b, new


class Keys:
    """Stick and buttons as the page sends them: at every key change, and every 0.2 s while the page has the focus.
    One state per control step, so that a short tap is never lost. A closed page counts as a lost pad after TIMEOUT_S."""

    TIMEOUT_S = 2.5  # browsers slow the timers of a hidden page to one per second

    def __init__(self):
        self.queue, self.state, self.heard = collections.deque(maxlen=200), (0.0, 0.0, 0), -math.inf

    def post(self, states, now):
        for s in states:
            x, y = (max(-1.0, min(1.0, float(s[k]))) for k in ("x", "y"))
            self.queue.append((x, y, sum(KEY_BUTTONS[n] for n in set(s["b"]))))
        self.heard = now  # an empty list only says that the page is still open

    def read(self, now):
        if now - self.heard > self.TIMEOUT_S:
            self.queue.clear()
            self.state = (0.0, 0.0, 0)
            return None
        new = bool(self.queue)
        if new:
            self.state = self.queue.popleft()
        return (*self.state, new)


def in_use(s):
    return s is not None and s[3] and (s[2] != 0 or math.hypot(s[0], s[1]) >= 0.35)


class Inputs:
    """The pad if there is one, otherwise the keyboard. Whichever of the two is used takes over from the other."""

    def __init__(self, pad, keys):
        self.pad, self.keys, self.source, self.missing = pad, keys, "pad", None

    def read(self, now):
        p, k, before = self.pad.read(), self.keys.read(now), self.source
        self.missing = None if p is not None else now if self.missing is None else self.missing
        if self.source == "pad":  # a pad that drops out is first reported as lost: the robot must go to its stance
            if in_use(k) or (k is not None and p is None and now - self.missing >= 1.0):
                self.source = "keys"
        elif in_use(p) or (k is None and p is not None):
            self.source = "pad"
        s = p if self.source == "pad" else k
        return s if s is None or self.source == before else (*s[:3], True)  # the control code must not keep the other one's stick
