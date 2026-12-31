"""Pad and keyboard hand-over, without Isaac:  .venv_fw\\Scripts\\python.exe deploy\\stick_sim\\test_inputs.py"""
from inputs import Inputs, Keys
from shim import A, Y


class FakePad:
    s = None

    def read(self):
        return self.s


def key(x=0.0, y=0.0, *b):
    return {"x": x, "y": y, "b": list(b)}


REST, REST_NEW = (0.0, 0.0, 0, False), (0.0, 0.0, 0, True)
# no pad: the keyboard takes over after 1 s, starting with a report of the stick at rest
pad, keys = FakePad(), Keys()
i = Inputs(pad, keys)
assert i.read(0.0) is None
keys.post([key()], 0.1)
assert i.read(0.1) is None and i.read(1.0) == REST_NEW and i.source == "keys" and i.read(1.02) == REST
# a tap that arrives in one message still becomes a press and a release
keys.post([key(0, 0, "A"), key()], 1.1)
assert [i.read(1.1), i.read(1.12), i.read(1.14)] == [(0.0, 0.0, A, True), REST_NEW, REST]
# a held key stays held without new messages; the closed page is a lost pad, and nothing is held afterwards
keys.post([key(0, 1)], 2.0)
assert i.read(2.0) == (0.0, 1.0, 0, True) and i.read(4.4) == (0.0, 1.0, 0, False) and i.read(4.6) is None
keys.post([], 5.0)
assert i.read(5.0) == REST
# the pad takes over only when it is used, not when it only reports noise; its first state counts as new
pad.s = (0.02, -0.03, 0, True)
assert i.read(5.1) == REST and i.source == "keys"
pad.s = (0.0, 0.9, 0, True)
assert i.read(5.2) == (0.0, 0.9, 0, True) and i.source == "pad"
# the pad drops out while the page is open: lost first, the keyboard after 1 s
pad.s = None
keys.post([], 6.0)
assert i.read(6.0) is None and i.read(6.5) is None and i.read(7.1) == REST_NEW and i.source == "keys"
# a key takes over from an idle pad; closing the page hands back to the pad with a fresh report of its stick
pad.s = (0.0, 0.9, 0, True)
i.read(7.2)
pad.s = REST
keys.post([key(0, 1, "Y")], 7.3)
assert i.read(7.3) == (0.0, 1.0, Y, True) and i.source == "keys"
assert i.read(9.9) == REST_NEW and i.source == "pad"
for bad in ([{"x": 0, "y": 0, "b": ["NOPE"]}], [{"x": 0}]):
    try:
        keys.post(bad, 10.0)
    except KeyError:
        continue
    raise AssertionError(bad)
keys.post([key(5, -5)], 10.0)
assert keys.read(10.0) == (1.0, -1.0, 0, True)
print("inputs: ALL PASSED")
