"""Make a short comparison clip that shows a training problem: two review videos stacked, cropped and slowed down.

The review videos (control/rule_based/review_videos.py) are 1280x900: HUD on top, then oblique / top-view on the first row
and side / front on the second row. The default crop (y 620-900) keeps the lower half of the side and front views, where the
feet are, so sliding, rocking and narrow stance are easy to see.

usage (any Python with imageio + cv2, e.g. tools\\isaacpy.cmd):
    python control/flat_pipeline/issue_clip.py --a good.mp4 --b bad.mp4 --labels "iter1 ppo (ok)" "iter2 ppo (feet slide)" \
        --start 8 --dur 4 --slow 4 --out outputs/robot_v3/control/flat_pipeline/issues/<date>_<name>/clip.mp4
"""
import argparse
from pathlib import Path

import cv2
import imageio
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("--a", required=True, help="Reference video (top).")
p.add_argument("--b", required=True, help="Problem video (bottom).")
p.add_argument("--labels", nargs=2, default=["A", "B"])
p.add_argument("--crop", default="620:900", help="Rows y0:y1 kept from each frame.")
p.add_argument("--start", type=float, default=8.0, help="[s] start time in the source videos.")
p.add_argument("--dur", type=float, default=4.0, help="[s] source duration.")
p.add_argument("--slow", type=float, default=4.0, help="Slow-motion factor.")
p.add_argument("--out", required=True)
a = p.parse_args()

y0, y1 = (int(v) for v in a.crop.split(":"))
out = Path(a.out)
if out.exists():
    raise SystemExit(f"{out} exists, not overwriting")
out.parent.mkdir(parents=True, exist_ok=True)


def frames(path):
    r = imageio.get_reader(path)
    fps = r.get_meta_data()["fps"]
    i0, n = int(a.start * fps), int(a.dur * fps)
    fr = []
    for i, f in enumerate(r):
        if i >= i0 + n:
            break
        if i >= i0:
            fr.append(f[y0:y1])
    r.close()
    return fr, fps


def bar(text, w):
    b = np.zeros((40, w, 3), np.uint8)
    cv2.putText(b, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return b


fa, fps = frames(a.a)
fb, _ = frames(a.b)
n = min(len(fa), len(fb))
w = fa[0].shape[1]
speed = "real time" if a.slow == 1 else f"{a.slow:g}x slow motion"
note = bar(f"{speed}, t = {a.start:g}-{a.start + a.dur:g} s", w)
wr = imageio.get_writer(str(out), fps=fps, codec="libx264", quality=7, macro_block_size=8)
for i in range(n):
    frame = np.vstack([note, bar(a.labels[0], w), fa[i], bar(a.labels[1], w), fb[i]])
    for _ in range(int(round(a.slow))):  # repeat frames for slow motion at the source fps
        wr.append_data(frame)
wr.close()
print(f"[issue_clip] {n} source frames -> {out}")
