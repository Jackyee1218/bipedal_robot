"""Mean of the actor weights of several checkpoints of one training line -> a new ``student_<tag>_<date>/`` run folder.

The folder holds the actor only (``student.pt``), the config of the last source run plus an ``averaged_from`` list, and
``stats.json`` with the SHA256 of every source, so ``deploy/export`` can use it like any distilled student. Averaging only makes sense for
checkpoints that share one initialisation and lie close together. ``--weights`` mixes unequally (default: equal). No simulator needed.

    tools\\isaacpy.cmd control\\sim2real\\average_checkpoints.py --tag g2u18 --out_root outputs/robot_v3/control/sim2real/g2 <a.pt> <b.pt> ...
"""

import argparse
import hashlib
import json
from datetime import datetime
from pathlib import Path

import torch
import yaml

ROOT = Path(__file__).resolve().parents[2]


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--tag", required=True)
    p.add_argument("--out_root", required=True)
    p.add_argument("sources", nargs="+")
    p.add_argument("--weights", default="", help="comma-separated weight per source, e.g. 0.3,0.7")
    a = p.parse_args()
    w = [float(x) for x in a.weights.split(",")] if a.weights else [1.0] * len(a.sources)
    assert len(w) == len(a.sources) and sum(w) > 0, "one weight per source"
    w = [x / sum(w) for x in w]
    src = [(ROOT / s).resolve() for s in a.sources]
    states = [torch.load(s, map_location="cpu", weights_only=False)["actor_state_dict"] for s in src]
    assert all(s.keys() == states[0].keys() for s in states), "the checkpoints have different networks"
    mean = {k: sum(x * s[k].double() for x, s in zip(w, states)).to(v.dtype) if torch.is_floating_point(v) else v
            for k, v in states[-1].items()}
    out = ROOT / a.out_root / f"student_{a.tag}_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=False)
    torch.save({"actor_state_dict": mean, "iter": 0, "infos": None}, out / "student.pt")
    names = [s.relative_to(ROOT).as_posix() for s in src]
    cfg = yaml.safe_load((src[-1].parent / "config.yaml").read_text(encoding="utf-8"))
    parent = {f"last_source_{k}": cfg.pop(k) for k in ("averaged_from", "average_weights") if k in cfg}  # the last source may itself be a mean
    (out / "config.yaml").write_text(yaml.safe_dump({"averaged_from": names, "average_weights": w, **parent, **cfg}, sort_keys=False, allow_unicode=True), encoding="utf-8")
    spread = {k: max(float((s[k] - mean[k]).abs().max()) for s in states) for k, v in mean.items() if torch.is_floating_point(v)}
    (out / "stats.json").write_text(json.dumps({
        "averaged_from": {n: hashlib.sha256(s.read_bytes()).hexdigest() for n, s in zip(names, src)},
        "weights": w, "max_abs_distance_to_mean": spread, "created": datetime.now().isoformat(timespec="seconds")}, indent=2), encoding="utf-8")
    print(f"[average] {len(src)} checkpoints -> {out / 'student.pt'}")


if __name__ == "__main__":
    main()
