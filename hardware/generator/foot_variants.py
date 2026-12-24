r"""Front and top view of sole placement variants (robot v3 decision, 2026-12-14). Standard library only.

    .venv_cad\Scripts\python.exe hardware\generator\foot_variants.py --version 3

Writes hardware/robot_v<N>/foot_variants.html: the two soles under the hip_roll axes for v2 (as built), the v3 choice
(sole offset outward) and two alternatives, with the inner gap, the stance width and the sole area.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import params as P  # noqa: E402


def variants(p: dict) -> list[dict]:
    fp = p["legs"]["foot"]
    hy = p["legs"]["hip_spacing"] / 2
    w, off = fp["width"], fp.get("offset_y", 0.0)
    out = [{"name": "v2（現在）", "center": hy, "width": w, "note": "腳掌中心在腳踝正下方"},
           {"name": f"v3：往外移 {off:g} mm（採用）", "center": hy + off, "width": w, "note": "腳掌寬度不變，整片往外"}]
    if off != 10:
        out.append({"name": "比較：往外移 10 mm", "center": hy + 10, "width": w, "note": "內緣和腳踝擺臂切齊，擺臂螺絲頭凸出 1.35 mm"})
    out += [{"name": "比較：內側削掉 10 mm", "center": hy + 5, "width": w - 10, "note": "外緣不動，腳掌變窄"},
            {"name": "比較：往內移 10 mm", "center": hy - 10, "width": w, "note": "兩腳掌在站姿就重疊，無法使用"}]
    return out


def svg(v: dict, p: dict) -> str:
    fp, legs = p["legs"]["foot"], p["legs"]
    hy, L, W, c = legs["hip_spacing"] / 2, fp["length"], v["width"], v["center"]
    z_hr = legs["ankle_height"] + legs["shin"] + legs["thigh"] + legs["hip_roll_to_pitch"]
    ty0, ty1 = p["torso"]["y"]
    s = 1.6                                   # px per mm
    X = lambda y: 160 - y * s                 # robot's left on the viewer's left (front view, looking at the robot)
    Z = lambda z: 360 - z * s
    out = [f'<svg viewBox="0 0 320 380" role="img" aria-label="{v["name"]} 正前方">']
    out.append(f'<rect x="{X(ty1)}" y="{Z(z_hr + 46)}" width="{(ty1 - ty0) * s}" height="{58 * s}" class="body"/>')
    for sg in (1, -1):
        out.append(f'<line x1="{X(sg * hy)}" y1="{Z(z_hr)}" x2="{X(sg * hy)}" y2="{Z(legs["ankle_height"])}" class="leg"/>')
        out.append(f'<circle cx="{X(sg * hy)}" cy="{Z(legs["ankle_height"])}" r="3" class="joint"/>')
        out.append(f'<circle cx="{X(sg * hy)}" cy="{Z(z_hr)}" r="3" class="joint"/>')
        y0, y1 = sorted((sg * (c - W / 2), sg * (c + W / 2)))
        out.append(f'<rect x="{X(y1)}" y="{Z(5.5)}" width="{(y1 - y0) * s}" height="{5.5 * s}" class="sole"/>')
    gap = 2 * (c - W / 2)
    out.append(f'<line x1="0" y1="{Z(0)}" x2="320" y2="{Z(0)}" class="ground"/>')
    out.append('</svg>')
    top = [f'<svg viewBox="0 0 320 200" role="img" aria-label="{v["name"]} 俯視">']
    T = lambda x: 100 - x * s                 # forward = up
    for sg in (1, -1):
        y0, y1 = sorted((sg * (c - W / 2), sg * (c + W / 2)))
        top.append(f'<rect x="{X(y1)}" y="{T(L / 2)}" width="{(y1 - y0) * s}" height="{L * s}" class="sole{" bad" if gap < 0 else ""}"/>')
        top.append(f'<circle cx="{X(sg * hy)}" cy="{T(0)}" r="3" class="joint"/>')
    top.append('</svg>')
    return "".join(out), "".join(top), gap


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", type=int, default=3)
    a = ap.parse_args()
    p = P.load(a.version) if hasattr(P, "load") else None
    if p is None:
        sys.exit("params.load not found")
    p = p.p if hasattr(p, "p") else p
    L = p["legs"]["foot"]["length"]
    cards = []
    for v in variants(p):
        front, top, gap = svg(v, p)
        width = 2 * (v["center"] + v["width"] / 2)
        cards.append(f'<section class="card"><h2>{v["name"]}</h2><p class="note">{v["note"]}</p>{front}{top}'
                     f'<table><tr><td>兩腳內緣距離</td><td class="{"bad" if gap < 0 else ""}">{gap:+.0f} mm</td></tr>'
                     f'<tr><td>腳掌中心距（步寬）</td><td>{2 * v["center"]:.0f} mm</td></tr>'
                     f'<tr><td>兩腳外緣總寬</td><td>{width:.0f} mm</td></tr>'
                     f'<tr><td>單腳面積</td><td>{v["width"] * L / 100:.1f} cm²</td></tr>'
                     f'<tr><td>腳掌中心離腳踝（髖 roll 力臂增加）</td><td>{v["center"] - p["legs"]["hip_spacing"] / 2:+.0f} mm</td></tr></table></section>')
    html = f"""<!DOCTYPE html>
<html lang="zh-Hant"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>robot v{a.version} 腳掌位置比較</title>
<style>
:root {{ --bg:#eef0f1; --panel:#f9fafa; --ink:#1d2226; --muted:#5d676e; --line:#cfd5d9; --sole:#3f7a5a; --bad:#c0392b; --body:#d9cfb8; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#15191c; --panel:#1d2226; --ink:#e4e8ea; --muted:#97a2a9; --line:#333b41; --sole:#5aa57c; --bad:#ef6f5f; --body:#6b6450; }} }}
body {{ margin:0; background:var(--bg); color:var(--ink); font-family:"Noto Sans TC","Microsoft JhengHei",system-ui,sans-serif; font-size:14px; line-height:1.5 }}
main {{ max-width:1400px; margin:0 auto; padding:16px }} h1 {{ font-size:22px; margin:0 0 4px }} h2 {{ font-size:15px; margin:0 }}
.grid {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(300px,1fr)); gap:14px; margin-top:12px }}
.card {{ background:var(--panel); border:1px solid var(--line); border-radius:4px; padding:12px }}
.note {{ color:var(--muted); margin:2px 0 6px; font-size:12.5px }}
svg {{ width:100%; display:block }} .body {{ fill:var(--body) }} .leg {{ stroke:var(--muted); stroke-width:6 }}
.joint {{ fill:var(--ink) }} .sole {{ fill:color-mix(in srgb, var(--sole) 45%, transparent); stroke:var(--sole); stroke-width:1.5 }}
.sole.bad {{ fill:color-mix(in srgb, var(--bad) 35%, transparent); stroke:var(--bad) }} .ground {{ stroke:var(--muted); stroke-dasharray:4 4 }}
table {{ width:100%; border-collapse:collapse; font-size:13px }} td {{ padding:3px 4px; border-bottom:1px solid var(--line) }}
td:last-child {{ text-align:right; font-family:ui-monospace,Consolas,monospace }} td.bad {{ color:var(--bad); font-weight:600 }}
</style></head><body><main>
<h1>robot v{a.version}：腳掌位置比較</h1>
<p class="note">上：正前方（看著機器人，左腳在畫面左邊），站姿、腿垂直；下：俯視，前方朝上。黑點是髖 roll 軸與腳踝軸，兩軸相距 {p["legs"]["hip_spacing"]:g} mm（不變）。
腳掌 {L:g} mm 長。由 <code>hardware/generator/foot_variants.py</code> 依 <code>params.yaml</code> 產生。</p>
<div class="grid">{"".join(cards)}</div></main></body></html>"""
    out = P.version_dir(a.version) / "foot_variants.html"
    out.write_text(html, encoding="utf-8")
    print(f"[foot_variants] {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
