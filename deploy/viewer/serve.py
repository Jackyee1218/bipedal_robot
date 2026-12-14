r"""Replay / live viewer for real-robot sessions (robot v2): IMU attitude + 10 joints on the 3D model, in a browser.

The firmware 'T' telemetry line (50 Hz, deploy/host/robot_cli.py HEADER) carries the gyro, the gravity direction in the
body frame, the heading, the gait phase, measured and target joint angles and per-servo voltage / temperature. Both
robot_cli.py and field_tests/hanging_test.py write every board line to <session>/console.log; this viewer replays that
file (or follows it while a test is running) on the model of hardware/robot_v<N>/viewer.html. 'PLT' lines (open-loop
PLAY) have joints but no IMU; they are shown with a level body.

Only the Python standard library is used (run it with .venv_fw or any Python 3.9+); no Isaac, no internet: three.js,
the robot description and the meshes are taken from the inlined hardware/robot_v<N>/viewer.html.

    .venv_fw\Scripts\python.exe deploy\viewer\serve.py                 # http://127.0.0.1:8792, opens the browser
    .venv_fw\Scripts\python.exe deploy\viewer\serve.py --no-browser --port 8800
    .venv_fw\Scripts\python.exe deploy\viewer\serve.py --export <file.html>   # standalone page, drop a console.log on it

Sessions are listed from outputs/robot_v<N>/deploy/sessions/ (real robot) and outputs/robot_v<N>/deploy/sim_sessions/
(simulated, deploy/viewer/golden_to_session.py). The server binds to 127.0.0.1 only and serves nothing but the page
and console.log files below those two folders.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
SCRIPT_RE = re.compile(r"<script>(.*?)</script>", re.S)


def build_page(version: int) -> str:
    """viewer.html template + the robot, meshes and three.js blocks of hardware/robot_v<N>/viewer.html."""
    src = ROOT / "hardware" / f"robot_v{version}" / "viewer.html"
    if not src.exists():
        # robot v3 (2026-12-15): hardware/robot_v3/viewer.html is not in git and the laptop has no CAD environment to
        # build it -> draw the newest older model; joints and IMU are the same, only the v3 foot (8 mm further out)
        # and the tail mass differ, so the foot spacing and CoM numbers are off by that much
        older = [v for v in range(version - 1, 0, -1) if (ROOT / "hardware" / f"robot_v{v}" / "viewer.html").exists()]
        if not older:
            sys.exit(f"[viewer] {src} not found")
        print(f"[viewer] WARNING {src.relative_to(ROOT)} not found: drawing the robot v{older[0]} model "
              f"(same joints; foot spacing / CoM differ from robot v{version})", flush=True)
        src = ROOT / "hardware" / f"robot_v{older[0]}" / "viewer.html"
    blocks = SCRIPT_RE.findall(src.read_text(encoding="utf-8"))
    # robot.json and the base64 meshes share one block (window.__ROBOT__ = ...; window.__MESHES__ = ...)
    data = [b for b in blocks if b.lstrip().startswith("window.__")]
    libs = [b for b in blocks if not b.lstrip().startswith("window.__") and "showViewerError" not in b]
    joined = "".join(data)
    if "window.__ROBOT__" not in joined or "window.__MESHES__" not in joined or len(libs) != 3:
        sys.exit(f"[viewer] unexpected layout of {src}: data blocks {len(data)}, libs {len(libs)}")
    inline = "".join(f"<script>{b}</script>\n" for b in data + libs)
    page = (HERE / "viewer.html").read_text(encoding="utf-8")
    if "<!--INLINE-->" not in page:
        sys.exit("[viewer] template has no <!--INLINE--> marker")
    return page.replace("<!--INLINE-->", inline, 1)


def session_roots(version: int) -> dict[str, Path]:
    d = ROOT / "outputs" / f"robot_v{version}" / "deploy"
    return {"real": d / "sessions", "sim": d / "sim_sessions"}


def list_sessions(version: int) -> list[dict]:
    out = []
    for kind, base in session_roots(version).items():
        if not base.is_dir():
            continue
        for log in base.glob("*/console.log"):
            test = log.parent / "test.txt"
            st = log.stat()
            out.append({"kind": kind, "name": log.parent.name, "path": f"{kind}/{log.parent.name}",
                        "bytes": st.st_size, "mtime": st.st_mtime,
                        "test": test.read_text(encoding="utf-8", errors="replace").strip() if test.exists() else ""})
    out.sort(key=lambda s: s["mtime"], reverse=True)
    return out


def resolve_log(version: int, rel: str) -> Path | None:
    """'real/<name>' or 'sim/<name>' -> console.log path, refusing anything outside the session folders."""
    kind, _, name = rel.partition("/")
    base = session_roots(version).get(kind)
    if base is None or not re.fullmatch(r"[A-Za-z0-9_.\-]+", name or ""):
        return None
    p = (base / name / "console.log").resolve()
    return p if p.is_file() and base.resolve() in p.parents else None


def make_handler(version: int, page: bytes):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # keep the console quiet (the page polls while following a test)
            pass

        def send(self, code: int, body: bytes, ctype: str, extra: dict | None = None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802 (http.server API)
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in ("/", "/index.html"):
                # rebuilt on every load: edits to viewer.html show up after a browser refresh
                return self.send(200, build_page(version).encode("utf-8"), "text/html; charset=utf-8")
            if u.path == "/api/sessions":
                body = json.dumps({"version": version, "sessions": list_sessions(version)}).encode("utf-8")
                return self.send(200, body, "application/json")
            if u.path == "/api/log":
                p = resolve_log(version, (q.get("path") or [""])[0])
                if p is None:
                    return self.send(404, b"no such session", "text/plain")
                try:
                    offset = max(0, int((q.get("offset") or ["0"])[0]))
                except ValueError:
                    offset = 0
                with p.open("rb") as f:
                    f.seek(0, 2)
                    size = f.tell()
                    f.seek(min(offset, size))
                    data = f.read()
                # only complete lines; the rest is sent on the next poll
                cut = data.rfind(b"\n") + 1
                return self.send(200, data[:cut], "text/plain; charset=utf-8",
                                 {"X-Offset": str(min(offset, size) + cut), "X-Size": str(size)})
            return self.send(404, b"not found", "text/plain")

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--version", type=int, default=2, help="robot model version (hardware/robot_v<N>)")
    ap.add_argument("--port", type=int, default=8792)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--export", type=Path, help="write a standalone page (console.log by drag and drop) and exit")
    a = ap.parse_args()
    page = build_page(a.version)
    if a.export:
        if a.export.exists():
            sys.exit(f"[viewer] {a.export} exists; not overwriting")
        a.export.write_text(page, encoding="utf-8")
        print(f"[viewer] standalone page written to {a.export} ({len(page) / 1e6:.1f} MB)")
        return 0
    # no SO_REUSEADDR: on Windows it lets a second server bind the same port and silently serve stale pages
    ThreadingHTTPServer.allow_reuse_address = False
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(a.version, page.encode("utf-8")))
    except OSError:
        sys.exit(f"[viewer] port {a.port} is in use (another viewer still running?); close it or use --port")
    url = f"http://127.0.0.1:{a.port}/"
    n = len(list_sessions(a.version))
    print(f"[viewer] robot v{a.version}, {n} sessions, {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
