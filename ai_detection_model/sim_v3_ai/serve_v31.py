"""Run the morphobot v3.1 simulator from its source files, without building it (no Node / teardown needed).

The teardown build normally inlines three.js and the sources into one HTML file. This server does the same job
live: it serves
    /                 a page shell (the template's CSS, taken from the built morphobot-sim-v3.0.html) with an
                      import map for three.js
    /v31/<file>.js    the v3.1 sources, read-only, straight from ../morphobot-v3.1/ (never modified)
    /vendor/three/... three.js r186 (the version the v3.0 build uses), in sim_v3_ai/web/vendor/three/

    python sim_v3_ai/serve_v31.py            -> http://127.0.0.1:8770/   (opens the browser)
    python sim_v3_ai/serve_v31.py --no-open  (for headless tests)

Known limit: "T = run 100 trials" starts its Web Workers from an inline bundle (batch.js bundleURL), which a
source-served page does not have; everything else (the live mission, keys, panels) runs as in the built file.
"""

from __future__ import annotations

import argparse
import mimetypes
import re
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
V31 = REPO / "morphobot-v3.1"
VENDOR = HERE / "web" / "vendor"
BUILT_V30 = REPO / "morphobot-sim-v3.0.html"

IMPORT_MAP = """<script type="importmap">
{"imports": {"three": "/vendor/three/three.module.js", "three/addons/": "/vendor/three/addons/"}}
</script>"""


def template_style() -> str:
    """The <style> block of the teardown template (fonts + page CSS), from the built v3.0 file."""
    s = BUILT_V30.read_text(encoding="utf-8")
    m = re.search(r"<style>.*?</style>", s, re.S)
    return m.group(0) if m else ""


def shell(extra_head: str = "", extra_body: str = "") -> bytes:
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>morphobot-v3.1 (source)</title>
{template_style()}
{IMPORT_MAP}
{extra_head}
</head>
<body>
<div id="app"></div>
<script type="module" src="/v31/main.js"></script>
{extra_body}
</body>
</html>
""".encode("utf-8")


def make_handler(page: bytes, extra_routes=None, overrides=None, static=None):
    """overrides: {path: (bytes, content type)} served instead of the file; static: {prefix: folder}."""
    extra_routes = extra_routes or {}
    overrides = overrides or {}
    static = static or {}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _file(self, root: Path, rel: str):
            p = (root / rel).resolve()
            if root.resolve() not in p.parents or not p.is_file():
                return self._send(404, b"not found", "text/plain")
            ctype = "text/javascript" if p.suffix in (".js", ".mjs") else (mimetypes.guess_type(p.name)[0] or "application/octet-stream")
            self._send(200, p.read_bytes(), ctype)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                return self._send(200, page, "text/html; charset=utf-8")
            if path in overrides:
                return self._send(200, *overrides[path])
            for prefix, root in static.items():
                if path.startswith(prefix):
                    return self._file(root, path[len(prefix):])
            if path.startswith("/v31/"):
                return self._file(V31, path[len("/v31/"):])
            if path.startswith("/vendor/"):
                return self._file(VENDOR, path[len("/vendor/"):])
            for prefix, fn in extra_routes.items():
                if path.startswith(prefix):
                    return fn(self, "GET")
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            for prefix, fn in extra_routes.items():
                if self.path.startswith(prefix):
                    return fn(self, "POST")
            self._send(404, b"not found", "text/plain")

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--no-open", action="store_true")
    a = ap.parse_args()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(shell()))
    url = f"http://127.0.0.1:{a.port}/"
    print(f"morphobot v3.1 (from source) at {url}   Ctrl+C to stop", flush=True)
    if not a.no_open:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
