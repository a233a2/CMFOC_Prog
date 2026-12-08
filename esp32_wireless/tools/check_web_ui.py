"""Offline WebUI sanity validator for CMFOC3 ESP32 Wireless."""

from __future__ import annotations

import pathlib
import re
import shutil
import subprocess
import sys


def main() -> int:
    root = pathlib.Path(__file__).resolve().parent.parent
    web = root / "web"
    html = (web / "index.html").read_text(encoding="utf-8")
    css = (web / "app.css").read_text(encoding="utf-8")
    js = (web / "app.js").read_text(encoding="utf-8")

    total = len(html.encode("utf-8")) + len(css.encode("utf-8")) + len(js.encode("utf-8"))
    print(f"Asset sizes: index.html={len(html.encode())}B  app.css={len(css.encode())}B  app.js={len(js.encode())}B  total={total}B")

    errors: list[str] = []

    # 1. Zero external URLs (100% offline field use)
    ext = re.findall(r"https?://[^\s'\"<>]+", html + "\n" + css + "\n" + js)
    if ext:
        errors.append(f"Found external URLs (must be 100% offline): {ext}")

    # 2. Every static $('id') call in app.js must exist in index.html
    ids_html = set(re.findall(r'id="([^"]+)"', html))
    ids_js = set(re.findall(r"\$\('([A-Za-z0-9_-]+)'\)", js))
    missing = sorted(ids_js - ids_html)
    if missing:
        errors.append(f"Missing HTML IDs referenced in app.js: {missing}")

    # 3. Check JS syntax if Node.js is available
    node = shutil.which("node")
    if node:
        res = subprocess.run([node, "--check", str(web / "app.js")], capture_output=True, text=True)
        if res.returncode != 0:
            errors.append(f"node --check failed:\n{res.stderr}")
        else:
            print("JS syntax check (node --check): PASS")
    else:
        print("JS syntax check: node not on PATH (skipped)")

    if errors:
        for e in errors:
            print("FAIL:", e)
        return 1

    print(f"PASS: 100% offline, {len(ids_js)} DOM bindings verified, total={total/1024:.1f} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
