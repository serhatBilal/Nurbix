#!/usr/bin/env python3
"""Makes the README's extra pictures (docs/images/*.webp) from the program's demo scenes,
after cargo build --release -p nurbix. Which pictures and their captions are in
scripts/readme_i18n.py (MORE); this only takes the screenshots.

    python3 scripts/readme_images.py [name ...]
"""
import os
import subprocess
import sys
import tempfile

from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from readme_i18n import MORE, ROOT  # noqa: E402

BIN = os.path.join(ROOT, "target", "release", "nurbix")


def main():
    if not os.path.exists(BIN):
        raise SystemExit("build first: cargo build --release -p nurbix")
    only = set(sys.argv[1:])
    with tempfile.TemporaryDirectory() as tmp:
        for name, demo, theme, _ in MORE:
            if only and name not in only:
                continue
            png = os.path.join(tmp, f"{name}.png")
            subprocess.run([BIN, "--demo", demo, "--screenshot", png, "--lang", "en", "--theme", theme],
                           env=dict(os.environ, NURBIX_PREFS=os.path.join(tmp, f"{name}.json")),
                           timeout=180, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
            if not os.path.exists(png):
                raise SystemExit(f"no screenshot of {demo}")
            out = os.path.join(ROOT, "docs", "images", f"{name}.webp")
            os.makedirs(os.path.dirname(out), exist_ok=True)
            Image.open(png).convert("RGB").save(out, "WEBP", quality=85, method=6)
            print(out)


if __name__ == "__main__":
    main()
