#!/usr/bin/env python3
"""Makes the web site's pictures from the program itself (after cargo build --release -p nurbix):
screenshots of demo scenes in English and Turkish (site/src/assets/img/<lang>/*.webp), the
site's icons and the picture shown when a page is shared (social.png).

    python3 scripts/site_images.py
"""
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BIN = os.path.join(ROOT, "target", "release", "nurbix")
OUT = os.path.join(ROOT, "site", "src", "assets", "img")

# picture: (demo, theme)
SHOTS = {
    "hero": ("reducer-open", "dark"),
    "g-part": ("fillet", "dark"),
    "g-assembly": ("mates", "dark"),
    "g-drawing": ("drawing", "dark"),
    "g-cam": ("cam", "dark"),
    "g-fea": ("reducer-strength", "dark"),
    "g-light": ("chain", "light"),
    # the tutorials (others reuse the gallery's)
    "t-sketch": ("sketch-ui", "dark"),
    "t-plate": ("sketch", "dark"),
    "t-sim": ("simulate", "dark"),
}


def capture(demo, theme, lang, png, prefs):
    """A screenshot of a demo, tried three times: a window wholly behind another gets no
    frames from the desktop, and waits."""
    for _ in range(3):
        try:
            subprocess.run([BIN, "--demo", demo, "--screenshot", png, "--lang", lang, "--theme", theme],
                           env=dict(os.environ, NURBIX_PREFS=prefs), timeout=40,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        except subprocess.TimeoutExpired:
            continue
        if os.path.exists(png):
            return Image.open(png).convert("RGB")
    raise SystemExit(f"no screenshot of {demo} ({lang})")


def shoot(demo, theme, lang, path, tmp):
    prefs = os.path.join(tmp, f"prefs-{demo}-{lang}.json")
    png = os.path.join(tmp, f"shot-{demo}-{lang}.png")
    capture(demo, theme, lang, png, prefs).save(path, "WEBP", quality=88, method=6)


def icons():
    src = Image.open(os.path.join(ROOT, "assets", "icons", "nurbix-256.png")).convert("RGBA")
    for s in (32, 64, 180):
        src.resize((s, s), Image.LANCZOS).save(os.path.join(OUT, f"icon-{s}.png"))


def social(tmp):
    """1200 x 630: the program on the right, the name and line on the left."""
    w, h = 1200, 630
    card = Image.new("RGB", (w, h), (11, 18, 34))
    shot = Image.open(os.path.join(OUT, "en", "hero.webp")).convert("RGB")
    shot.thumbnail((760, 480))
    card.paste(shot, (w - shot.width - 40, (h - shot.height) // 2))
    icon = Image.open(os.path.join(ROOT, "assets", "icons", "nurbix-256.png")).convert("RGBA").resize((96, 96))
    card.paste(icon, (60, 150), icon)
    d = ImageDraw.Draw(card)

    def font(size):
        for f in ("/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf",
                  "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
            if os.path.exists(f):
                return ImageFont.truetype(f, size)
        return ImageFont.load_default()
    d.text((60, 270), "Nurbix", font=font(64), fill=(232, 236, 244))
    d.text((60, 350), "Free CAD on a", font=font(30), fill=(166, 176, 195))
    d.text((60, 390), "NURBS kernel", font=font(30), fill=(64, 132, 255))
    d.text((60, 470), "Windows · macOS · Linux", font=font(22), fill=(125, 138, 163))
    card.save(os.path.join(OUT, "social.png"), optimize=True)


def main():
    if not os.path.exists(BIN):
        raise SystemExit("build first: cargo build --release -p nurbix")
    with tempfile.TemporaryDirectory() as tmp:
        for lang in ("en", "tr"):
            os.makedirs(os.path.join(OUT, lang), exist_ok=True)
        jobs = [(demo, theme, lang, os.path.join(OUT, lang, name + ".webp"), tmp)
                for lang in ("en", "tr") for name, (demo, theme) in SHOTS.items()]
        with ThreadPoolExecutor(3) as pool:
            for done in [pool.submit(shoot, *j) for j in jobs]:
                done.result()
        icons()
        social(tmp)
    total = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(OUT) for f in fs)
    print(f"site pictures written: {total // 1024} KB in {OUT}")


if __name__ == "__main__":
    main()
