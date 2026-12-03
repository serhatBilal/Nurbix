#!/usr/bin/env python3
"""Builds the program's icons from assets/icon_source.png (the generated artwork: a rounded tile
on a dark field): the tile is cut out with an anti-aliased rounded mask (transparent outside),
then written as PNGs of every size, a Windows .ico, a macOS .icns (on Apple's 824-in-1024 grid
with its soft shadow) and the 256 px PNG the window shows.

    python3 assets/make_icons.py
"""
import os
from PIL import Image, ImageDraw, ImageFilter

here = os.path.dirname(os.path.abspath(__file__))
src = Image.open(os.path.join(here, "icon_source.png")).convert("RGBA")
# the tile's box and corner radius in the source (measured: its bright rim starts there)
L, T, R, B, RADIUS = 103, 101, 1150, 1132, 236
inset = 1  # the mask sits a pixel inside the rim, so no dark field shows round it

tile = src.crop((L, T, R + 1, B + 1))
w, h = tile.size
k = 4
mask = Image.new("L", (w * k, h * k), 0)
ImageDraw.Draw(mask).rounded_rectangle(
    [inset * k, inset * k, (w - inset) * k - 1, (h - inset) * k - 1],
    radius=(RADIUS - inset) * k, fill=255)
tile.putalpha(mask.resize((w, h), Image.LANCZOS))
square = tile.resize((1024, 1024), Image.LANCZOS)


def sized(img, s):
    out = img.resize((s, s), Image.LANCZOS)
    # small sizes lose their edges to the averaging: sharpen them a little
    if s <= 48:
        rgb = out.convert("RGB").filter(ImageFilter.UnsharpMask(radius=1, percent=60, threshold=1))
        rgb.putalpha(out.split()[3])
        out = rgb
    return out


out = os.path.join(here, "icons")
os.makedirs(out, exist_ok=True)
for s in (16, 24, 32, 48, 64, 128, 256, 512, 1024):
    sized(square, s).save(os.path.join(out, f"nurbix-{s}.png"))
square.save(os.path.join(out, "nurbix.ico"),
            sizes=[(s, s) for s in (16, 24, 32, 48, 64, 128, 256)])

# macOS: the tile on Apple's grid (824 px in 1024), with a soft shadow under it
mac = Image.new("RGBA", (1024, 1024), (0, 0, 0, 0))
t = tile.resize((824, 824), Image.LANCZOS)
shadow = Image.new("RGBA", (1024, 1024), (0, 0, 0, 0))
shadow.paste((0, 0, 0, 100), (100, 112), t.split()[3])
mac = Image.alpha_composite(shadow.filter(ImageFilter.GaussianBlur(14)), mac)
mac.alpha_composite(t, (100, 100))
mac.save(os.path.join(out, "nurbix.icns"))
print("icons written to", out)
