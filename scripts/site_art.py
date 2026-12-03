#!/usr/bin/env python3
"""Draws the web site's line art (site/src/assets/img/surface.svg): a NURBS-like surface as a
wireframe in perspective, with its control net floating above it — the motif of the program's
icon. Python's standard library only; run it again after changing the numbers below.

    python3 scripts/site_art.py
"""
import math
import os

W, H = 1400, 760
NU, NV = 28, 16          # surface lines across and along
CU, CV = 7, 4            # control net points


def height(u, v):
    """The surface: a wave that rises to the back right and dips in the middle (u, v in 0..1)."""
    return (0.55 * math.sin(math.pi * (1.35 * u - 0.15)) * (0.6 + 0.4 * math.cos(math.pi * v))
            + 0.25 * math.sin(2 * math.pi * v + 1.2 * u))


def project(x, y, z):
    """A camera above the front left: (x, y) in -1..1 on the floor, z up."""
    # turn about z, tilt, then perspective
    a = math.radians(-24)
    xr, yr = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
    t = math.radians(58)
    ys, zs = yr * math.cos(t) - z * math.sin(t), yr * math.sin(t) + z * math.cos(t)
    d = 4.2 / (4.2 + ys + 1.2)
    return W / 2 + xr * 640 * d, H * 0.58 - zs * 330 * d


def surface_point(u, v, lift=0.0):
    return project(2 * u - 1, 2 * v - 1, height(u, v) + lift)


def path(points):
    return "M" + " L".join(f"{x:.1f},{y:.1f}" for x, y in points)


def main():
    out = []
    out.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" fill="none">')
    out.append("""<defs>
  <linearGradient id="g" x1="0" y1="1" x2="1" y2="0">
    <stop offset="0" stop-color="#1f6bff" stop-opacity=".15"/>
    <stop offset=".45" stop-color="#3d8bff" stop-opacity=".9"/>
    <stop offset="1" stop-color="#5ee7ff" stop-opacity=".95"/>
  </linearGradient>
  <linearGradient id="n" x1="0" y1="0" x2="1" y2="0">
    <stop offset="0" stop-color="#b9d4ff" stop-opacity=".15"/>
    <stop offset=".5" stop-color="#d9e8ff" stop-opacity=".55"/>
    <stop offset="1" stop-color="#b9d4ff" stop-opacity=".2"/>
  </linearGradient>
  <radialGradient id="p"><stop offset="0" stop-color="#fff"/><stop offset=".35" stop-color="#9fd8ff"/><stop offset="1" stop-color="#3d8bff" stop-opacity="0"/></radialGradient>
</defs>""")
    # the surface's lines
    lines = []
    for i in range(NU + 1):
        u = i / NU
        lines.append(path([surface_point(u, j / 60) for j in range(61)]))
    for j in range(NV + 1):
        v = j / NV
        lines.append(path([surface_point(i / 80, v) for i in range(81)]))
    out.append(f'<g class="mesh" stroke="url(#g)" stroke-width="1.1">')
    out += [f'<path d="{d}"/>' for d in lines]
    out.append("</g>")
    # the control net: the surface's points lifted, a coarse lattice
    net = [[surface_point(i / (CU - 1), j / (CV - 1), 0.42 + 0.08 * math.sin(i + j))
            for i in range(CU)] for j in range(CV)]
    out.append('<g class="net" stroke="url(#n)" stroke-width="1" stroke-dasharray="3 5">')
    for row in net:
        out.append(f'<path d="{path(row)}"/>')
    for i in range(CU):
        out.append(f'<path d="{path([net[j][i] for j in range(CV)])}"/>')
    out.append("</g>")
    out.append('<g class="pts">')
    for j, row in enumerate(net):
        for i, (x, y) in enumerate(row):
            out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="11" fill="url(#p)" opacity=".55"/>'
                       f'<circle cx="{x:.1f}" cy="{y:.1f}" r="2.6" fill="#eaf4ff" style="--i:{i + j * CU}"/>')
    out.append("</g></svg>")
    dest = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "site", "src", "assets", "img", "surface.svg")
    with open(dest, "w") as f:
        f.write("\n".join(out) + "\n")
    print("wrote", os.path.normpath(dest), os.path.getsize(dest), "bytes")


if __name__ == "__main__":
    main()
