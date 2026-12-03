#!/usr/bin/env python3
"""Writes THIRD-PARTY-NOTICES.txt: every crate compiled into Nurbix (the app and the Python
module, normal dependencies, every target), its licence, and the licence texts its package
carries. Packages with the same text share one block.

    python3 scripts/notices.py [repo]   (default: the repository this script is in)
    python3 scripts/notices.py --check   (fails when the file is not up to date: CI)
"""
import hashlib
import json
import os
import subprocess
import sys

args = [a for a in sys.argv[1:] if a != "--check"]
check = "--check" in sys.argv[1:]
repo = os.path.abspath(args[0] if args else os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
meta = json.loads(subprocess.check_output(
    ["cargo", "metadata", "--format-version", "1", "--locked"], cwd=repo))
pkgs = {p["id"]: p for p in meta["packages"]}
nodes = {n["id"]: n for n in meta["resolve"]["nodes"]}
members = set(meta["workspace_members"])

# what ships: the app and the Python module, through normal (not dev or build) dependencies
roots = [i for i in members if pkgs[i]["name"] in ("nurbix", "nurbix-py")]
seen, todo = set(), list(roots)
while todo:
    i = todo.pop()
    if i in seen:
        continue
    seen.add(i)
    for d in nodes[i]["deps"]:
        if any(k["kind"] is None for k in d["dep_kinds"]):
            todo.append(d["pkg"])
third = sorted((pkgs[i] for i in seen if i not in members), key=lambda p: (p["name"], p["version"]))


def texts(p):
    """The licence texts of a package: for a choice of licences the MIT (or else Apache) one
    when the package has it, else all it has; NOTICE files always (Apache-2.0 asks for them)."""
    d = os.path.dirname(p["manifest_path"])
    files = sorted(f for f in os.listdir(d)
                   if f.upper().startswith(("LICENSE", "LICENCE", "COPYING", "UNLICENSE"))
                   and os.path.isfile(os.path.join(d, f)))
    notices = sorted(f for f in os.listdir(d) if f.upper().startswith("NOTICE"))
    expr = p.get("license") or ""
    pick = files
    if " OR " in expr or "/" in expr:
        for want in ("MIT", "APACHE"):
            hit = [f for f in files if want in f.upper()]
            if hit:
                pick = hit
                break
    out = []
    for f in pick + notices:
        with open(os.path.join(d, f), encoding="utf-8", errors="replace") as fh:
            out.append(fh.read().strip())
    return out


blocks = {}  # text hash -> (text, [packages])
missing = []
for p in third:
    ts = texts(p)
    label = f'{p["name"]} {p["version"]} ({p.get("license") or "no licence field"})'
    if not ts:
        missing.append(label)
        continue
    body = "\n\n".join(ts)
    h = hashlib.sha256(body.encode()).hexdigest()
    blocks.setdefault(h, (body, []))[1].append(label)

lines = [
    "THIRD-PARTY NOTICES",
    "",
    "Nurbix contains the open-source components below, each under its own licence. The",
    "licences are reproduced as the components carry them. Nurbix itself is under LICENSE.",
    f"{len(third)} components.",
    "",
]
for body, names in sorted(blocks.values(), key=lambda b: b[1][0]):
    lines.append("=" * 92)
    lines.extend(names)
    lines.append("-" * 92)
    lines.append(body)
    lines.append("")
# packages without a text get the standard text of their declared licence: MIT (with its
# authors as the copyright holders) or Zlib when offered, else Apache-2.0 (its text taken from
# a package that carries it)
MIT = """Permission is hereby granted, free of charge, to any person obtaining a copy of this
software and associated documentation files (the "Software"), to deal in the Software without
restriction, including without limitation the rights to use, copy, modify, merge, publish,
distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the
Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or
substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE."""
ZLIB = """This software is provided 'as-is', without any express or implied warranty. In no event
will the authors be held liable for any damages arising from the use of this software.

Permission is granted to anyone to use this software for any purpose, including commercial
applications, and to alter it and redistribute it freely, subject to the following
restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote
   the original software. If you use this software in a product, an acknowledgment in the
   product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as
   being the original software.
3. This notice may not be removed or altered from any source distribution."""
BOOST = """Boost Software License - Version 1.0 - August 17th, 2003

Permission is hereby granted, free of charge, to any person or organization obtaining a copy
of the software and accompanying documentation covered by this license (the "Software") to
use, reproduce, display, distribute, execute, and transmit the Software, and to prepare
derivative works of the Software, and to permit third-parties to whom the Software is
furnished to do so, all subject to the following:

The copyright notices in the Software and this entire statement, including the above license
grant, this restriction and the following disclaimer, must be included in all copies of the
Software, in whole or in part, and all derivative works of the Software, unless such copies or
derivative works are solely in the form of machine-executable object code generated by a
source language processor.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, TITLE
AND NON-INFRINGEMENT. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR ANYONE DISTRIBUTING THE
SOFTWARE BE LIABLE FOR ANY DAMAGES OR OTHER LIABILITY, WHETHER IN CONTRACT, TORT OR OTHERWISE,
ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE."""
apache = None
for q in third:
    d = os.path.dirname(q["manifest_path"])
    for f in os.listdir(d):
        if "APACHE" in f.upper():
            t = open(os.path.join(d, f), encoding="utf-8", errors="replace").read().strip()
            if t.startswith("Apache License") and "END OF TERMS AND CONDITIONS" in t:
                apache = t
                break
    if apache:
        break
by_licence = {}
unknown = []
for p in third:
    if texts(p):
        continue
    expr = (p.get("license") or "").replace("/", " OR ")
    arms = [a.strip() for a in expr.split(" OR ")]
    authors = ", ".join(a.split("<")[0].strip() for a in p.get("authors") or []) or f'the {p["name"]} authors'
    label = f'{p["name"]} {p["version"]} ({p.get("license")})'
    if "MIT" in arms:
        body = f"Copyright (c) {authors}\n\n{MIT}"
        by_licence.setdefault(body, []).append(label)
    elif "Zlib" in arms:
        by_licence.setdefault(f"Copyright (c) {authors}\n\n{ZLIB}", []).append(label)
    elif "BSL-1.0" in arms:
        by_licence.setdefault(f"Copyright (c) {authors}\n\n{BOOST}", []).append(label)
    elif any(a.startswith("Apache-2.0") for a in arms) and apache:
        by_licence.setdefault(apache, []).append(label)
    else:
        unknown.append(label)
for body, names in sorted(by_licence.items(), key=lambda b: b[1][0]):
    lines.append("=" * 92)
    lines.extend(names)
    lines.append("-" * 92)
    lines.append(body)
    lines.append("")
# source code that follows or adapts other projects (licenses/adapted, see its README)
adapted = os.path.join(repo, "licenses", "adapted")
lines.append("=" * 92)
lines.append("SOURCE CODE ADAPTED FROM OTHER PROJECTS (see licenses/adapted/README.md)")
lines.append("")
for f, name in [
    ("cadrs.txt", "cadrs (https://github.com/rvdende/cadrs), MIT"),
    ("solidcraft.txt", "SolidCraft (https://github.com/tangency-labs/solidcraft), MIT"),
    ("csgrs.txt", "csgrs (https://github.com/timschmidt/csgrs), MIT"),
    ("opennurbs.txt", "openNURBS (https://github.com/mcneel/opennurbs)"),
    ("ferrojt.txt", "FerroJT (https://github.com/jriegel/FerroJT), MIT"),
]:
    lines.append("=" * 92)
    lines.append(name)
    lines.append("-" * 92)
    lines.append(open(os.path.join(adapted, f), encoding="utf-8").read().rstrip("\n"))
    lines.append("")
missing = unknown
if missing:
    lines.append("=" * 92)
    lines.append("Components whose licence text could not be found (licence as declared):")
    lines.extend(missing)
    lines.append("")
out = os.path.join(repo, "THIRD-PARTY-NOTICES.txt")
text = "\n".join(lines)
if check:
    old = open(out, encoding="utf-8").read() if os.path.exists(out) else ""
    if old != text:
        sys.exit("THIRD-PARTY-NOTICES.txt is not up to date: run python3 scripts/notices.py")
    print("THIRD-PARTY-NOTICES.txt is up to date")
    sys.exit(0)
with open(out, "w", encoding="utf-8") as fh:
    fh.write(text)
print(f"{out}: {len(third)} components, {len(blocks)} carried texts, {sum(len(v) for v in by_licence.values())} given the standard text, {len(missing)} unresolved")
