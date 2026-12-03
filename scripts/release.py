#!/usr/bin/env python3
"""Release helpers (the steps are in docs/RELEASING.md).

    python3 scripts/release.py prepare 0.1.0-beta.1   # set the version, date the changelog
    python3 scripts/release.py notes 0.1.0-beta.1     # that version's changelog section
    python3 scripts/release.py test                   # this script's own checks

`prepare` writes the version into Cargo.toml (the workspace's, which every crate takes),
turns CHANGELOG.md's "## Unreleased" into "## <version> (<date>)" and opens a new, empty
"## Unreleased" above it (with the Added and Changed headings the changelog tool fills).
`notes` prints the section of a version, for the GitHub release (and the web site).
"""
import datetime
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
VERSION = re.compile(r"^\d+\.\d+\.\d+(-[0-9A-Za-z.]+)?$")
UNRELEASED = "## Unreleased\n\n### Added\n\n### Changed\n\n"


def set_version(cargo: str, version: str) -> str:
    """Cargo.toml with the workspace package's version set."""
    out, done, section = [], False, ""
    for line in cargo.splitlines(keepends=True):
        if line.startswith("["):
            section = line.strip()
        if section == "[workspace.package]" and re.match(r'^version\s*=', line) and not done:
            line = f'version = "{version}"\n'
            done = True
        out.append(line)
    if not done:
        raise SystemExit("no version in [workspace.package] of Cargo.toml")
    return "".join(out)


def date_changelog(text: str, version: str, day: str) -> str:
    """The changelog with its Unreleased section named after `version` and a new one above."""
    if f"## {version} " in text or f"## {version}\n" in text:
        raise SystemExit(f"CHANGELOG.md already has a section for {version}")
    i = text.find("## Unreleased")
    if i < 0:
        raise SystemExit("CHANGELOG.md has no '## Unreleased' section")
    end = text.index("\n", i) + 1
    body_start = end
    nxt = text.find("\n## ", body_start)
    body = text[body_start: nxt + 1 if nxt >= 0 else len(text)]
    if not re.search(r"^- ", body, re.M):
        raise SystemExit("the Unreleased section lists nothing")
    # empty headings of the dated section are dropped
    body = re.sub(r"### [^\n]*\n\s*(?=### |\Z)", "", body.strip() + "\n").rstrip() + "\n\n"
    rest = text[nxt + 1:] if nxt >= 0 else ""
    return text[:i] + UNRELEASED + f"## {version} ({day})\n\n" + body + rest


def notes(text: str, version: str) -> str:
    """The body of `version`'s section."""
    m = re.search(rf"^## {re.escape(version)}(?: \([^)]*\))?\n(.*?)(?=^## |\Z)", text, re.M | re.S)
    if not m:
        raise SystemExit(f"CHANGELOG.md has no section for {version}")
    return m.group(1).strip() + "\n"


def test():
    cargo = '[workspace]\nmembers = []\n\n[workspace.package]\nversion = "0.1.0"\nlicense = "x"\n\n[profile.release]\nstrip = "symbols"\n'
    assert 'version = "0.2.0-beta.1"' in set_version(cargo, "0.2.0-beta.1")
    assert set_version(cargo, "1.0.0").count("version") == 1
    log = "# Changelog\n\nIntro.\n\n## Unreleased\n\n### Added\n- A thing.\n\n### Changed\n\n## 0.0.9 (2026-01-01)\n\n### Added\n- Old.\n"
    dated = date_changelog(log, "0.1.0", "2026-11-27")
    assert dated.index("## Unreleased") < dated.index("## 0.1.0 (2026-11-27)") < dated.index("## 0.0.9")
    assert "### Changed\n\n## 0.0.9" not in dated.split("## 0.1.0")[1].split("## 0.0.9")[0] + "## 0.0.9"
    assert notes(dated, "0.1.0") == "### Added\n- A thing.\n"
    assert notes(dated, "0.0.9") == "### Added\n- Old.\n"
    for bad in (lambda: date_changelog(dated, "0.1.0", "x"), lambda: notes(log, "9.9.9"),
                lambda: date_changelog("## Unreleased\n\n### Added\n\n", "1.0.0", "x")):
        try:
            bad()
            raise AssertionError("accepted")
        except SystemExit:
            pass
    assert VERSION.match("0.1.0-beta.1") and not VERSION.match("v0.1.0") and not VERSION.match("0.1")
    print("release.py: checks pass")


def main():
    if len(sys.argv) == 2 and sys.argv[1] == "test":
        return test()
    if len(sys.argv) != 3 or sys.argv[1] not in ("prepare", "notes"):
        raise SystemExit(__doc__)
    cmd, version = sys.argv[1], sys.argv[2].lstrip("v")
    if not VERSION.match(version):
        raise SystemExit(f"'{version}' is not a version like 0.1.0 or 0.1.0-beta.1")
    log_path = os.path.join(ROOT, "CHANGELOG.md")
    log = open(log_path, encoding="utf-8").read()
    if cmd == "notes":
        sys.stdout.write(notes(log, version))
        return
    cargo_path = os.path.join(ROOT, "Cargo.toml")
    cargo = open(cargo_path, encoding="utf-8").read()
    day = datetime.date.today().isoformat()
    new_log = date_changelog(log, version, day)
    open(cargo_path, "w", encoding="utf-8").write(set_version(cargo, version))
    open(log_path, "w", encoding="utf-8").write(new_log)
    print(f"version {version} set; CHANGELOG.md dated {day}. Next: docs/RELEASING.md, step 3.")


if __name__ == "__main__":
    main()
