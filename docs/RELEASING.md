# Release checklist

Every release goes through these steps. Version names follow
[Semantic Versioning](https://semver.org): the first public release is `0.1.0-beta.1`, its
fixes `0.1.0-beta.2`, … A version with a hyphen is published on GitHub as a pre-release.

## From a merged change to the users
Merging a pull request into `master` changes the source only: nobody's program hears of it.
Users are told of a new version (Help ▸ About and the chip on the ribbon, at most once a
day) only when a release is **published** here, by the tag in step 4. The program follows
its channel: a release (`0.2.0`) is told only of newer releases, a pre-release
(`0.2.0-beta.1`) also of newer pre-releases. So:

- merge pull requests whenever they are ready (CI must pass, the contributor licence
  agreement line must be in the description, see CONTRIBUTING.md), each with a line under
  "Unreleased" in `CHANGELOG.md`;
- release when there is something worth it: a fix release for a bad bug at once, otherwise
  a batch of changes (for a beta, every week or two);
- every release goes through the steps below; a broken one is fixed by the next version,
  never by moving a tag.

## 1. Preparation
- [ ] `master` is clean and up to date: `git status`, `git pull`.
- [ ] If dependencies changed, the third-party notices: `python3 scripts/notices.py`
      (CI checks them with `--check` and fails when they are stale).
- [ ] If the demos changed, the sample projects: `cargo build --release -p nurbix && sh scripts/samples.sh`.
- [ ] The "Unreleased" section of `CHANGELOG.md` tells what changed in this release, correctly
      and readably (in the user's words; a short "highlights" paragraph on top if needed).

## 2. Version number and date
```sh
python3 scripts/release.py prepare 0.1.0-beta.1
```
This writes the version into Cargo.toml, turns "Unreleased" in the changelog into
`## 0.1.0-beta.1 (date)` and opens a new, empty "Unreleased" above it.

## 3. Checks (locally)
- [ ] `cargo fmt --all -- --check`
- [ ] `cargo clippy --workspace --all-targets -- -D warnings`
- [ ] `cargo test --workspace --release`
- [ ] `sh crates/py/tests/run.sh` (the Python module)
- [ ] Does `python3 scripts/release.py notes 0.1.0-beta.1` read well?
- [ ] Quality pass: `sh scripts/qa.sh` (every demo in both languages and both themes, the file
      corpus, paths with Turkish letters, the smallest window, a large interface scale; exit 0
      when nothing failed). Then look over the contact sheets `target/qa/sheet-*.png` for
      clipped, overflowing or untranslated text.

## 4. Tag and build
```sh
git commit -am "Release 0.1.0-beta.1"
git tag v0.1.0-beta.1
git push origin master v0.1.0-beta.1
```
The tag starts `.github/workflows/release.yml`: it builds Linux (a binary on an Ubuntu 22.04
baseline and an AppImage), Windows (a portable zip and an installer) and macOS (a universal
`.app`) and the Python module's wheels for the three systems, writes a `.sha256` digest of every file and publishes the release with its text from
the changelog.

## 5. Before announcing
- [ ] **VirusTotal:** when the repository has a `VT_API_KEY` secret the workflow submits every
      package and writes the report links; otherwise upload the files to virustotal.com by
      hand. A false alarm from one or two scanners is usual for unsigned programs; if most of
      them flag a file, look into it first (and report the false alarm to the vendor if need be).
- [ ] **Try it on real machines** (at least): Windows 10 or 11 (installer and zip), macOS
      (Apple Silicon and, if possible, Intel), Ubuntu 22.04 or 24.04 (AppImage). On each: start,
      the welcome card, opening a sample, saving and reopening, STEP import and export,
      Help ▸ User guide.
- [ ] If something is broken: fix it and start again from step 2 with `0.1.0-beta.2`.

## 6. After the release
- [ ] Watch the issues and crash reports; make a quick fix release when needed.
