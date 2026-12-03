# The Nurbix web site

A static site in English and Turkish, built by `site/build.py` with Python's standard library
only (no framework, no npm). It sets no cookies and loads nothing from other sites.

- `src/pages/*.html`: one template per page; `{{t.key}}` texts come from `src/strings.json`
  (every key in both languages, or the build stops).
- `src/layout.html`: the frame of every page; `src/assets`: stylesheet, script, pictures.
- Fonts are served with the site: Inter and JetBrains Mono (variable woff2, Latin and Latin
  Extended for Turkish) in `src/assets/fonts`, under the SIL Open Font License (`OFL-*.txt`
  beside them).
- The hero's line art (`src/assets/img/surface.svg`, a NURBS surface and its control net) is
  drawn by `python3 scripts/site_art.py`.
- The look: dark by default, light when the system asks for it or the visitor switches (kept
  in the browser's storage). Animations stop when the system asks for reduced motion; without
  JavaScript every section and panel is shown.
- `src/config.json`: the domain (unset until bought) and the support address.
- Pictures are taken from the program: `python3 scripts/site_images.py` (after
  `cargo build --release -p nurbix`).
- `latest.json` (written at each release, item 151) lists the release's files; the download
  page reads it, and shows "coming soon" while there is none.

```sh
python3 site/build.py                 # into site/dist
cd site/dist && python3 -m http.server 8765   # look at it on http://127.0.0.1:8765
```
