#!/usr/bin/env python3
"""Builds the Nurbix web site into site/dist: one page template per page (src/pages), every
page in English (dist/en) and Turkish (dist/tr) from src/strings.json, the shared layout
(src/layout.html) and assets (src/assets), plus the language chooser at the root, robots.txt,
sitemap.xml and latest.json. No framework and no network: Python's standard library only.

    python3 site/build.py            # build into site/dist
    python3 site/build.py --check    # build into a temporary folder and only check

Placeholders: {{t.key}} a string of the page's language, {{site.key}} a value of
src/config.json, {{lang}}, {{other_lang}}, {{page}}, {{root}} (the way back to dist/ from
the page). A string missing in one language, or a placeholder without a value, stops the build.
"""
import html
import json
import os
import re
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "src")
LANGS = ("en", "tr")
PLACEHOLDER = re.compile(r"\{\{\s*([a-z_]+)(?:\.([a-z0-9_]+))?\s*\}\}")


def load(name):
    with open(os.path.join(SRC, name), encoding="utf-8") as f:
        return json.load(f)


def check_strings(strings):
    """Every key in every language, and nothing else."""
    keys = [set(strings[lang]) for lang in LANGS]
    problems = []
    for lang, ks in zip(LANGS, keys):
        for other, oks in zip(LANGS, keys):
            for k in sorted(oks - ks):
                problems.append(f"'{k}' is in {other} but not in {lang}")
    return problems


def fill(text, values, where):
    """`text` with its placeholders replaced; a missing value is an error."""
    def one(m):
        group, key = m.group(1), m.group(2)
        v = values.get(group)
        if isinstance(v, dict):
            v = v.get(key)
        if v is None:
            raise SystemExit(f"{where}: no value for {{{{{group}{'.' + key if key else ''}}}}}")
        return str(v)
    # twice: strings may hold placeholders of their own ({{root}} in a link)
    return PLACEHOLDER.sub(one, PLACEHOLDER.sub(one, text))


def slug(text):
    """An anchor from a heading ("Your first part" -> "your-first-part", Turkish letters too)."""
    t = text.lower().translate(str.maketrans("çğıöşüâî", "cgiosuai"))
    return re.sub(r"[^a-z0-9]+", "-", t).strip("-")


def inline(text):
    """**bold**, `code` and [links](url) of one line, the rest escaped."""
    out, rest = [], text
    pat = re.compile(r"\*\*(.+?)\*\*|`([^`]+)`|\[([^\]]+)\]\(([^)\s]+)\)")
    while rest:
        m = pat.search(rest)
        if not m:
            out.append(html.escape(rest))
            break
        out.append(html.escape(rest[:m.start()]))
        if m.group(1) is not None:
            out.append(f"<strong>{inline(m.group(1))}</strong>")
        elif m.group(2) is not None:
            out.append(f"<code>{html.escape(m.group(2))}</code>")
        else:
            url = m.group(4)
            safe = url if re.match(r"^(https://|#|[a-z0-9_./-]+$)", url) else "#"
            out.append(f'<a href="{html.escape(safe)}">{inline(m.group(3))}</a>')
        rest = rest[m.end():]
    return "".join(out)


def markdown(text, picture=lambda name: name):
    """Markdown as HTML (headings, paragraphs, lists, tables, code, pictures): (html, toc).
    A picture is written ![caption](name); `picture` turns the name into its address."""
    lines = text.splitlines()
    out, toc, i = [], [], 0
    while i < len(lines):
        line = lines[i]
        s = line.strip()
        if not s:
            i += 1
        elif s.startswith("```"):
            j = i + 1
            while j < len(lines) and not lines[j].strip().startswith("```"):
                j += 1
            out.append("<pre><code>" + html.escape("\n".join(lines[i + 1:j])) + "</code></pre>")
            i = j + 1
        elif s.startswith("# "):
            out.append(f"<h1>{inline(s[2:])}</h1>")
            i += 1
        elif re.fullmatch(r"!\[[^\]]*\]\([a-z0-9-]+\)", s):
            m = re.fullmatch(r"!\[([^\]]*)\]\(([a-z0-9-]+)\)", s)
            cap = html.escape(m.group(1))
            out.append(f'<figure><img class="shot" src="{picture(m.group(2))}" alt="{cap}" loading="lazy" '
                       f'width="1360" height="860"><figcaption>{cap}</figcaption></figure>')
            i += 1
        elif s.startswith("## "):
            title = s[3:]
            toc.append((slug(title), title))
            out.append(f'<h2 id="{slug(title)}">{inline(title)}</h2>')
            i += 1
        elif s.startswith("### "):
            out.append(f'<h3 id="{slug(s[4:])}">{inline(s[4:])}</h3>')
            i += 1
        elif s.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                cells = [c.strip() for c in lines[i].strip().strip("|").split("|")]
                if not all(re.fullmatch(r":?-+:?", c) for c in cells):
                    rows.append(cells)
                i += 1
            head, body = rows[0], rows[1:]
            out.append('<table class="req"><thead><tr>' + "".join(f"<th>{inline(c)}</th>" for c in head)
                       + "</tr></thead><tbody>" + "".join(
                           "<tr>" + "".join(f"<td>{inline(c)}</td>" for c in r) + "</tr>" for r in body)
                       + "</tbody></table>")
        elif re.match(r"^(- |\d+\. )", s):
            ordered = bool(re.match(r"^\d+\. ", s))
            items = []
            while i < len(lines) and re.match(r"^(- |\d+\. )", lines[i].strip()):
                items.append(re.sub(r"^(- |\d+\. )", "", lines[i].strip()))
                i += 1
            tag = "ol" if ordered else "ul"
            out.append(f"<{tag}>" + "".join(f"<li>{inline(t)}</li>" for t in items) + f"</{tag}>")
        else:
            para = []
            while i < len(lines) and lines[i].strip() and not re.match(r"^(#|\||- |\d+\. |```|!\[)", lines[i].strip()):
                para.append(lines[i].strip())
                i += 1
            out.append(f"<p>{inline(' '.join(para))}</p>")
    return "\n".join(out), toc


def build(out):
    strings = load("strings.json")
    config = load("config.json")
    problems = check_strings(strings)
    if problems:
        raise SystemExit("strings.json:\n  " + "\n  ".join(problems))
    with open(os.path.join(SRC, "layout.html"), encoding="utf-8") as f:
        layout = f.read()
    pages = sorted(p[:-5] for p in os.listdir(os.path.join(SRC, "pages")) if p.endswith(".html"))
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(out)
    shutil.copytree(os.path.join(SRC, "assets"), os.path.join(out, "assets"))
    domain = (config.get("domain") or "").rstrip("/")
    site = dict(config)
    site["domain"] = domain or "https://nurbix.example"
    for lang in LANGS:
        other = [l for l in LANGS if l != lang][0]
        os.makedirs(os.path.join(out, lang))
        for page in pages:
            with open(os.path.join(SRC, "pages", page + ".html"), encoding="utf-8") as f:
                body = f.read()
            t = strings[lang]
            values = {"t": t, "site": site, "lang": lang, "other_lang": other, "page": page,
                      "root": "..", "title": t.get(f"{page}_title", t["site_name"]),
                      "description": t.get(f"{page}_description", t["tagline"])}
            if page in ("guide", "tutorials", "roadmap"):
                # the user guide (the same text the program shows) and the tutorials:
                # docs/guide/<lang>.md and docs/tutorials/<lang>.md
                with open(os.path.join(HERE, "..", "docs", page, f"{lang}.md"), encoding="utf-8") as f:
                    text = f.read()
                # the page's own heading shows the title: the document's first heading is left out
                text = re.sub(r"\A# [^\n]*\n+", "", text)
                body_html, toc = markdown(text, lambda n, lang=lang: f"../assets/img/{lang}/{n}.webp")
                for pic in re.findall(r'src="\.\./assets/img/[a-z]+/([a-z0-9-]+)\.webp"', body_html):
                    if not os.path.exists(os.path.join(SRC, "assets", "img", lang, pic + ".webp")):
                        raise SystemExit(f"docs/{page}/{lang}.md: no picture '{pic}' (scripts/site_images.py)")
                values["guide"] = body_html.replace("{{", "&#123;&#123;")
                values["toc"] = "".join(f'<a href="#{a}">{html.escape(title)}</a>' for a, title in toc)
            content = fill(body, values, f"{lang}/{page}")
            values["content"] = content
            text = fill(layout, values, f"layout ({lang}/{page})")
            with open(os.path.join(out, lang, page + ".html"), "w", encoding="utf-8") as f:
                f.write(text)
    # the root: the visitor's language (Turkish browsers to /tr/), English without a script
    with open(os.path.join(out, "index.html"), "w", encoding="utf-8") as f:
        f.write("""<!doctype html><html lang="en"><head><meta charset="utf-8">
<title>Nurbix</title><meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="alternate" hreflang="en" href="en/index.html"><link rel="alternate" hreflang="tr" href="tr/index.html">
<script>location.replace((navigator.languages||[navigator.language||'en']).some(function(l){return /^tr/i.test(l)})?'tr/index.html':'en/index.html');</script>
<meta http-equiv="refresh" content="1; url=en/index.html"></head>
<body><p><a href="en/index.html">Nurbix (English)</a> · <a href="tr/index.html">Nurbix (Türkçe)</a></p></body></html>
""")
    with open(os.path.join(out, "robots.txt"), "w") as f:
        f.write(f"User-agent: *\nAllow: /\nSitemap: {site['domain']}/sitemap.xml\n")
    with open(os.path.join(out, "sitemap.xml"), "w") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9">\n')
        for lang in LANGS:
            for page in pages:
                f.write(f"  <url><loc>{html.escape(site['domain'])}/{lang}/{page}.html</loc></url>\n")
        f.write("</urlset>\n")
    # the licence and the third-party notices, as plain text beside the pages
    repo = os.path.join(HERE, "..")
    shutil.copy(os.path.join(repo, "LICENSE"), os.path.join(out, "license.txt"))
    shutil.copy(os.path.join(repo, "THIRD-PARTY-NOTICES.txt"), os.path.join(out, "third-party-notices.txt"))
    latest = os.path.join(HERE, "latest.json")
    if os.path.exists(latest):
        shutil.copy(latest, os.path.join(out, "latest.json"))
    return pages


def main():
    if "--check" in sys.argv:
        with tempfile.TemporaryDirectory() as d:
            pages = build(os.path.join(d, "dist"))
        print(f"site: {len(pages)} pages x {len(LANGS)} languages build cleanly")
        return
    pages = build(os.path.join(HERE, "dist"))
    print(f"site built into site/dist: {len(pages)} pages x {len(LANGS)} languages")


if __name__ == "__main__":
    main()
