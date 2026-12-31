#!/bin/sh
# The pre-release quality pass (docs/RELEASING.md, step 3), run on a machine with a display:
#   sh scripts/qa.sh [output dir]          (after cargo build --release -p nurbix)
#
# 1. every demo scene twice, Turkish on the dark theme and English on the light one: the
#    program must open, draw and close (a screenshot), with no panic and no ERROR in its log,
#    and nothing in its side panel may be cut off at the right;
# 2. contact sheets of the screenshots, to look over for clipped or untranslated text;
# 3. every file of the STEP/IGES corpus read by `nurbix info` without a crash;
# 4. a project saved, reopened and converted under a folder with Turkish letters and spaces;
# 5. the smallest window (800x500) and a 150 % interface scale.
# It ends with the list of failures (none: exit 0).
set -u
# A Wayland compositor gives a covered window no frames to draw, and these windows cover each
# other: through X11, where there is one, every window draws.
[ -n "${DISPLAY:-}" ] && export WAYLAND_DISPLAY=
export NURBIX_PANEL_CHECK=1
repo=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$repo/target/qa}
bin=$repo/target/release/nurbix
corpus=${NURBIX_CORPUS:-$HOME/Projects/nurbix_probes/corpus}
rm -rf "$out"; mkdir -p "$out/shots"
fail=$out/failures.txt; : > "$fail"

demos=$(grep -o '(_, Some("[a-z0-9-]*"))' "$repo/crates/app/src/app/demos.rs" | sed 's/.*Some("//;s/"))//' | sort -u)
found=$(echo "$demos" | wc -w)
[ "$found" -ge 50 ] || echo "only $found demo scenes found in the source: is the list elsewhere now?" >> "$fail"
# those that go by the beginning of their name, which the list above does not hold
demos="$demos sample-gear-reducer sample-mouse reducer-open reducer-motion reducer-strength
    job job-part job-under job-round-play job-lean-play job-lean-op lathe lathe-back lathe-play
    mechanism mechanism-crank linkage-study gears gears-ring gears-rack gears-bevel gears-worm element
    lesson-0 lesson-1 lesson-2 lesson-3 lesson-4 lesson-5 lesson-6 components sweep-along-ui trim-both-ui"
found=$(echo "$demos" | wc -w)
# at once: a scene is drawn mostly on the graphics card, a file read on one core
views=3; readers=6
run() { # demo lang theme [extra args...]
    d=$1; lang=$2; theme=$3; shift 3
    prefs=$out/prefs-$d-$lang; mkdir -p "$prefs"
    shot=$out/shots/$d.$lang.$theme.png
    NURBIX_PREFS=$prefs/prefs.json timeout 120 "$bin" --demo "$d" --screenshot "$shot" \
        --lang "$lang" --theme "$theme" "$@" > "$prefs/stdout.txt" 2> "$prefs/stderr.txt"
    code=$?
    [ -s "$shot" ] || echo "demo $d ($lang, $theme): no screenshot (exit $code)" >> "$fail"
    grep -q "panicked" "$prefs/stderr.txt" && echo "demo $d ($lang, $theme): panic: $(grep -m1 -A1 panicked "$prefs/stderr.txt" | tr '\n' ' ')" >> "$fail"
    wide=$(grep "panel too wide" "$prefs/stderr.txt" | sort | uniq -c | awk '$1 > 1' | head -1)
    [ -n "$wide" ] && echo "demo $d ($lang, $theme):$wide" >> "$fail"
    if [ -f "$prefs/logs/nurbix.log" ] && grep -q " ERROR " "$prefs/logs/nurbix.log"; then
        echo "demo $d ($lang, $theme): $(grep -m1 ' ERROR ' "$prefs/logs/nurbix.log")" >> "$fail"
    fi
}
batch() { # how many at once: waits while that many run
    k=$((k + 1)); [ $((k % $1)) -eq 0 ] && wait
}
# the scenes and the files at the same time
(
    k=0
    for d in $demos; do
        run "$d" tr dark & batch $views
        run "$d" en light & batch $views
    done
    wait
) &
scenes=$!

# the corpus
m=0
if [ -d "$corpus" ]; then
    find "$corpus" -type f \( -iname '*.step' -o -iname '*.stp' -o -iname '*.igs' -o -iname '*.iges' \) | sort > "$out/corpus.txt"
    export bin out fail
    tr '\n' '\0' < "$out/corpus.txt" | xargs -0 -P $readers -I{} sh -c '
        err=$(mktemp "$out/info.XXXXXX")
        timeout 300 "$bin" info "$1" > /dev/null 2> "$err"
        code=$?
        if [ $code -ge 124 ] || grep -q panicked "$err"; then
            echo "info $(basename "$1"): exit $code $(grep -m1 -A1 panicked "$err" | tr "\n" " ")" >> "$fail"
        fi
        rm -f "$err"' sh {}
    m=$(wc -l < "$out/corpus.txt")
fi
echo "corpus: $m files"
wait $scenes
echo "demos: $(ls "$out/shots" | wc -l) pictures of $((2 * found))"

# contact sheets, 12 shots each
python3 - "$out/shots" "$out" <<'EOF'
import os, sys
from PIL import Image, ImageDraw
shots, out = sys.argv[1], sys.argv[2]
files = sorted(f for f in os.listdir(shots) if f.endswith(".png"))
W, H = 450, 285
for k in range(0, len(files), 12):
    sheet = Image.new("RGB", (W * 3, H * 4), (20, 20, 20))
    for i, f in enumerate(files[k:k + 12]):
        im = Image.open(os.path.join(shots, f)).convert("RGB")
        im.thumbnail((W, H - 14))
        x, y = (i % 3) * W, (i // 3) * H
        sheet.paste(im, (x, y + 14))
        ImageDraw.Draw(sheet).text((x + 4, y + 1), f, fill=(255, 220, 0))
    sheet.save(os.path.join(out, f"sheet-{k // 12:02d}.png"))
print(f"contact sheets: {(len(files) + 11) // 12}")
EOF

# Turkish letters and spaces in folder and file names
odd="$out/Şekil ve Çizim klasörü/ığüşöç İĞÜŞÖÇ"
mkdir -p "$odd"
if "$bin" convert "$repo/assets/samples/rounded-box.nbx" "$odd/kutu modeli.step" > /dev/null 2>&1 \
   && "$bin" convert "$odd/kutu modeli.step" "$odd/kutu modeli.nbx" > /dev/null 2>&1 \
   && "$bin" convert "$odd/kutu modeli.nbx" "$odd/kutu modeli.stl" > /dev/null 2>&1 \
   && [ -s "$odd/kutu modeli.stl" ]; then
    echo "odd paths: ok"
else
    echo "paths with Turkish letters and spaces: a convert failed" >> "$fail"
fi
NURBIX_PREFS="$odd/ayarlar/prefs.json" timeout 120 "$bin" --demo fillet \
    --screenshot "$odd/görüntü.png" > /dev/null 2>&1
[ -s "$odd/görüntü.png" ] || echo "a screenshot into a folder with Turkish letters failed" >> "$fail"

# the smallest window and a large interface scale
run welcome tr dark --size 800x500
cp "$out/shots/welcome.tr.dark.png" "$out/small-window.png" 2>/dev/null
mkdir -p "$out/scaled"; printf '{"scale": 1.5}' > "$out/scaled/prefs.json"
NURBIX_PREFS=$out/scaled/prefs.json timeout 120 "$bin" --demo fillet --screenshot "$out/scale-150.png" --lang tr > /dev/null 2>&1
[ -s "$out/scale-150.png" ] || echo "150 % scale: no screenshot" >> "$fail"

echo
if [ -s "$fail" ]; then
    echo "FAILURES ($(wc -l < "$fail")):"; cat "$fail"; exit 1
fi
echo "all checks passed; contact sheets in $out"
