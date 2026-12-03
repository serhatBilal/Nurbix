#!/bin/sh
# The pre-release quality pass (docs/RELEASING.md, step 3), run on a machine with a display:
#   sh scripts/qa.sh [output dir]          (after cargo build --release -p nurbix)
#
# 1. every demo scene twice, Turkish on the dark theme and English on the light one: the
#    program must open, draw and close (a screenshot), with no panic and no ERROR in its log;
# 2. contact sheets of the screenshots, to look over for clipped or untranslated text;
# 3. every file of the STEP/IGES corpus read by `nurbix info` without a crash;
# 4. a project saved, reopened and converted under a folder with Turkish letters and spaces;
# 5. the smallest window (800x500) and a 150 % interface scale.
# It ends with the list of failures (none: exit 0).
set -u
repo=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$repo/target/qa}
bin=$repo/target/release/nurbix
corpus=${NURBIX_CORPUS:-$HOME/Projects/nurbix_probes/corpus}
rm -rf "$out"; mkdir -p "$out/shots"
fail=$out/failures.txt; : > "$fail"

demos=$(grep -o 'Some("[a-z0-9-]*")' "$repo/crates/app/src/app.rs" | sed 's/Some("//;s/")//' | sort -u)
n=0
run() { # demo lang theme [extra args...]
    d=$1; lang=$2; theme=$3; shift 3
    prefs=$out/prefs-$d-$lang; mkdir -p "$prefs"
    shot=$out/shots/$d.$lang.$theme.png
    NURBIX_PREFS=$prefs/prefs.json timeout 120 "$bin" --demo "$d" --screenshot "$shot" \
        --lang "$lang" --theme "$theme" "$@" > "$prefs/stdout.txt" 2> "$prefs/stderr.txt"
    code=$?
    [ -s "$shot" ] || echo "demo $d ($lang, $theme): no screenshot (exit $code)" >> "$fail"
    grep -q "panicked" "$prefs/stderr.txt" && echo "demo $d ($lang, $theme): panic: $(grep -m1 -A1 panicked "$prefs/stderr.txt" | tr '\n' ' ')" >> "$fail"
    if [ -f "$prefs/logs/nurbix.log" ] && grep -q " ERROR " "$prefs/logs/nurbix.log"; then
        echo "demo $d ($lang, $theme): $(grep -m1 ' ERROR ' "$prefs/logs/nurbix.log")" >> "$fail"
    fi
    n=$((n + 1))
}
for d in $demos; do
    run "$d" tr dark
    run "$d" en light
done
echo "demos: $n runs"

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

# the corpus
m=0
if [ -d "$corpus" ]; then
    find "$corpus" -type f \( -iname '*.step' -o -iname '*.stp' -o -iname '*.igs' -o -iname '*.iges' \) | sort > "$out/corpus.txt"
    while IFS= read -r f; do
        timeout 300 "$bin" info "$f" > /dev/null 2> "$out/info-err.txt"
        code=$?
        if [ $code -ge 124 ] || grep -q panicked "$out/info-err.txt"; then
            echo "info $(basename "$f"): exit $code $(grep -m1 -A1 panicked "$out/info-err.txt" | tr '\n' ' ')" >> "$fail"
        fi
        m=$((m + 1))
    done < "$out/corpus.txt"
fi
echo "corpus: $m files"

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
