#!/bin/sh
# Regenerates the built-in sample projects (assets/samples/*.nbx) from the app's demo scenes.
# Names are written in English (--lang en) so a sample reads the same in either interface.
#   sh scripts/samples.sh   (after cargo build --release -p nurbix)
set -e
repo=${1:-$(cd "$(dirname "$0")/.." && pwd)}
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
cd "$repo"
for pair in boolean:drilled-block fillet:rounded-box helix:spring rib:ribbed-bracket \
            plastic:plastic-case sheet-metal:sheet-metal mates:assembly family:hex-bolt; do
    demo=${pair%%:*}; name=${pair##*:}
    NURBIX_PREFS="$tmp/prefs.json" NURBIX_SAVE="assets/samples/$name.nbx" \
        timeout 90 ./target/release/nurbix --demo "$demo" --screenshot "$tmp/shot.png" --lang en >/dev/null 2>&1
    echo "$name: $(stat -c %s "assets/samples/$name.nbx") bytes"
done
