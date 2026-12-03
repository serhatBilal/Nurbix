#!/bin/sh
# Builds the Python module and runs its checks and examples:  crates/py/tests/run.sh
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
cargo build --release -p nurbix-py --manifest-path "$root/Cargo.toml"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cp "$root/target/release/libnurbix.so" "$out/nurbix.abi3.so"
PYTHONPATH="$out" python3 "$here/test_api.py"
for example in "$here"/../examples/*.py; do
    (cd "$out" && PYTHONPATH="$out" python3 "$example")
done
