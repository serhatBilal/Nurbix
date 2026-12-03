#!/usr/bin/env bash
# The public repository's tree: the files tracked at HEAD (no untracked or ignored files, no
# history) in a fresh git repository with one commit, ready to push to a new, empty public
# repository. The private repository is not touched and stays the archive.
#
#   scripts/public_export.sh <out-dir> [message]
#
# The commit's author is NURBIX_PUBLIC_NAME / NURBIX_PUBLIC_EMAIL (default: the GitHub noreply
# address, so no private e-mail goes public). Before writing it the tree is checked for things
# that must not go public: secrets, private keys, e-mail addresses other than the known ones.
# Then, by hand:  cd <out-dir> && git remote add origin <public-url> && git push -u origin master
set -euo pipefail
out=${1:?usage: scripts/public_export.sh <out-dir> [message]}
msg=${2:-"Nurbix: first public release under the GNU GPL, version 3 or later"}
name=${NURBIX_PUBLIC_NAME:-Serhat Bilal}
email=${NURBIX_PUBLIC_EMAIL:-62702297+serhatBilal@users.noreply.github.com}
repo=$(cd "$(dirname "$0")/.." && pwd)

if [ -e "$out" ] && [ -n "$(ls -A "$out" 2>/dev/null)" ]; then
    echo "$out exists and is not empty: give a new directory" >&2
    exit 1
fi
if [ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]; then
    echo "uncommitted changes: commit them first (the export takes HEAD)" >&2
    exit 1
fi
mkdir -p "$out"
git -C "$repo" archive --format=tar HEAD | tar -x -C "$out"

# checks: nothing secret, no private e-mail, no session links
bad=0
check() { # <what> <extended regex>
    local hits
    hits=$(grep -rInE "$2" "$out" --exclude-dir=.git --exclude=public_export.sh | cut -c1-160 || true)
    if [ -n "$hits" ]; then
        echo "== $1:" >&2
        echo "$hits" >&2
        bad=1
    fi
}
check "tokens or keys" 'ghp_[A-Za-z0-9]{20}|github_pat_|sk-[A-Za-z0-9]{20}|AKIA[0-9A-Z]{16}|BEGIN [A-Z ]*PRIVATE KEY|xox[bp]-'
check "session links" 'claude\.ai/code/session|Claude-Session:'
emails=$(grep -rIhoE '[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[a-z]{2,}' "$out" --exclude-dir=.git \
    --exclude=THIRD-PARTY-NOTICES.txt --exclude-dir=licenses | sort -u |
    grep -vE '@(nurbix\.example|example\.(com|org)|users\.noreply\.github\.com)$|^git@github\.com$' || true)
if [ -n "$emails" ]; then
    echo "== e-mail addresses (allow them here if they are meant to be public):" >&2
    echo "$emails" >&2
    bad=1
fi
if [ "$bad" != 0 ]; then
    echo "export stopped: fix the above (the tree is left in $out to look at)" >&2
    exit 1
fi

cd "$out"
git init -q -b master
git add -A
GIT_AUTHOR_NAME=$name GIT_AUTHOR_EMAIL=$email GIT_COMMITTER_NAME=$name GIT_COMMITTER_EMAIL=$email \
    git commit -q -m "$msg"
echo "$out: one commit, $(git ls-files | wc -l) files, author $name <$email>"
echo "next: cd $out && git remote add origin <public-url> && git push -u origin master"
