#!/usr/bin/env bash
# The public repository's tree: the files tracked at HEAD (no untracked or ignored files, no
# history) in a fresh git repository with one commit, ready to push to a new, empty public
# repository. The private repository is not touched and stays the archive.
#
#   scripts/public_export.sh <out-dir> [message]
#
# Given the public repository's own clone instead (a git repository), its files are replaced
# by HEAD's tracked tree and the difference is committed on top, as one plain commit: later
# releases go public the same way, without the private history.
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

update=0
if [ -d "$out/.git" ]; then
    update=1
    if [ -n "$(git -C "$out" status --porcelain)" ]; then
        echo "$out has uncommitted changes" >&2
        exit 1
    fi
elif [ -e "$out" ] && [ -n "$(ls -A "$out" 2>/dev/null)" ]; then
    echo "$out exists and is not empty (and is no git repository): give a new directory" >&2
    exit 1
fi
if [ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]; then
    echo "uncommitted changes: commit them first (the export takes HEAD)" >&2
    exit 1
fi
mkdir -p "$out"
if [ "$update" = 1 ]; then
    # the old tree out (tracked files only: the clone's .git stays), HEAD's in
    git -C "$out" rm -r -q --ignore-unmatch .
fi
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
    echo "export stopped: fix the above (the tree is left in $out to look at; in a clone," >&2
    echo "git checkout HEAD -- . && git clean -fd puts it back)" >&2
    exit 1
fi

cd "$out"
if [ "$update" = 0 ]; then
    git init -q -b master
fi
git add -A
if git diff --cached --quiet 2>/dev/null && [ "$update" = 1 ]; then
    echo "$out: nothing changed"
    exit 0
fi
GIT_AUTHOR_NAME=$name GIT_AUTHOR_EMAIL=$email GIT_COMMITTER_NAME=$name GIT_COMMITTER_EMAIL=$email \
    git commit -q -m "$msg"
echo "$out: committed, $(git ls-files | wc -l) files, author $name <$email>"
if [ "$update" = 1 ]; then
    echo "next: cd $out && git push"
else
    echo "next: cd $out && git remote add origin <public-url> && git push -u origin master"
fi
