#!/usr/bin/env bash
# Applies patches/<submodule>.patch to each submodule. Safe to rerun: a patch that is
# already applied is skipped.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
status=0
for patch in "$root"/patches/*.patch; do
    name=$(basename "$patch" .patch)
    repo="$root/$name"
    if [[ ! -e "$repo/.git" ]]; then
        echo "✗ $name: submodule not checked out (git submodule update --init --recursive)"; status=1; continue
    fi
    if git -C "$repo" apply --reverse --check "$patch" 2>/dev/null; then
        echo "✓ $name: already applied"
    elif git -C "$repo" apply --check "$patch" 2>/dev/null; then
        git -C "$repo" apply "$patch" && echo "✓ $name: applied"
    else
        echo "✗ $name: patch does not apply; check the submodule commit (git submodule status)"; status=1
    fi
done
exit $status
