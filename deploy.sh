#!/usr/bin/env bash
# Copy what the board needs from the committed tree (no .git) and record the revisions there.
#   ./deploy.sh [ssh host, default rdk] [folder in the board's home, default parallax]
set -euo pipefail
cd "$(dirname "$0")"
[ -z "$(git status --porcelain)" ] || { echo "uncommitted changes: commit first"; exit 1; }
HOST=${1:-rdk} DIR=${2:-parallax}
tmp=$(mktemp -d); git archive HEAD src launch config tests tools LICENSE | tar -x -C "$tmp"
git log --format='%h %s' > "$tmp/.revisions"
rsync -a --delete "$tmp/" "$HOST:~/$DIR/"
rm -rf "$tmp"
ssh "$HOST" "~/$DIR/tools/build_native.sh" || echo "C++ stereo not built: the Python version will be used"
echo "deployed $(git log -1 --format=%h) to $HOST:~/$DIR"
