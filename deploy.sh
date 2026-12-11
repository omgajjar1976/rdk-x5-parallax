#!/usr/bin/env bash
# Copy what the board needs from the committed tree (no .git) and record the revisions there.
#   ./deploy.sh [ssh host, default rdk] [folder in the board's home, default parallax]
# CPP=1 also copies and builds the C++ car code (cpp/).
set -euo pipefail
cd "$(dirname "$0")"
[ -z "$(git status --porcelain)" ] || { echo "uncommitted changes: commit first"; exit 1; }
HOST=${1:-rdk} DIR=${2:-parallax}
tmp=$(mktemp -d); git archive HEAD src cpp launch config tests tools LICENSE | tar -x -C "$tmp"
git log --format='%h %s' > "$tmp/.revisions"
# git archive stamps every file with the commit's time, so by time everything looks changed and the board recompiles all of
# the C++ (14 min) for any commit. Compare by content (--checksum) and do NOT copy times (no -t: with it rsync gives the
# unchanged files the new time too): only files that really changed are replaced, and get a new time.
rsync -rlpgoD --checksum --delete --exclude cpp_build "$tmp/" "$HOST:~/$DIR/"
rm -rf "$tmp"
ssh "$HOST" "~/$DIR/tools/build_native.sh" || echo "C++ stereo not built: the Python version will be used"
if [ -n "${CPP:-}" ]; then
  # the JSON header library: the board's own, or a copy of this machine's
  ssh "$HOST" "test -f /usr/include/nlohmann/json.hpp" || {
    ssh "$HOST" "mkdir -p ~/$DIR/cpp/third_party" && rsync -a /usr/include/nlohmann "$HOST:~/$DIR/cpp/third_party/"; }
  ssh "$HOST" "~/$DIR/tools/build_cpp.sh"
fi
# LANE_BIN=<file.bin>: also copy the lane-line model (built by tools/lane_model; not in the repository). Only one that passes
# tools/lane_model/check_quantized.py: without a model the board takes the lane from paint.
if [ -n "${LANE_BIN:-}" ]; then ssh "$HOST" "mkdir -p ~/parallax_models" && rsync -a --checksum "$LANE_BIN" "$HOST:~/parallax_models/lanelines_bayese_320x176_nv12.bin"; fi
echo "deployed $(git log -1 --format=%h) to $HOST:~/$DIR"
