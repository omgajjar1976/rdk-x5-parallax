#!/usr/bin/env bash
# Build the C++ stereo distance (needs only g++). Run on the machine that will use it: the RDK X5 or a laptop.
set -euo pipefail
cd "$(dirname "$0")/../src/native"
FLAGS=""
[ "$(uname -m)" = aarch64 ] && FLAGS="-mcpu=native"          # uses the Cortex-A55's dot-product instructions
g++ -O3 -std=c++17 -shared -fPIC $FLAGS -o libparallax_stereo.so.new box_disparity.cpp
mv libparallax_stereo.so.new libparallax_stereo.so
echo "built src/native/libparallax_stereo.so"
