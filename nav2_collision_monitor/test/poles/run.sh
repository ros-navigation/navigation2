#!/usr/bin/env bash
# Copyright 2026 Navigation2 Contributors
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=$(realpath -m "${OUTPUT_DIR:-$PWD/pole-results}")
mkdir -p "$out"
cd "$here"
prefix=${GAZEBO_INSTALL_PREFIX:-/usr}
export GAZEBO_INSTALL_PREFIX="$prefix"
source "$prefix/share/gazebo-11/setup.sh"
lib="$prefix/lib/$(gcc -dumpmachine)"
export LD_LIBRARY_PATH="$lib:$LD_LIBRARY_PATH"
export SDF_PATH="$prefix/share/sdformat9"
export OGRE_RESOURCE_PATH="$lib/OGRE-1.9.0"
export GAZEBO_MASTER_URI="http://127.0.0.1:${POLE_TEST_PORT:-11596}"
export GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
unset DISPLAY
includes=(-I../../include -I"$prefix/include/gazebo-11" -I"$prefix/include"
          -I"$prefix/include/$(gcc -dumpmachine)" -I/usr/include/eigen3 -I/usr/include/ignition/math6)
for dir in "$prefix"/include/{sdformat-9*,ignition/*}; do
    includes+=("-I$dir")
done
g++ -std=c++17 -O1 "${includes[@]}" headless.cpp -L"$lib" -lgazebo -lgazebo_physics \
    -lgazebo_transport -lgazebo_common -lsdformat9 -lgazebo_msgs -lignition-math6 \
    -lboost_system -lboost_thread -lboost_filesystem -lprotobuf -ltbb -lboost_iostreams \
    -lboost_program_options -o "$out/sim"
timeout 60 "$out/sim" "$here/poles.world" "$out/scans.bin" >"$out/trace.csv"
python3 report.py "$out/trace.csv"
if (( $# )) || [[ "${CHECK_BAG:-0}" == 1 ]]; then
    g++ -std=c++17 -O3 -shared -fPIC -I../../include replay.cpp -o "$out/replay.so"
    cd "$out"
    if (( $# )); then
        python3 "$here/replay.py" "$out/replay.so" "$@"
    fi
    if [[ "${CHECK_BAG:-0}" == 1 ]]; then
        python3 "$here/bag_check.py" "$out"
    fi
fi
