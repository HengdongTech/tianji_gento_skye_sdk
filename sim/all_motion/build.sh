#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
B="$PWD/wbc_alg/cpp/build"
D="$PWD/sim/out/all_motion"
S="${1:-$D/frozen}"
MJ=$("$B/.venv/bin/python" -B -c 'from pathlib import Path; import mujoco; print(Path(mujoco.__file__).parent)')
c++ -std=c++17 -O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$S" -I/usr/include/eigen3 -I"$MJ/include" \
  sim/all_motion/score.cpp "$B/libskye.a" "$B/libdaqp.a" "$MJ"/libmujoco.so.* -Wl,-rpath,"$MJ" -o "$D/score"
c++ -std=c++17 -O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$S" -I/usr/include/eigen3 -I"$MJ/include" \
  sim/all_motion/stream.cpp "$B/libskye.a" "$B/libdaqp.a" "$MJ"/libmujoco.so.* -Wl,-rpath,"$MJ" \
  -lhdf5_serial_cpp -lhdf5_serial -o "$D/stream"
