#!/usr/bin/env bash
# Usage: PY=/path/to/python bash check.sh BUILD_DIR EPISODE [REFERENCE_DIR]
set -eu
src=$(cd "$(dirname "$0")" && pwd)
b=${1:?build directory required}
ep=${2:?HDF5 episode required}
ref=${3:-"$src/.."}
PY=${PY:-python3}
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$ref:${PYTHONPATH:-}"
"$b/test_control" "$b/models" "$ep"
"$PY" "$src/test_episode.py" --exe "$b/wbc_replay" --model "$b/models"
"$PY" "$src/test_collision_cpp.py" --exe "$b/collision_probe" --model "$b/models" --samples 1500
"$PY" "$src/test_replay.py" --exe "$b/wbc_replay" --model "$b/models" --episode "$ep"
"$PY" "$src/test_solver_cpp.py" --exe "$b/solver_probe" --model "$b/models" --episode "$ep"
if [[ -n "${INITIAL_CSV:-}" ]]; then
    initial=(--initial-csv "$INITIAL_CSV")
else
    echo "No INITIAL_CSV supplied. Using the episode's first pose for synthetic clearance tests."
    initial=(--episode "$ep")
fi
"$PY" "$src/test_clearance.py" --exe "$b/solver_probe" --model "$b/models" "${initial[@]}" --jobs "${JOBS:-2}"
