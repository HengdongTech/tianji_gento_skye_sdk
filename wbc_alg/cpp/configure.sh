#!/usr/bin/env bash
# Example: PY=/path/to/python bash configure.sh /tmp/wbc-build /path/to/wbc_alg
set -eu
src=$(cd "$(dirname "$0")" && pwd)
out=${1:-"$src/build"}
ref=${2:-"$src/.."}
PY=${PY:-python3}
mkdir -p "$out/models"
cp "$ref/urdf/Gento_Skye_wbc.urdf" "$out/models/"
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$ref:${PYTHONPATH:-}" "$PY" "$src/export_collision.py" --out "$out/models"
args=()
if [[ -n "${DAQP_ARCHIVE:-}" ]]; then args+=("-DDAQP_ARCHIVE=$DAQP_ARCHIVE"); fi
cmake -S "$src" -B "$out" -DPython3_EXECUTABLE="$(command -v "$PY")" -DWBC_ROS2="${WBC_ROS2:-OFF}" "${args[@]}"
cmake --build "$out" --parallel "${JOBS:-2}"
