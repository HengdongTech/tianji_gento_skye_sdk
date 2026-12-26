#!/usr/bin/env bash
# PC only. Build without ROS and compare against mock feedback in a fresh directory.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(bash "$here/prepare.sh")
echo "Reach570 offline workspace  $root"
PY=$(command -v "${PY:-python3}")
export PY PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$root/wbc_alg:$root/scripts/tcp_ik${PYTHONPATH:+:$PYTHONPATH}"
export WBC_ROS2=OFF
b="$root/build"
cpp="$root/wbc_alg/cpp"
bash "$cpp/configure.sh" "$b" "$root/wbc_alg"
"$b/test_control" --tracking-only
for name in flip71 000049 000001; do
    for speed in 1 0.25; do
        args=()
        if [[ $speed == 1 ]]; then args=(--speed 1); fi
        run="$root/output/$name-$speed"
        mkdir -p "$run"
        (cd "$run" && "$b/reach_online_check" "$root" "$name" --verify "$b/models" "${args[@]}")
        grep -q 'reason=completed' "$run/result.txt"
        "$PY" "$root/wbc_alg/report_online.py" "$run" | tee "$run/report.txt"
    done
    "$PY" "$cpp/test_online.py" --root "$root" --models "$b/models" \
        --exe "$b/reach_online_check" --full --name "$name" | tee "$root/output/fault-$name-1.log"
done
echo "Passed 6 simulated replays and 18 fault cases. Logs  $root/output"
