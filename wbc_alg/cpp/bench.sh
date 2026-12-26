#!/usr/bin/env bash
# Only the non-ROS executable. No controller mode change or robot I/O.
set -eu
if [[ $# != 2 ]]; then echo "Usage: bash bench.sh BUILD_DIR EPISODE" >&2; exit 64; fi
build=$1
ep=$2
out=$(mktemp -d "$build/bench.XXXXXXXX")
echo "CSV and summaries: $out"
status=0
options=()
if [[ -n "${SPIN_US:-}" ]]; then options+=(--spin-us "$SPIN_US"); fi
for mode in raw filter collision both; do
  flags=()
  case "$mode" in
    filter) flags=(--filter);;
    collision) flags=(--collision);;
    both) flags=(--filter --collision);;
  esac
  r=0
  "$build/wbc_replay" "$ep" --model "$build/models" --speed 0.5 --seconds 10 \
    "${options[@]}" "${flags[@]}" --log "$out/$mode.csv" >"$out/$mode.txt" 2>&1 || r=$?
  echo "$mode exit=$r"
  cat "$out/$mode.txt"
  if [[ $r != 0 ]]; then status=1; fi
done
exit "$status"
