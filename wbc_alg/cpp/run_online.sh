#!/usr/bin/env bash
# Orin installation: ~/Projects/tcp_ik_replay/reach570/online.sh
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source ./env.sh
set -u
usage() {
    echo '用法 bash online.sh {flip71|000049|000001} [--observe|--execute|--last|--verify|--clock] [--speed 1|0.25]' >&2
    exit 2
}
id=${1:-}
[[ "$id" =~ ^(flip71|000049|000001)$ ]] || usage
shift
mode=
speed=
while (( $# )); do
    case "$1" in
        --verify|--clock|--observe|--execute|--last) [[ -z "$mode" ]] || usage; mode=$1; shift ;;
        --speed) [[ $# -ge 2 && -z "$speed" && -n "$2" ]] || usage; speed=$2; shift 2 ;;
        *) usage ;;
    esac
done
mode=${mode:---verify}
root="$ROOT570"
prefix=$id
opts=()
case "${speed:-0.25}" in
    1|1.0)
        root="$ROOT570/fullspeed-v2"
        prefix="${id}-1x"
        opts=(--speed 1)
        export PYTHONPATH="$root/wbc_alg:$PYTHONPATH"
        ;;
    0.25|.25) ;;
    *) usage ;;
esac
models="$ROOT570/../wbc_22701ff/native/build/models"
case "$mode" in
    --last)
        log=$(find "$ROOT570/online_logs" -name result.txt -path "*/$prefix.*/result.txt" -printf '%T@ %h\n' | sort -rn | sed -n '1s/^[^ ]* //p')
        [[ -n "$log" ]] || { echo "没有 $prefix 的在线真机记录"; exit 1; }
        echo "$log"
        cat "$log/result.txt"
        exec "$PY" "$root/wbc_alg/report_online.py" "$log"
        ;;
    --verify|--clock)
        exe="$root/build/reach_online_check"
        dir=$(mktemp -d "$ROOT570/online_tests/$prefix.XXXXXXXX")
        ;;
    --observe)
        exec "$root/build/reach_online_ros" "$root" "$id" "$mode" "$models" "${opts[@]}"
        ;;
    --execute)
        [[ -t 0 && -t 1 ]] || { echo "请在交互终端启动"; exit 1; }
        exec 9<>"$ROOT570/../wbc_22701ff/native/build-staged71/ep71.lock"
        flock -n 9 || { echo '已有回放程序在运行'; exit 1; }
        exe="$root/build/reach_online_ros"
        dir=$(mktemp -d "$ROOT570/online_logs/$prefix.XXXXXXXX")
        ;;
esac
echo "本次日志  $dir"
cd "$dir"
exec "$exe" "$root" "$id" "$mode" "$models" "${opts[@]}"
