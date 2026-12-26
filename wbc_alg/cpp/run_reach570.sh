#!/usr/bin/env bash
# Installed as reach570/run.sh. One episode per invocation.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source ./env.sh
set -u
id=${1:-}
mode=${2:---verify}
if [[ $# -gt 2 || ! "$id" =~ ^(flip71|000049|000001)$ ]]; then
    echo "用法: bash run.sh {flip71|000049|000001} [--verify|--clock|--observe|--execute|--last]" >&2
    exit 2
fi
models="$ROOT570/../wbc_22701ff/native/build/models"
case "$mode" in
    --last)
        log=$(find "$ROOT570/logs" -name result.txt -path "*/$id.*/result.txt" -printf '%T@ %h\n' | sort -rn | sed -n '1s/^[^ ]* //p')
        [[ -n "$log" ]] || { echo "暂无此轨迹的真机日志"; exit 1; }
        echo "$log"
        cat "$log/result.txt"
        exec "$PY" wbc_alg/report_reach570.py "$log"
        ;;
    --verify|--clock) exe="$ROOT570/build/reach570_check" ;;
    --observe|--execute) exe="$ROOT570/build/reach570_ros" ;;
    *) echo '未知模式' >&2; exit 2 ;;
esac
cd "$ROOT570/plans"
sha256sum --check --quiet "$id.sha256"
if [[ "$mode" == --execute ]]; then
    [[ -t 0 && -t 1 ]] || { echo '请在交互终端启动' >&2; exit 1; }
    # Retain the WBC launcher's lock in addition to ROS publisher checks.
    exec 9<>"$ROOT570/../wbc_22701ff/native/build-staged71/ep71.lock"
    flock -n 9 || { echo '上次试验仍占用控制程序' >&2; exit 1; }
    dir=$(mktemp -d "$ROOT570/logs/$id.XXXXXXXX")
    cp "$id".{raw.npz,planned.npz,plan,sha256} "$dir/"
    cd "$dir"
    sha256sum --check --quiet "$id.sha256"
    echo "本次日志目录  $dir"
fi
exec "$exe" "$id" "$mode" "$models"
