#!/usr/bin/env bash
# Operator launcher for the Jetson manual-feed trial.
set -euo pipefail
stage='/home/ssafy/part-a-20261212/logs/dev/manual-feed-20261222-Msh0Xu'
cell='/home/ssafy/part-a-20261212/logs/dev/manual-feed-20261222-Msh0Xu/logs/dev/so101_field/manual'
entry="$stage/bearing_ws/src/bearing_workcell/so101_field/jetson_a1.sh"
target="${BEARING_JETSON_SSH:-ssafy@192.168.55.1}"
ssh_opts=(-o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2)
if [[ -n "${BEARING_SSH_JUMP:-}" ]]; then
    ssh_opts+=(-J "$BEARING_SSH_JUMP")
fi
if (( $# > 1 )); then exit 2; fi
case "${1:-inspect}" in
    inspect|rehearse) exec ssh "${ssh_opts[@]}" "$target" "bash '$entry' batch '$cell' --repeat --${1:-inspect}" ;;
    run|run-once)
        [[ -t 0 && -t 1 ]] || { echo '현장 터미널에서 실행하세요.' >&2; exit 2; }
        mode=--run
        if [[ $1 == run ]]; then mode="--run --repeat"; fi
        exec ssh "${ssh_opts[@]}" -t "$target" "bash '$entry' batch '$cell' $mode" ;;
    *) echo '사용법  bash bearing-load.sh [inspect|rehearse|run|run-once]' >&2; exit 2 ;;
esac
