#!/usr/bin/env bash
# Local operator launcher. Only "run" requests physical motion and still needs RUN A1.
set -euo pipefail
cd -- "$(dirname -- "$0")"
base='/home/ssafy/part-a-20261212/logs/dev/a1-20261222-3xOkVO'
src="$base/bearing_ws/src/bearing_workcell/so101_field"
entry="bash $src/jetson_a1.sh"
cell="$base/logs/dev/so101_field/a1"
target="${BEARING_JETSON_SSH:-ssafy@192.168.55.1}"
ssh_opts=(-o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2)
if [[ -n "${BEARING_SSH_JUMP:-}" ]]; then
    ssh_opts+=(-J "$BEARING_SSH_JUMP")
fi
action=${1:-scan}
case "$action" in
    check)
        [[ $# == 1 ]] || exit 2
        exec ssh "${ssh_opts[@]}" "$target" "if [ ! -f '$cell/A1.json' ]; then echo '아직 A1.json이 없습니다. teach로 경로를 저장하세요.' >&2; exit 2; fi; exec python3 '$src/so101.py' check A1 '$cell/A1.json'" ;;
    scan|full|images|offset|seated|teach|monitor|hashes|route-hashes|rehearse|run)
        [[ $# -le 1 ]] || exit 2
        args="$action" ;;
    fit|capture)
        [[ $# == 2 && $2 =~ ^[a-zA-Z0-9_-]+\.json$ ]] || { echo '표본 JSON 파일명 필요'; exit 2; }
        args="fit $2"
        if [[ $action == capture ]]; then args="capture --sample $2"; fi ;;
    *) echo 'scan | full | seated | offset | images | teach | check | monitor | capture NAME.json | fit NAME.json | route-hashes | hashes | rehearse | run'; exit 2 ;;
esac
tty=()
if [[ $action == teach || $action == monitor || $action == run ]]; then
    [[ -t 0 && -t 1 ]] || { echo '현장 터미널 필요'; exit 2; }
    tty=(-t)
fi
if [[ $action == full ]]; then
    echo '갈색 판이 비고 A1에 정확히 안착한 상태에서만 사용합니다. 팔을 움직이지 않습니다.'
    ssh "${ssh_opts[@]}" "$target" "if [ ! -f $cell/full.png ]; then $entry full || exit 2; fi; $entry seated"
else
    ssh "${ssh_opts[@]}" "${tty[@]}" "$target" "$entry $args"
fi
if [[ $action == scan || $action == full ]]; then
    file=preview.jpg
    if [[ $action == full ]]; then file=full.png; fi
    tmp=$(mktemp)
    trap 'rm -f "$tmp"' EXIT
    ssh "${ssh_opts[@]}" "$target" "cat $cell/$file" >"$tmp"
    test -s "$tmp"
    mv "$tmp" "$file"
    echo "$PWD/$file"
fi
