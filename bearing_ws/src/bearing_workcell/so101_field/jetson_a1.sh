#!/usr/bin/env bash
# Jetson host only. Staged under logs/dev with its own copy of Part A sources.
set -eo pipefail
cd -- "$(dirname -- "$0")"
src=$PWD
root=$(realpath ../../../..)
handoff="$HOME/part-a-20261212/logs/dev/handoff-1219-41cce58-DCXLIjxj"
source /opt/ros/humble/setup.bash
# Use the versioned bench and interface files, never an older installed overlay.
prefix="$root/logs/dev/a1-prefix"
for pkg in bearing_interfaces bearing_workcell; do
    index="$prefix/share/ament_index/resource_index/packages"
    mkdir -p "$index"
    if [[ ! -L "$prefix/share/$pkg" ]]; then
        ln -s "$root/bearing_ws/src/$pkg" "$prefix/share/$pkg"
    fi
    [[ "$prefix/share/$pkg" -ef "$root/bearing_ws/src/$pkg" ]] || exit 2
    touch "$index/$pkg"
done
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
source "$HOME/part-a-20261212/.venv-vision/bin/activate"
export PYTHONPATH="$src/..:$handoff/gpio/usr/lib/python3/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
cell="$root/logs/dev/so101_field/a1"
case "${1:-scan}" in
  batch) shift; exec python start.py --jetson-local --manual-feed "$@" ;;
  batch-init) shift; exec python station.py init --jetson-local "$@" ;;
  station) shift; exec python station.py "$@" ;;
  arm) shift; exec python so101.py --jetson-local "$@" ;;
  batch-pty) exec python serial_loopback.py --jetson-manual ;;
  batch-repeat-pty) exec python serial_loopback.py --jetson-repeat ;;
  pty) exec python serial_loopback.py --jetson-a1 ;;
  hashes|route-hashes) exec python station.py "$1" "$cell" ;;
  fit) exec python station.py fit "$cell/${2:?sample json required}" ;;
  *) exec python a1.py "$cell" "$@" ;;
esac
