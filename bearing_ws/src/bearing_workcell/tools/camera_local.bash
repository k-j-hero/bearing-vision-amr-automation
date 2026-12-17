#!/usr/bin/env bash
# Use in a child process for the Jetson-only camera reader and writer.
# Never source this file in the controller's shell.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo 'Run this file with bash, do not source it.' >&2
    return 2
fi
set -euo pipefail
if [[ "${ROS_LOCALHOST_ONLY:-}" != 1 || "${RMW_IMPLEMENTATION:-}" != rmw_cyclonedds_cpp ]]; then
    echo 'Local CycloneDDS only. Do not apply to the USB graph or team controller.' >&2
    exit 2
fi
if [[ -n "${CYCLONEDDS_URI:-}" || $# -eq 0 ]]; then
    echo 'Use a clean shell with no other DDS profile. Pass one local command.' >&2
    exit 2
fi
dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
profile=camera_local.xml
if [[ "${1:-}" == --buffer ]]; then
    shift
    if [[ $# -eq 0 ]] || (( $(< /proc/sys/net/core/rmem_max) < 8388608 )); then
        echo 'The 8 MiB profile needs a command and a receive buffer limit of at least 8 MiB.' >&2
        exit 2
    fi
    profile=camera_buffer.xml
fi
[[ -s "$dir/../config/$profile" ]] || exit 2
CYCLONEDDS_URI="$(< "$dir/../config/$profile")"
export CYCLONEDDS_URI
exec "$@"
