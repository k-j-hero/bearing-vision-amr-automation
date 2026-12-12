# Source only in a project terminal. Never override a matching system driver.
_part_a_gpu_setup() {
    local root current driver prefix
    root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd -P)" || return
    [[ -r /sys/module/nvidia/version ]] || return 0
    current="$(cat /sys/module/nvidia/version)"
    driver="$(modinfo -F version nvidia 2>/dev/null)" || return 0
    prefix="$root/.vscode/part-a-gpu/$current"
    if [[ "$current" != "$driver" && -r "$prefix/lib/libcuda.so.$current" && -x "$prefix/bin/nvidia-smi" ]]; then
        case ":${LD_LIBRARY_PATH-}:" in
            *":$prefix/lib:"*) ;;
            *) export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
        esac
        case ":$PATH:" in
            *":$prefix/bin:"*) ;;
            *) export PATH="$prefix/bin:$PATH" ;;
        esac
    fi
}
_part_a_gpu_setup
unset -f _part_a_gpu_setup
