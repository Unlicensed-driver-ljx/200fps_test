#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${EUID} -ne 0 ]]; then
    exec sudo env DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" bash "$root/run.sh" "$@"
fi
preview=0
reg_once=0
args=()
for arg in "$@"; do
    case "$arg" in
        --preview) preview=1 ;;
        --no-preview) preview=0 ;;
        --reg-once) reg_once=1 ;;
        *) args+=("$arg") ;;
    esac
done
[[ -r /sys/module/xdma/version ]] || { echo 'XDMA driver is unavailable.' >&2; exit 4; }
[[ "$(</sys/module/xdma/version)" == 2025.2.0-g4040p2-shanhai ]] || { echo 'Unexpected XDMA version; no driver change performed.' >&2; exit 4; }
[[ "$(</sys/module/xdma/parameters/poll_mode)" == 1 ]] || { echo 'XDMA poll_mode must be 1.' >&2; exit 4; }
command -v fuser >/dev/null
shopt -s nullglob
devices=(/dev/xdma0_*)
if (( ${#devices[@]} )) && fuser "${devices[@]}" >/dev/null 2>&1; then
    echo 'XDMA is already in use; refusing a second capture.' >&2
    exit 3
fi
python3 "$root/tools/check_capture_hardware.py"
if [[ "$preview" == 1 && -z "${DISPLAY:-}" ]]; then
    echo '--preview requires the desktop DISPLAY and XAUTHORITY.' >&2
    exit 2
fi
export QTRACKER_PREVIEW="$preview" QTRACKER_REG_ONCE="$reg_once" QTRACKER_SDI=0 RTSP_ENABLE=0
export QTRACKER_CL_EVENT_WAIT_US=250 QTRACKER_FPGA_PROFILE=acq4
unset QTRACKER_SAVE_FRAMES QTRACKER_SAVE_DIR QTRACKER_AUTO_LIVE QTRACKER_QUIET LD_LIBRARY_PATH
# 采集链上的内核线程不在程序里创建。启动前把完成检测和帧中断也放到 FIFO 99。
for name in cmpl_status_th0; do
    pid=$(ps -eo pid,comm | awk -v n="$name" '$2==n {print $1; exit}')
    if [[ -n "${pid:-}" ]]; then
        chrt -f -p 99 "$pid"
        echo "[CL] $name pid=$pid -> FIFO 99"
    else
        echo "[CL] 没有找到 $name" >&2
        exit 4
    fi
done
irq_pid=$(ps -eo pid,comm | awk '$2 ~ /^irq\/154-xdma$/ {print $1; exit}')
if [[ -n "${irq_pid:-}" ]]; then
    chrt -f -p 99 "$irq_pid"
    echo "[CL] irq/154-xdma pid=$irq_pid -> FIFO 99"
else
    echo "[CL] 没有找到 irq/154-xdma" >&2
    exit 4
fi
cd "$root"
exec "$root/build/cl_preview" "${args[@]}"
