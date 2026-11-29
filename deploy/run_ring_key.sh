#!/bin/bash
set -euo pipefail

source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
project_dir=${COMPETITION_VISION_DATA_DIR:-$source_dir}
camera="$project_dir/config/material_vision.local.yaml"
calibration="$project_dir/config/arm_ring_floor.local.json"
port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0

cd "$source_dir"
python=/usr/bin/python3
if [[ ${1:-} == --check ]]; then
    [[ $# == 1 && -c "$port" ]] || { echo '请检查电控串口设备路径。' >&2; exit 1; }
    exec "$python" -B -m tools.arm_ring_trial --camera-config "$camera" \
        --calibration "$calibration" --check-calibration
fi

order=${1:-231}
if [[ $order != [123][123][123] || $order != *1* || $order != *2* || $order != *3* ]]; then
    echo '用法：bash run_ring_key.sh [放置顺序 231 | --check] [额外参数，如 --place-z-cdeg -95000 / --no-reload / --horizontal-only]' >&2
    exit 2
fi
shift || true
[[ -c "$port" ]] || { echo '电控串口设备路径不可用。' >&2; exit 1; }
out="$project_dir/output/ring_key_$(date +%Y%m%d_%H%M%S)_$$"

mode_args=(--real-tray)
extra_args=()
for arg in "$@"; do
    if [[ $arg == --horizontal-only ]]; then
        mode_args=(--fast --align-tolerance-mm 3 --max-corrections 1)
    else
        extra_args+=("$arg")
    fi
done

if [[ ${mode_args[0]} == --real-tray ]]; then
    echo "粗加工区放置+回抓（托盘满载直切模式），顺序 $order。日志在 $out"
else
    echo "数字圆环轻量水平对齐，顺序 $order。看到 press_key 再短按并松开 KEY。日志在 $out"
fi
exec "$python" -B -u -m tools.arm_ring_trial --positions "$order" \
    --camera-config "$camera" --calibration "$calibration" --port "$port" \
    --output "$out" --take-devices "${mode_args[@]}" "${extra_args[@]}"
