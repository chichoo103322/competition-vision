#!/bin/bash
set -euo pipefail

source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
project_dir=${COMPETITION_VISION_DATA_DIR:-$source_dir}
camera="$project_dir/config/material_vision.local.yaml"
calibration="$project_dir/config/arm_ring_floor.local.json"
origin_model="$source_dir/config/arm_ring_origin_model.json"
port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0

cd "$source_dir"
python=/usr/bin/python3
if [[ ${1:-} == --check ]]; then
    [[ $# == 1 && -c "$port" ]] || { echo '请检查电控串口设备路径。' >&2; exit 1; }
    check_args=(--camera-config "$camera" --calibration "$calibration" --check-calibration)
    if [[ -f "$origin_model" ]]; then
        check_args+=(--origin-model "$origin_model")
    fi
    exec "$python" -B -m tools.arm_ring_trial "${check_args[@]}"
fi

order=${1:-231}
if [[ $order != [123][123][123] || $order != *1* || $order != *2* || $order != *3* ]]; then
    echo '用法：bash run_ring_key.sh [放置顺序 231 | --check] [额外参数，如 --wait-key / --place-z-cdeg -130500 / --reload-z-cdeg -127800 / --no-reload / --horizontal-only]' >&2
    exit 2
fi
shift || true
[[ -c "$port" ]] || { echo '电控串口设备路径不可用。' >&2; exit 1; }
out="$project_dir/output/ring_key_$(date +%Y%m%d_%H%M%S)_$$"

mode_args=(--real-tray)
origin_args=(--assume-origin)
use_origin_model=1
has_place_z=0
has_reload_z=0
extra_args=()
for arg in "$@"; do
    if [[ $arg == --horizontal-only ]]; then
        mode_args=(--fast --align-tolerance-mm 3 --max-corrections 1)
        use_origin_model=0
    elif [[ $arg == --wait-key ]]; then
        origin_args=()
    elif [[ $arg == --no-origin-model ]]; then
        use_origin_model=0
    else
        [[ $arg == --place-z-cdeg || $arg == --place-z-cdeg=* ]] && has_place_z=1
        [[ $arg == --reload-z-cdeg || $arg == --reload-z-cdeg=* ]] && has_reload_z=1
        extra_args+=("$arg")
    fi
done

z_args=()
if [[ ${mode_args[0]} == --real-tray ]]; then
    [[ $has_place_z == 0 ]] && z_args+=(--place-z-cdeg -130500)
    [[ $has_reload_z == 0 ]] && z_args+=(--reload-z-cdeg -127800)
fi

model_args=()
if [[ $use_origin_model == 1 && -f "$origin_model" ]]; then
    model_args=(--origin-model "$origin_model")
fi

if [[ ${mode_args[0]} == --real-tray ]]; then
    if [[ ${#model_args[@]} -gt 0 ]]; then
        echo "粗加工区放置+回抓（原点仿射运动学模型直出模式，免按 KEY 默认当前在原点，放置 145 mm / 回抓 142 mm），顺序 $order。日志在 $out"
    else
        echo "粗加工区放置+回抓（托盘满载直切模式，免按 KEY 默认当前在原点，放置 145 mm / 回抓 142 mm），顺序 $order。日志在 $out"
    fi
else
    echo "数字圆环轻量水平对齐（免按 KEY 默认当前在原点），顺序 $order。日志在 $out"
fi
exec "$python" -B -u -m tools.arm_ring_trial --positions "$order" \
    --camera-config "$camera" --calibration "$calibration" --port "$port" \
    --output "$out" --take-devices "${mode_args[@]}" "${origin_args[@]}" "${z_args[@]}" "${model_args[@]}" "${extra_args[@]}"
