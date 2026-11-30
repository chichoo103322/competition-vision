#!/bin/bash
set -euo pipefail

source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
project_dir=${COMPETITION_VISION_DATA_DIR:-$source_dir}
camera="$project_dir/config/material_vision.local.yaml"
calibration="$project_dir/config/arm_ring_floor.local.json"
origin_model="$source_dir/config/arm_ring_origin_model.json"
hsv_profile="$project_dir/config/hsv_profile.local.yaml"
port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0

cd "$source_dir"
python=/usr/bin/python3

hsv_args=()
if [[ -f "$hsv_profile" ]]; then
    hsv_args=(--hsv-profile "$hsv_profile")
fi

if [[ ${1:-} == --check ]]; then
    [[ $# == 1 && -c "$port" ]] || { echo '请检查电控串口设备路径。' >&2; exit 1; }
    exec "$python" -B -m tools.arm_stack_trial --camera-config "$camera" \
        --calibration "$calibration" --origin-model "$origin_model" \
        "${hsv_args[@]}" --check-calibration
fi

if [[ $# -lt 1 ]]; then
    echo '用法：bash run_stack_key.sh [3位颜色顺序如 321 | 完整任务码如 156+123+516+231 | --check] [额外参数，如 --place-z-cdeg -76500 / --wait-key / --vision-only]' >&2
    exit 2
fi

first_arg=$1
shift || true

task_args=()
display_order=$first_arg
if [[ $first_arg == *+* ]]; then
    task_args=(--task-code "$first_arg")
elif [[ $first_arg == [1-6][1-6][1-6] ]]; then
    task_args=(--colors "$first_arg")
else
    echo '颜色顺序须为 3 位 1..6 数字（1红 2黄 3蓝 4绿 5黑 6浅蓝）或四组任务码（如 156+123+516+231）。' >&2
    exit 2
fi

origin_args=(--assume-origin)
has_place_z=0
vision_only=0
extra_args=()
for arg in "$@"; do
    if [[ $arg == --wait-key ]]; then
        origin_args=()
    elif [[ $arg == --vision-only ]]; then
        vision_only=1
        extra_args+=("$arg")
    else
        [[ $arg == --place-z-cdeg || $arg == --place-z-cdeg=* ]] && has_place_z=1
        extra_args+=("$arg")
    fi
done

z_args=()
[[ $has_place_z == 0 ]] && z_args+=(--place-z-cdeg -76500)

out="$project_dir/output/stack_key_$(date +%Y%m%d_%H%M%S)_$$"

if [[ $vision_only == 1 ]]; then
    echo "暂存区 6 色码垛纯视觉检查，目标 $display_order。日志在 $out"
    exec "$python" -B -u -m tools.arm_stack_trial "${task_args[@]}" \
        --camera-config "$camera" --origin-model "$origin_model" \
        "${hsv_args[@]}" --output "$out" --take-devices "${extra_args[@]}"
fi

[[ -c "$port" ]] || { echo '电控串口设备路径不可用。' >&2; exit 1; }
echo "暂存区第二轮同色码垛（原点仿射模型，免按 KEY 默认当前在原点，码垛高度 85 mm），目标 $display_order。日志在 $out"
exec "$python" -B -u -m tools.arm_stack_trial "${task_args[@]}" \
    --camera-config "$camera" --calibration "$calibration" --origin-model "$origin_model" \
    "${hsv_args[@]}" --port "$port" --output "$out" --take-devices \
    "${origin_args[@]}" "${z_args[@]}" "${extra_args[@]}"
