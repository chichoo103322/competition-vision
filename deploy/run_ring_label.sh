#!/bin/bash
set -euo pipefail

source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
project_dir=${COMPETITION_VISION_DATA_DIR:-$source_dir}
camera="$project_dir/config/material_vision.local.yaml"
calibration="$project_dir/config/arm_ring_floor.local.json"
port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0

cd "$source_dir"
options=(--camera-config "$camera" --calibration "$calibration")
if [[ ${1:-} == --check && $# == 1 ]]; then
    [[ -c "$port" ]] || { echo '电控串口设备路径不可用。' >&2; exit 1; }
    exec /usr/bin/python3 -B -m tools.arm_ring_trial "${options[@]}" --check-calibration
fi

order=${1:-231}
if [[ $# -gt 1 || $order != [123][123][123] || $order != *1* || $order != *2* || $order != *3* ]]; then
    echo '用法：bash run_ring_label.sh [231 | --check]' >&2
    exit 2
fi
[[ -c "$port" ]] || { echo '电控串口设备路径不可用。' >&2; exit 1; }
out="$project_dir/output/ring_label_$(date +%Y%m%d_%H%M%S)_$$"
echo "三环水平打标，顺序 $order。看到 press_key 后按一次 KEY。输出目录 $out"
exec /usr/bin/python3 -B -u -m tools.arm_ring_trial "${options[@]}" --port "$port" \
    --positions "$order" --label-alignment --take-devices --output "$out"
