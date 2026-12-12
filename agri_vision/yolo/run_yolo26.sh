#!/bin/bash

BASE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == rgbd ]]; then
    shift
    source "$BASE_DIR/../../scripts/setup_environment.bash"
    set -- -B "$BASE_DIR/inference/predict_rgbd.py" "$@"
fi

export PYTHONPATH="$BASE_DIR/packages${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$BASE_DIR/config"

exec python3 "$@"
