#!/bin/bash

BASE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export PYTHONPATH="$BASE_DIR/packages${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$BASE_DIR/config"

exec python3 "$@"
