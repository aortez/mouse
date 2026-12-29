#!/usr/bin/env bash

set -euo pipefail

readonly workspace_dir=/workspace
readonly app_dir=/workspace/app
readonly build_dir="$app_dir/build"

pristine_mode=auto
if [[ "${1:-}" == "--pristine" ]]; then
	pristine_mode=always
fi

if [[ ! -d "$workspace_dir/zephyr" ]]; then
	"$app_dir/scripts/setup.sh"
fi

cd "$workspace_dir"
west build \
	--board rp2040_touch_lcd_1_69 \
	--build-dir "$build_dir" \
	--pristine="$pristine_mode" \
	"$app_dir" \
	-- -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
