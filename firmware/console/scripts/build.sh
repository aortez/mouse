#!/usr/bin/env bash

set -euo pipefail

readonly workspace_dir=/workspace
readonly app_dir=/workspace/app
readonly build_dir="$app_dir/build"
readonly manifest_stamp="$workspace_dir/.mouse-console-west-manifest.sha256"

pristine_mode=auto
if [[ "${1:-}" == "--pristine" ]]; then
	pristine_mode=always
fi

needs_setup=0
if [[ ! -d "$workspace_dir/zephyr" ]]; then
	needs_setup=1
elif [[ -f "$manifest_stamp" ]]; then
	current_sha=$(sha256sum "$app_dir/west.yml" | awk '{print $1}')
	recorded_sha=$(awk '{print $1}' "$manifest_stamp")
	if [[ "$current_sha" != "$recorded_sha" ]]; then
		needs_setup=1
	fi
fi

if [[ "$needs_setup" == 1 ]]; then
	"$app_dir/scripts/setup.sh"
fi

cd "$workspace_dir"
west build \
	--board rp2040_touch_lcd_1_69 \
	--build-dir "$build_dir" \
	--pristine="$pristine_mode" \
	"$app_dir" \
	-- -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
