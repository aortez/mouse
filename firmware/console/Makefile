.DEFAULT_GOAL := help

FIRMWARE_IMAGE ?=
ZEPHYR_VOLUME ?=
UF2_MOUNT ?=
UF2 := build/zephyr/zephyr.uf2
HOST_SIM := build-host/console-sim

define RUN_DOCKER
	@if [ -n "$(FIRMWARE_IMAGE)" ] && [ -n "$(ZEPHYR_VOLUME)" ]; then \
		docker run --rm --init \
			-v "$(ZEPHYR_VOLUME):/workspace" \
			-v "$(CURDIR):/workspace/app" \
			-w /workspace/app \
			"$(FIRMWARE_IMAGE)" $(1); \
	else \
		docker compose run --rm firmware $(1); \
	fi
endef

.PHONY: help image setup build pristine host-sim test preview flash reboot-flash clean

help:
	@echo "Mouse Console (Waveshare RP2040-Touch-LCD-1.69) targets:"
	@echo "  make host-sim     Build native host simulator and protocol/UI tests"
	@echo "  make test         Run native host unit tests (protocol, touch, UI)"
	@echo "  make preview      Render PNG previews of all moods & pages to build-host/previews/"
	@echo "  make image        Build the Zephyr toolchain Docker image (mouse-console-builder:local)"
	@echo "  make setup        Initialize or update the Zephyr west workspace volume"
	@echo "  make build        Build RP2040 Zephyr UF2 firmware in Docker"
	@echo "  make pristine     Clean Zephyr build in Docker"
	@echo "  make flash        Copy $(UF2) onto mounted RPI-RP2 UF2 volume"
	@echo "  make reboot-flash Reboot console into BOOTSEL over USB-CDC, mount RPI-RP2, and flash"
	@echo "  make clean        Remove local build outputs"

$(HOST_SIM): sim/console_sim.c src/chiptune.c src/chiptune.h src/console_canvas.c src/console_canvas.h src/console_link.c src/console_link.h src/console_ui.c src/console_ui.h src/console_proto.c src/console_proto.h src/console_state.h src/graphics_raster.c src/graphics_raster.h src/graphics.h src/imu_filter.c src/imu_filter.h src/mod_demo_data.h src/mod_player.c src/mod_player.h src/portable_util.h src/voice_synth.c src/voice_synth.h
	@mkdir -p build-host
	cc -std=c11 -O2 -Wall -Wextra -Werror -DMOUSE_CONSOLE_HOST=1 \
		-Isrc sim/console_sim.c src/chiptune.c src/console_canvas.c src/console_link.c src/console_ui.c src/console_proto.c src/graphics_raster.c src/imu_filter.c src/mod_player.c src/voice_synth.c \
		-lm -o $(HOST_SIM)

host-sim: $(HOST_SIM)

test: $(HOST_SIM)
	./$(HOST_SIM) --test

preview: $(HOST_SIM)
	@mkdir -p build-host/previews
	./$(HOST_SIM) --preview build-host/previews

image:
	docker compose build firmware

setup:
	$(call RUN_DOCKER,./scripts/setup.sh)

build:
	$(call RUN_DOCKER,./scripts/build.sh)

pristine:
	$(call RUN_DOCKER,./scripts/build.sh --pristine)

flash:
	./scripts/flash.sh "$(UF2_MOUNT)" "$(UF2)"

reboot-flash:
	./scripts/reboot-flash.sh "$(UF2)" "$(UF2_MOUNT)"

clean:
	rm -rf build build-host
