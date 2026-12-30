# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(mouse_console)

target_sources(app PRIVATE
	src/chiptune.c
	src/console_canvas.c
	src/console_link.c
	src/console_proto.c
	src/console_ui.c
	src/graphics.c
	src/graphics_raster.c
	src/i2c1_recover.c
	src/imu_filter.c
	src/main.c
	src/mod_player.c
	src/piezo.c
	src/qmi8658.c
	src/voice_synth.c
)

if(CONFIG_SOC_SERIES_RP2040)
	set(pico_divider_dir
		${ZEPHYR_HAL_RPI_PICO_MODULE_DIR}/src/rp2_common/pico_divider)
	target_sources(app PRIVATE ${pico_divider_dir}/divider_hardware.S)
	target_include_directories(app PRIVATE
		${ZEPHYR_HAL_RPI_PICO_MODULE_DIR}/src/rp2_common/hardware_divider/include)
	foreach(divider_symbol
		__aeabi_idiv
		__aeabi_idivmod
		__aeabi_ldivmod
		__aeabi_uidiv
		__aeabi_uidivmod
		__aeabi_uldivmod)
		target_link_options(app PUBLIC "-Wl,--wrap=${divider_symbol}")
	endforeach()
endif()
