/*
 * Bounded PWM buzzer driver for Waveshare RP2040-Touch-LCD-1.69 (GP2).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_PIEZO_H_
#define MOUSE_CONSOLE_PIEZO_H_

#include <stdint.h>

int mouse_piezo_init(void);
int mouse_piezo_play(uint32_t frequency_hz, uint32_t duration_ms);

#endif /* MOUSE_CONSOLE_PIEZO_H_ */
