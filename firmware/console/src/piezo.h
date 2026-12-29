/*
 * Bounded 200 Hz modulated PWM piezo + 62.5 kHz ultrasonic PWM-DAC driver (GP2).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_PIEZO_H_
#define MOUSE_CONSOLE_PIEZO_H_

#include <stdint.h>

#include "chiptune.h"
#include "voice_synth.h"

int mouse_piezo_init(void);
void mouse_piezo_set_volume(uint8_t volume_pct);
void mouse_piezo_stop(void);
int mouse_piezo_play(uint32_t frequency_hz, uint32_t duration_ms);
int mouse_piezo_play_voice(enum mouse_voice_id id);
int mouse_piezo_play_chirp(const struct mouse_voice_syllable *syl);
int mouse_piezo_speak(const char *text);
int mouse_piezo_play_song(enum mouse_song_id song);
/* Measured tenths-of-percent (e.g. 42 = 4.2%) of Core 0 used by active PWM-DAC audio ISR. */
uint16_t mouse_piezo_audio_cpu_pct10(void);

#endif /* MOUSE_CONSOLE_PIEZO_H_ */
