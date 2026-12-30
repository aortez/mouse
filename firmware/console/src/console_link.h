/*
 * Frame-aware RX line resync and prioritized TX framing for the Mouse console USB-CDC link.
 * Pure portable C with zero dynamic allocation; shared by Zephyr firmware and host tests.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_LINK_H_
#define MOUSE_CONSOLE_LINK_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUSE_LINK_RX_LINE_MAX  512U
#define MOUSE_LINK_TX_FRAME_MAX 192U
#define MOUSE_LINK_TX_HI_SLOTS  4U
#define MOUSE_LINK_TX_MED_SLOTS 4U
#define MOUSE_LINK_TX_LO_SLOTS  2U

struct mouse_rx_framer {
	char buf[MOUSE_LINK_RX_LINE_MAX];
	size_t len;
	bool resync;
};

void mouse_rx_framer_init(struct mouse_rx_framer *rx);

/*
 * Discard any partial frame and ignore incoming bytes through the next newline delimiter.
 * Called when the ISR RX ring overflows so remnants from separate lines can never be spliced.
 */
void mouse_rx_framer_mark_drop(struct mouse_rx_framer *rx);

/*
 * Feed one byte from USB-CDC RX. Returns true when a complete, uncorrupted, NUL-free line
 * is copied into `out_line` (NUL-terminated) with length `*out_len`.
 */
bool mouse_rx_framer_feed(struct mouse_rx_framer *rx, uint8_t byte, char *out_line, size_t out_cap,
			  size_t *out_len);

enum mouse_tx_prio {
	MOUSE_TX_PRIO_LOW = 0,  /* Periodic IMU telemetry, pong */
	MOUSE_TX_PRIO_MED = 1,  /* Asynchronous sensor events (bump, lift) — cannot starve HIGH */
	MOUSE_TX_PRIO_HIGH = 2, /* STOP / UNPLUGGED / CRUISE / POWER_OFF / PET / page / boot */
};

struct mouse_tx_slot {
	char data[MOUSE_LINK_TX_FRAME_MAX];
	uint16_t len;
};

struct mouse_tx_queue {
	struct mouse_tx_slot hi[MOUSE_LINK_TX_HI_SLOTS];
	uint8_t hi_head;
	uint8_t hi_count;
	struct mouse_tx_slot med[MOUSE_LINK_TX_MED_SLOTS];
	uint8_t med_head;
	uint8_t med_count;
	struct mouse_tx_slot lo[MOUSE_LINK_TX_LO_SLOTS];
	uint8_t lo_head;
	uint8_t lo_count;
	struct mouse_tx_slot active;
	uint16_t active_off;
	bool has_active;
};

void mouse_tx_queue_init(struct mouse_tx_queue *tx);
void mouse_tx_queue_clear(struct mouse_tx_queue *tx);

/*
 * Atomically enqueue one complete frame (no partial writes).
 * Returns false if the target priority queue is full or frame exceeds MOUSE_LINK_TX_FRAME_MAX.
 */
bool mouse_tx_queue_enqueue(struct mouse_tx_queue *tx, enum mouse_tx_prio prio, const char *data,
			    size_t len);

/*
 * Peek the next contiguous byte slice to send (pulls next frame from HIGH then LOW priority).
 * Returns false if completely idle.
 */
bool mouse_tx_queue_peek(struct mouse_tx_queue *tx, const uint8_t **out_ptr, size_t *out_len);

/* Advance active frame by exact byte count accepted by the UART TX FIFO. */
void mouse_tx_queue_advance(struct mouse_tx_queue *tx, size_t consumed);

bool mouse_tx_queue_has_pending(const struct mouse_tx_queue *tx);

#endif /* MOUSE_CONSOLE_LINK_H_ */
