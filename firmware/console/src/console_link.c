/*
 * Frame-aware RX line resync and prioritized TX framing for the Mouse console USB-CDC link.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "console_link.h"

#include <string.h>

void mouse_rx_framer_init(struct mouse_rx_framer *rx)
{
	if (rx == NULL) {
		return;
	}
	memset(rx, 0, sizeof(*rx));
}

void mouse_rx_framer_mark_drop(struct mouse_rx_framer *rx)
{
	if (rx == NULL) {
		return;
	}
	rx->len = 0U;
	rx->resync = true;
}

bool mouse_rx_framer_feed(struct mouse_rx_framer *rx, uint8_t byte, char *out_line, size_t out_cap,
			  size_t *out_len)
{
	if ((rx == NULL) || (out_line == NULL) || (out_cap == 0U)) {
		return false;
	}

	if ((byte == '\n') || (byte == '\r')) {
		if (rx->resync) {
			rx->len = 0U;
			rx->resync = false;
			return false;
		}
		if (rx->len == 0U) {
			return false;
		}
		const size_t n = rx->len;
		rx->len = 0U;
		if (n >= out_cap) {
			return false;
		}
		memcpy(out_line, rx->buf, n);
		out_line[n] = '\0';
		if (out_len != NULL) {
			*out_len = n;
		}
		return true;
	}

	if (rx->resync) {
		return false;
	}

	/* Embedded NUL or overlong line invalidates the entire line through the next newline. */
	if ((byte == 0U) || (rx->len + 1U >= sizeof(rx->buf))) {
		rx->len = 0U;
		rx->resync = true;
		return false;
	}

	rx->buf[rx->len++] = (char)byte;
	return false;
}

void mouse_tx_queue_init(struct mouse_tx_queue *tx)
{
	if (tx == NULL) {
		return;
	}
	memset(tx, 0, sizeof(*tx));
}

void mouse_tx_queue_clear(struct mouse_tx_queue *tx)
{
	mouse_tx_queue_init(tx);
}

bool mouse_tx_queue_enqueue(struct mouse_tx_queue *tx, enum mouse_tx_prio prio, const char *data,
			    size_t len)
{
	if ((tx == NULL) || (data == NULL) || (len == 0U) || (len > MOUSE_LINK_TX_FRAME_MAX)) {
		return false;
	}

	if (prio == MOUSE_TX_PRIO_HIGH) {
		if (tx->hi_count >= MOUSE_LINK_TX_HI_SLOTS) {
			return false;
		}
		const uint8_t idx = (uint8_t)((tx->hi_head + tx->hi_count) % MOUSE_LINK_TX_HI_SLOTS);
		memcpy(tx->hi[idx].data, data, len);
		tx->hi[idx].len = (uint16_t)len;
		tx->hi_count++;
		return true;
	}

	if (prio == MOUSE_TX_PRIO_MED) {
		if (tx->med_count >= MOUSE_LINK_TX_MED_SLOTS) {
			return false;
		}
		const uint8_t idx =
			(uint8_t)((tx->med_head + tx->med_count) % MOUSE_LINK_TX_MED_SLOTS);
		memcpy(tx->med[idx].data, data, len);
		tx->med[idx].len = (uint16_t)len;
		tx->med_count++;
		return true;
	}

	if (tx->lo_count >= MOUSE_LINK_TX_LO_SLOTS) {
		return false;
	}
	const uint8_t idx = (uint8_t)((tx->lo_head + tx->lo_count) % MOUSE_LINK_TX_LO_SLOTS);
	memcpy(tx->lo[idx].data, data, len);
	tx->lo[idx].len = (uint16_t)len;
	tx->lo_count++;
	return true;
}

static bool pop_next_frame(struct mouse_tx_queue *tx)
{
	if (tx->hi_count > 0U) {
		tx->active = tx->hi[tx->hi_head];
		tx->hi_head = (uint8_t)((tx->hi_head + 1U) % MOUSE_LINK_TX_HI_SLOTS);
		tx->hi_count--;
		tx->active_off = 0U;
		tx->has_active = true;
		return true;
	}
	if (tx->med_count > 0U) {
		tx->active = tx->med[tx->med_head];
		tx->med_head = (uint8_t)((tx->med_head + 1U) % MOUSE_LINK_TX_MED_SLOTS);
		tx->med_count--;
		tx->active_off = 0U;
		tx->has_active = true;
		return true;
	}
	if (tx->lo_count > 0U) {
		tx->active = tx->lo[tx->lo_head];
		tx->lo_head = (uint8_t)((tx->lo_head + 1U) % MOUSE_LINK_TX_LO_SLOTS);
		tx->lo_count--;
		tx->active_off = 0U;
		tx->has_active = true;
		return true;
	}
	tx->has_active = false;
	tx->active_off = 0U;
	return false;
}

bool mouse_tx_queue_peek(struct mouse_tx_queue *tx, const uint8_t **out_ptr, size_t *out_len)
{
	if ((tx == NULL) || (out_ptr == NULL) || (out_len == NULL)) {
		return false;
	}
	if (!tx->has_active || (tx->active_off >= tx->active.len)) {
		if (!pop_next_frame(tx)) {
			*out_ptr = NULL;
			*out_len = 0U;
			return false;
		}
	}
	*out_ptr = (const uint8_t *)&tx->active.data[tx->active_off];
	*out_len = (size_t)(tx->active.len - tx->active_off);
	return true;
}

void mouse_tx_queue_advance(struct mouse_tx_queue *tx, size_t consumed)
{
	if ((tx == NULL) || !tx->has_active) {
		return;
	}
	const size_t rem = (size_t)(tx->active.len - tx->active_off);
	if (consumed >= rem) {
		tx->has_active = false;
		tx->active_off = 0U;
	} else {
		tx->active_off = (uint16_t)(tx->active_off + consumed);
	}
}

bool mouse_tx_queue_has_pending(const struct mouse_tx_queue *tx)
{
	if (tx == NULL) {
		return false;
	}
	return tx->has_active || (tx->hi_count > 0U) || (tx->med_count > 0U) || (tx->lo_count > 0U);
}
