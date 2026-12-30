/*
 * RP2040 I2C1 hardware bus recovery and diagnostics for shared QMI8658 + CST816T bus.
 * Registers a bus-recovery callback with Zephyr's i2c_dw driver so stuck SDA/SCL or
 * controller wedges self-heal cleanly (SCL clock-out, optional TP_RST, I2C1 silicon reset).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_I2C1_RECOVER_H_
#define MOUSE_CONSOLE_I2C1_RECOVER_H_

#include <stdbool.h>
#include <stdint.h>

struct mouse_i2c1_diag {
	uint32_t qmi_ok;
	uint32_t qmi_err;
	int32_t last_err;
	uint32_t recoveries;
	uint32_t i2c_stat;
	uint32_t i2c_en;
	uint32_t last_rec_stat;
	uint32_t last_rec_abrt;
	uint8_t sda_lvl;
	uint8_t scl_lvl;
};

/* Register RP2040 hardware bus recovery with Zephyr i2c_dw and configure CST816T wake. */
void mouse_i2c1_init_recovery(void);

/* Configure CST816T motion/IRQ/DisAutoSleep registers (call after boot or TP_RST). */
void mouse_i2c1_configure_touch(void);

/* Returns true while CST816T TP_INT (GP21, active-low) is asserted. */
bool mouse_i2c1_touch_irq_active(void);

/* Execute locked bus recovery via i2c_recover_bus(i2c1) and re-configure CST816T if reset. */
int mouse_i2c1_recover(bool reset_touch);

/* If an automatic i2c_dw recovery pulsed TP_RST, re-apply CST816T registers now. */
void mouse_i2c1_service_touch_reinit(void);

/* Diagnostic counters updated by IMU thread and queried by {"cmd":"diag"}. */
void mouse_i2c1_note_qmi_ok(void);
void mouse_i2c1_note_qmi_err(int err);
void mouse_i2c1_get_diag(struct mouse_i2c1_diag *out);

#endif /* MOUSE_CONSOLE_I2C1_RECOVER_H_ */
