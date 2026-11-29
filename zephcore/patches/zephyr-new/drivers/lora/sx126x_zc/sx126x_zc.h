/*
 * Copyright (c) 2026 Carlo Caione <ccaione@baylibre.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHCORE_DRIVERS_LORA_SX126X_ZC_H_
#define ZEPHCORE_DRIVERS_LORA_SX126X_ZC_H_

#include <zephyr/kernel.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/sys/atomic.h>

#include "lora_radio.h"
#include "sx126x_zc_hal.h"
#include "sx126x_zc_regs.h"

/* The reception an operation interrupted, to be resumed after it */
struct sx126x_zc_rx_ctx {
	enum lora_radio_op op;
	lora_recv_cb cb;
	void *user_data;
};

struct sx126x_zc_data {
	/* Must be first */
	struct lora_radio_data common;

	struct sx126x_zc_hal_data hal;

	/* Current configuration */
	struct lora_modem_config config;

	/* SNR of the last received packet in quarter dB, as the chip reports
	 * it.  Written before the RX callback runs; read by
	 * sx126x_zc_get_last_snr_x4().
	 */
	int8_t last_snr_x4;

	/* Interrupt work runs here rather than on the system work queue, so
	 * USB/BLE/timer work cannot delay packet RX.
	 */
	struct k_work_q dio1_wq;

	/* Duty-cycle periods as requested, in us.  The operation layer keeps
	 * them in ms, too coarse for the caller's deaf-time budget.
	 */
	uint32_t dc_rx_us;
	uint32_t dc_sleep_us;

	/* Set while a driver call strings operations together (LBT then TX,
	 * a busy CAD then RX): the radio stays in STDBY between them instead
	 * of sleeping.  idle_awake records that it did.
	 */
	bool hold_awake;
	bool idle_awake;

	/* Set while a reception is re-entered from a running one: no
	 * fresh-entry recalibration.
	 */
	bool rx_resume;

	bool rx_boost_enabled;

	/* External FEM receive-path select, set by sx126x_zc_set_fem_rx_enable()
	 * and acted on through lna-bypass-gpios.  Negative logic so the
	 * zero-initialised default is the LNA path.
	 *
	 * NOT the FEM chip enable.  antenna-enable-gpios stays owned by the
	 * RX/TX/sleep path: deasserting it in RX would shut the part down,
	 * which on the KCT8103L boards costs the LNA gain *and* the through
	 * path -- tens of dB, not the ~17 dB the bypass costs.
	 */
	bool fem_rx_off;

	/* AgcSensiAdjust for the configured band (DS Table 6-4), cached
	 * because it shares register 0x08AC with the RX gain bits and so has
	 * to be re-applied by every RX-gain write.
	 */
	uint8_t agc_sensi_adjust;

	/* RX-busy latch: set when HEADER_VALID fires for a real packet,
	 * cleared on RX_DONE / CRC_ERR / RX_TX_TIMEOUT, at every RX (re)start
	 * and at TX entry.  The primary source of truth for
	 * sx126x_zc_is_receiving() across the payload phase.
	 */
	bool rx_packet_active;

	/* k_uptime ms of the first PREAMBLE_DETECTED seen by
	 * sx126x_zc_is_receiving() in this RX cycle, 0 when none.  Bridges the
	 * gap to HEADER_VALID; a foreign sync word never gets there and is
	 * released once the SF-aware grace has passed.
	 */
	atomic_t preamble_seen_at_ms;

	/* k_uptime ms at which rx_packet_active was set, 0 when not timing.
	 * Continuous RX has no symbol timer, so a header whose packet never
	 * completes would otherwise hold the TX gate closed forever.
	 */
	atomic_t header_seen_at_ms;

	/* k_uptime ms of a raw HEADER_VALID seen by sx126x_zc_is_receiving()
	 * before the interrupt work set the latch, 0 when not tracking.
	 * Bounds the case where DIO1 interrupts stop arriving at all.
	 */
	atomic_t raw_header_seen_at_ms;

	/* Parked-RX watchdog.  StopTimerOnPreamble=1 means a false preamble
	 * detect parks the chip in full RX (AN1200.36 sec 3) with no IRQ:
	 * nothing is lost but duty cycling stops.  Two consecutive sightings
	 * of PREAMBLE_DETECTED without HEADER_VALID re-arm the cycle.
	 */
	struct k_work_delayable dc_watchdog_work;
	uint8_t dc_watchdog_strikes;

	/* Duty-cycle preamble false positives: RX_TX_TIMEOUT in duty-cycle
	 * RX, and watchdog re-arms.
	 */
	atomic_t dc_timeout_restarts;

#ifdef CONFIG_ZEPHCORE_LORA_RETENTION_DEBUG
	/* Retention-list verification tally (sx126x_zc_retention_debug_check) */
	uint32_t retention_checks;
	uint32_t retention_fails;
#endif

	/* CAD verdict, signalled by the DIO1 interrupt while a CAD runs */
	struct k_sem cad_sem;
	atomic_t cad_waiting;

	/* Adaptive-CAD offset applied to the base detPeak on every LBT CAD
	 * (sx126x_zc_cad_set_peak_offset).
	 */
	int8_t cad_peak_offset;

	/* CAD_RX probe bookkeeping.  A positive probe keeps listening on the
	 * signal it found, for at most a maximum-length packet, and
	 * cad_rx_state records how that ended:
	 *   IDLE     nothing in flight
	 *   ARMED    positive CAD, listening
	 *   PACKET   RX_DONE or CRC_ERR arrived: the detection was real
	 *   PREAMBLE window over, a preamble, header or header error seen
	 *   TMOUT    window over with nothing seen at all
	 * cad_rx_signal records the "seen" part; every IRQ status read notes
	 * it.  cad_rx_work closes the window and gives back the receive mode
	 * in cad_rx_return.  Consumed by sx126x_zc_cad_rx_outcome().
	 */
	atomic_t cad_rx_state;
	atomic_t cad_rx_signal;
	struct k_work_delayable cad_rx_work;
	struct sx126x_zc_rx_ctx cad_rx_return;

	/* LBT diagnostics, read by sx126x_zc_lbt_rx_evidence(): what the receiver
	 * had latched just before the last pre-TX CAD (SX126X_LBT_PRE_* flags),
	 * and the last preamble that produced no HEADER_VALID within the grace
	 * (its first-seen k_uptime ms, 0 = none yet) with a running count.
	 */
	atomic_t lbt_pre_flags;
	atomic_t foreign_pre_ms;
	atomic_t foreign_pre_count;
};

#endif /* ZEPHCORE_DRIVERS_LORA_SX126X_ZC_H_ */
