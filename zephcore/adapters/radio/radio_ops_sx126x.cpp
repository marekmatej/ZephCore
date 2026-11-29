/*
 * SPDX-License-Identifier: MIT
 * SX126x family (SX1261/2/8, LLCC68) for LoRaRadio, through the sx126x_zc driver.
 */

#include "LoRaRadioOps.h"

extern "C" {
#include <zephyr/drivers/lora/sx126x_zc_ext.h>
}

namespace mesh {

/* The one family with the jammed-AGC fault, so reset_agc is set (the remedy
 * re-issues CalibrateImage itself); drift recalibration is not specified by
 * the datasheet, so recalibrate stays NULL. */
const LoRaRadioOps kLoRaRadioOps = {
	.loramac_node = false,
	.rssi_inst = sx126x_zc_get_rssi_inst,
	.rssi_burst = nullptr,
	.is_receiving = sx126x_zc_is_receiving,
	.set_rx_boost = sx126x_zc_set_rx_boost,
	.set_fem_rx = sx126x_zc_set_fem_rx_enable,
	.is_chip_busy = sx126x_zc_is_chip_busy,
	.wakeup_time_us = sx126x_zc_get_wakeup_time_us,
	.dc_restarts = sx126x_zc_get_dc_timeout_restarts,
	.reset_dc_restarts = sx126x_zc_reset_dc_timeout_restarts,
	.reset_agc = sx126x_zc_reset_agc,
	.recalibrate = nullptr,
	.cad_probe = sx126x_zc_cad_probe,
	.cad_rx_outcome = sx126x_zc_cad_rx_outcome,
	.cad_rx_timeout_ms = sx126x_zc_cad_rx_timeout_ms,
	.cad_set_peak_offset = sx126x_zc_cad_set_peak_offset,
	.cad_base_peak = sx126x_zc_cad_base_peak,
	.cad_peak_min = sx126x_zc_cad_peak_min,
	.cad_peak_max = sx126x_zc_cad_peak_max,
	.side_detectors = nullptr,
	.reset_stats = nullptr,
	.format_freq_error = nullptr,
	.lbt_rx_evidence = sx126x_zc_lbt_rx_evidence,
	.last_snr_x4 = sx126x_zc_get_last_snr_x4,
};

} /* namespace mesh */
