/*
 * Copyright (c) 2026 Carlo Caione <ccaione@baylibre.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * ZephCore's SX126x driver: Zephyr's drivers/lora/native/sx126x with the
 * ZephCore changes, on Zephyr's native LoRa operation layer
 * (drivers/lora/native/common/lora_radio.c), which it uses unmodified.
 * docs/adr/0013-sx126x-local-driver-on-lora-radio.md.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/lora.h>
#include <errno.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/byteorder.h>

#include "sx126x_zc.h"
#include <zephyr/drivers/lora/sx126x_zc_ext.h>
#include <zephyr/drivers/lora/zc_lora_timing.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(sx126x_zc, CONFIG_LORA_LOG_LEVEL);

/* Dedicated DIO1 work queue -- keeps LoRa interrupt processing off the
 * system work queue so USB/BLE/timer work items cannot delay packet RX. */
#define SX126X_DIO1_WQ_STACK_SIZE 2560
K_THREAD_STACK_DEFINE(sx126x_zc_dio1_wq_stack, SX126X_DIO1_WQ_STACK_SIZE);

/* PA ramp time handed to SetTxParams at every site that programs TX power.
 *
 * Deliberately 800 us where RadioLib, loramac-node and Arduino MeshCore all
 * use 200 us -- do not "fix" this back to match them without reading the
 * following, and do not change one call site alone: two writers disagreeing
 * on the ramp would make TX spectral behaviour depend on which ran last.
 *
 * What it buys: a slower PA envelope puts less spectral energy at the burst
 * edges, which is mask margin (ETSI EN 300 220 / FCC) at TX start and stop.
 * That is worth most on the boards carrying an external PA or FEM, where
 * splatter gets amplified along with the wanted signal.
 *
 * What it does NOT buy, despite being an easy assumption: any link-budget or
 * noise-immunity benefit.  Ramp time shapes our own transmitter's skirts.  It
 * does not raise TX power, change what a distant receiver hears in-band, or
 * help its demodulator.  The only way it helps anyone's reception is by not
 * desensitising a CO-SITED or adjacent-channel radio -- real on a hilltop
 * with several co-located nodes, negligible between nodes kilometres apart.
 *
 * What it costs: 600 us more TX startup than the 200 us default, and nothing
 * else.  The ramp completes before modulation begins -- the chip holds BUSY
 * after SetTx until ramp-up is done, which is why RadioLib waits on exactly
 * that edge -- so it consumes no preamble symbols at any SF/BW and does not
 * eat into the RX duty-cycle preamble budget.  Airtime is unchanged; both
 * reference stacks likewise exclude ramp from their time-on-air maths.  The
 * one behavioural side effect is that the gap between "LBT reports the
 * channel clear" and "we are actually radiating" grows by those 600 us,
 * which is negligible against a contention window measured in milliseconds.
 */
#define SX126X_TX_RAMP_TIME SX126X_RAMP_800_US

#define SX126X_SF56_MIN_PREAMBLE_LEN	12

static int bandwidth_to_reg(enum lora_signal_bandwidth bw, uint8_t *reg)
{
	switch (bw) {
	case BW_7_KHZ:
		*reg = SX126X_LORA_BW_7_8;
		return 0;
	case BW_10_KHZ:
		*reg = SX126X_LORA_BW_10_4;
		return 0;
	case BW_15_KHZ:
		*reg = SX126X_LORA_BW_15_6;
		return 0;
	case BW_20_KHZ:
		*reg = SX126X_LORA_BW_20_8;
		return 0;
	case BW_31_KHZ:
		*reg = SX126X_LORA_BW_31_25;
		return 0;
	case BW_41_KHZ:
		*reg = SX126X_LORA_BW_41_7;
		return 0;
	case BW_62_KHZ:
		*reg = SX126X_LORA_BW_62_5;
		return 0;
	case BW_125_KHZ:
		*reg = SX126X_LORA_BW_125;
		return 0;
	case BW_250_KHZ:
		*reg = SX126X_LORA_BW_250;
		return 0;
	case BW_500_KHZ:
		*reg = SX126X_LORA_BW_500;
		return 0;
	default:
		return -EINVAL;
	}
}

static int bandwidth_to_hz(enum lora_signal_bandwidth bw, uint32_t *bw_hz)
{
	uint8_t reg;

	/* Only the bandwidths this chip has, at their true width: the shared
	 * table (zc_lora_timing.h), not the datasheet's figures rounded to
	 * 10 Hz, which put SF8/BW15.6 on the wrong side of the LDRO threshold.
	 */
	if (bandwidth_to_reg(bw, &reg) < 0) {
		return -EINVAL;
	}
	*bw_hz = zc_lora_bw_hz((uint16_t)bw);
	return 0;
}

/* Reset all software state that indicates "we are currently receiving":
 * the rx_packet_active latch (and its deadline timestamp), the
 * preamble-grace timestamp and the raw-HEADER_VALID deadline.  Paired write
 * so the fields never drift out of sync.  Called from every RX (re)start
 * site, every terminal-event handler (RX_DONE / CRC_ERR / RX_TX_TIMEOUT),
 * and on TX-state entry. */
/* cad_rx_state values -- see the field comment in sx126x_zc.h. */
#define SX126X_CAD_RX_IDLE   0
#define SX126X_CAD_RX_ARMED  1
#define SX126X_CAD_RX_PACKET   2
#define SX126X_CAD_RX_TMOUT    3
#define SX126X_CAD_RX_PREAMBLE 4

/* Resolve an in-flight CAD_RX with the terminal event that just arrived.
 * A no-op unless a CAD_RX is actually armed, so the packet path pays one
 * atomic compare for it.  Returns true when this call is the one that
 * resolved it, which is how sx126x_zc_handle_irq_timeout() tells the probe's own
 * cadTimeout apart from a duty-cycle timeout raising the identical IRQ. */
static inline bool sx126x_zc_cad_rx_resolve(struct sx126x_zc_data *data, int outcome)
{
	return atomic_cas(&data->cad_rx_state, SX126X_CAD_RX_ARMED, outcome);
}

/* Called with every IRQ status read: while a CAD_RX is armed, a preamble,
 * header or header error in the status means a LoRa transmitter was there,
 * whether or not anything decodes. */
static inline void sx126x_zc_cad_rx_note(struct sx126x_zc_data *data, uint16_t irq)
{
	if ((irq & (SX126X_IRQ_PREAMBLE_DETECTED | SX126X_IRQ_HEADER_VALID |
		    SX126X_IRQ_HEADER_ERR)) &&
	    atomic_get(&data->cad_rx_state) == SX126X_CAD_RX_ARMED) {
		atomic_set(&data->cad_rx_signal, 1);
	}
}

static inline void sx126x_zc_reset_rx_busy_signals(struct sx126x_zc_data *data)
{
	data->rx_packet_active = false;
	atomic_set(&data->preamble_seen_at_ms, 0);
	atomic_set(&data->header_seen_at_ms, 0);
	atomic_set(&data->raw_header_seen_at_ms, 0);
}

/* Grace period for the PREAMBLE_DETECTED -> HEADER_VALID gap, SF/BW-aware.
 * (preamble_len + 8) symbols covers worst-case (early-detect at ~4 syms)
 * preamble remainder + sync word (4.25 sym) + header decode (~5 sym) plus
 * a safety margin.  Used by sx126x_zc_is_receiving() as the timeout after
 * which a sticky PREAMBLE_DETECTED bit is assumed to be a foreign sync
 * word and explicitly cleared. */
static uint32_t sx126x_zc_preamble_grace_ms(struct sx126x_zc_data *data)
{
	uint32_t bw_hz;

	if (bandwidth_to_hz(data->config.bandwidth, &bw_hz) < 0) {
		bw_hz = 0;  /* unconfigured: the helper's safe default */
	}
	return zc_lora_preamble_grace_ms((uint8_t)data->config.datarate, bw_hz,
					 data->config.preamble_len);
}

/* Upper bound on the payload phase: airtime of a maximum-length (255 byte)
 * explicit-header packet at the current SF/BW, worst-case coding rate 4/8,
 * plus margin.  Used by sx126x_zc_is_receiving() to bound the lifetime of the
 * rx_packet_active latch.
 *
 * Why the latch needs a deadline at all: it is cleared only by a terminal IRQ
 * (RX_DONE / CRC_ERR / RX_TX_TIMEOUT) or an RX (re)start.  In continuous RX
 * (SX126X_RX_TIMEOUT_CONTINUOUS) there is no symbol timer, so none of those is
 * guaranteed to arrive -- a HEADER_VALID that never completes would pin the TX
 * gate true forever and silently mute the node until reboot.  (The parked-RX
 * watchdog cannot cover this: it is duty-cycle only and deliberately treats
 * rx_packet_active as a legitimate in-flight packet.)  Mirrors the payload
 * deadline Arduino MeshCore added in 79ef74ea / 0bd871cd.
 *
 * Deliberately generous: this is a stuck-state safety net, and clearing the
 * latch early would let TX start on top of a packet that is still arriving.
 * The low-data-rate-optimisation term is pinned at 1 (rather than read from
 * the modem config) because DE=1 yields the larger symbol count of the two,
 * i.e. the safer bound. */
static uint32_t sx126x_zc_max_payload_ms(struct sx126x_zc_data *data)
{
	uint32_t bw_hz;

	if (bandwidth_to_hz(data->config.bandwidth, &bw_hz) < 0) {
		bw_hz = 0;  /* unconfigured: the helper's safe default */
	}
	return zc_lora_max_payload_ms((uint8_t)data->config.datarate, bw_hz);
}

static bool should_enable_ldro(enum lora_datarate sf, enum lora_signal_bandwidth bw,
			       const struct sx126x_zc_hal_config *config)
{
	uint32_t bw_hz;
	int ret;

	if (config->force_ldro) {
		return true;
	}

	ret = bandwidth_to_hz(bw, &bw_hz);
	__ASSERT_NO_MSG(ret == 0);
	/* Symbol time above 16.38 ms: the rule every radio family shares. */
	return zc_lora_ldro((uint8_t)sf, bw_hz);
}

static int sx126x_zc_validate_config(const struct device *dev, const struct lora_modem_config *config)
{
	uint8_t bw_reg;
	const struct sx126x_zc_hal_config *hal_config = dev->config;

	/* Check modulation parameters for LLCC68 */
	if (DT_HAS_COMPAT_STATUS_OKAY(semtech_llcc68) && hal_config->variant == SX126X_LLCC68) {
		if (config->bandwidth == BW_125_KHZ) {
			if (config->datarate > SF_9) {
				LOG_ERR("Invalid datarate for LLCC68");
				return -EINVAL;
			}
		} else if (config->bandwidth == BW_250_KHZ) {
			if (config->datarate > SF_10) {
				LOG_ERR("Invalid datarate for LLCC68");
				return -EINVAL;
			}
		} else if (config->bandwidth == BW_500_KHZ) {
			if (config->datarate > SF_11) {
				LOG_ERR("Invalid datarate for LLCC68");
				return -EINVAL;
			}
		} else {
			LOG_ERR("Invalid bandwidth for LLCC68");
			return -EINVAL;
		}
	}

	if (bandwidth_to_reg(config->bandwidth, &bw_reg) < 0) {
		LOG_ERR("Unsupported bandwidth: %d kHz", config->bandwidth);
		return -EINVAL;
	}

	return 0;
}

static int sx126x_zc_set_standby(const struct device *dev, uint8_t mode)
{
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_STANDBY, &mode, 1);
}

static int sx126x_zc_set_regulator_mode(const struct device *dev, uint8_t mode)
{
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_REGULATOR_MODE, &mode, 1);
}

static int sx126x_zc_set_buffer_base_address(const struct device *dev,
					  uint8_t tx_base, uint8_t rx_base)
{
	uint8_t buf[2] = { tx_base, rx_base };

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_BUFFER_BASE_ADDRESS, buf, 2);
}

static int sx126x_zc_set_packet_type(const struct device *dev, uint8_t type)
{
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_PACKET_TYPE, &type, 1);
}

static int sx126x_zc_set_dio_irq_params(const struct device *dev,
				     uint16_t irq_mask, uint16_t dio1_mask,
				     uint16_t dio2_mask, uint16_t dio3_mask)
{
	uint8_t buf[8];

	sys_put_be16(irq_mask, &buf[0]);
	sys_put_be16(dio1_mask, &buf[2]);
	sys_put_be16(dio2_mask, &buf[4]);
	sys_put_be16(dio3_mask, &buf[6]);

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_DIO_IRQ_PARAMS, buf, 8);
}

static int sx126x_zc_clear_irq_status(const struct device *dev, uint16_t mask)
{
	uint8_t buf[2];

	sys_put_be16(mask, buf);
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_CLR_IRQ_STATUS, buf, 2);
}

static int sx126x_zc_get_irq_status(const struct device *dev, uint16_t *status)
{
	uint8_t buf[2];
	int ret;

	ret = sx126x_zc_hal_read_cmd(dev, SX126X_CMD_GET_IRQ_STATUS, buf, 2);
	if (ret == 0) {
		*status = ((uint16_t)buf[0] << 8) | buf[1];
	}

	return ret;
}

static int sx126x_zc_set_dio2_as_rf_switch(const struct device *dev, bool enable)
{
	uint8_t val = enable;

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_DIO2_AS_RF_SWITCH, &val, 1);
}

static int sx126x_zc_set_dio3_as_tcxo_ctrl(const struct device *dev,
					uint8_t voltage, uint32_t timeout_ms)
{
	/* Timeout in units of 15.625 us */
	uint32_t timeout = SX126X_MS_TO_TIMEOUT(timeout_ms);
	uint8_t buf[4];

	buf[0] = voltage;
	sys_put_be24(timeout, &buf[1]);

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_DIO3_AS_TCXO_CTRL, buf, 4);
}

static int sx126x_zc_calibrate(const struct device *dev, uint8_t mask)
{
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_CALIBRATE, &mask, 1);
}

static int sx126x_zc_calibrate_image(const struct device *dev, uint32_t freq)
{
	uint8_t buf[2];

	if (freq > 900000000) {
		buf[0] = 0xE1;
		buf[1] = 0xE9;
	} else if (freq > 850000000) {
		buf[0] = 0xD7;
		buf[1] = 0xDB;
	} else if (freq > 770000000) {
		buf[0] = 0xC1;
		buf[1] = 0xC5;
	} else if (freq > 460000000) {
		buf[0] = 0x75;
		buf[1] = 0x81;
	} else {
		buf[0] = 0x6B;
		buf[1] = 0x6F;
	}

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_CALIBRATE_IMAGE, buf, 2);
}

static int sx126x_zc_set_rf_frequency(const struct device *dev, uint32_t freq)
{
	uint32_t freq_reg = SX126X_FREQ_TO_REG(freq);
	uint8_t buf[4];

	sys_put_be32(freq_reg, buf);

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_RF_FREQUENCY, buf, 4);
}

static int sx126x_zc_set_modulation_params(const struct device *dev,
					uint8_t sf, uint8_t bw, uint8_t cr,
					bool ldro)
{
	uint8_t buf[4] = { sf, bw, cr, ldro };

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_MODULATION_PARAMS, buf, 4);
}

/*
 * Workaround — Modulation Quality with 500 kHz LoRa Bandwidth
 * (DS_SX1261-2_V1.2, chapter 15.1)
 *
 * Must be called before each packet transmission. The bit is cleared only
 * for 500 kHz LoRa; every other LoRa bandwidth and every GFSK setup wants
 * it set.
 */
/* The bit is cleared for one LoRa bandwidth and set for everything else,
 * GFSK included (DS.SX1261-2.W.APP Rev 2.2, 15.1).
 */
static int sx126x_zc_apply_tx_modulation_workaround(const struct device *dev, bool lora_bw_500)
{
	uint8_t reg_val;
	int ret;

	ret = sx126x_zc_hal_read_regs(dev, SX126X_REG_TX_MODULATION, &reg_val, 1);
	if (ret < 0) {
		return ret;
	}

	if (lora_bw_500) {
		reg_val &= ~BIT(2);
	} else {
		reg_val |= BIT(2);
	}

	return sx126x_zc_hal_write_regs(dev, SX126X_REG_TX_MODULATION, &reg_val, 1);
}

static int sx126x_zc_set_packet_params(const struct device *dev,
				    uint16_t preamble_len, uint8_t header_type,
				    uint8_t payload_len, uint8_t crc_mode,
				    uint8_t invert_iq)
{
	uint8_t buf[6];
	uint8_t reg_val;
	int ret;

	sys_put_be16(preamble_len, &buf[0]);
	buf[2] = header_type;
	buf[3] = payload_len;
	buf[4] = crc_mode;
	buf[5] = invert_iq;

	ret = sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_PACKET_PARAMS, buf, 6);
	if (ret < 0) {
		return ret;
	}

	/*
	 * Workaround — Optimizing the Inverted IQ Operation
	 * (DS_SX1261-2_V1.2, chapter 15.4)
	 */
	ret = sx126x_zc_hal_read_regs(dev, SX126X_REG_IQ_POLARITY, &reg_val, 1);
	if (ret < 0) {
		return ret;
	}

	if (invert_iq == SX126X_LORA_IQ_INVERTED) {
		reg_val &= ~BIT(2);
	} else {
		reg_val |= BIT(2);
	}

	return sx126x_zc_hal_write_regs(dev, SX126X_REG_IQ_POLARITY, &reg_val, 1);
}

static int sx126x_zc_set_sync_word(const struct device *dev, const struct lora_modem_config *config)
{
	uint16_t sync_word;
	uint8_t buf[2];

	if (config->sync_word) {
		/* Matching behaviour for other LoRa backends */
		sync_word = 0x0404 | ((config->sync_word & 0xF0) << 8) |
			    ((config->sync_word & 0x0F) << 4);
	} else {
		sync_word = config->public_network ? SX126X_LORA_SYNC_WORD_PUBLIC
						   : SX126X_LORA_SYNC_WORD_PRIVATE;
	}

	sys_put_be16(sync_word, buf);
	return sx126x_zc_hal_write_regs(dev, SX126X_REG_LORA_SYNC_WORD_MSB, buf, 2);
}

/* RSSI / AGC band calibration (DS Sec 6.1.6, Table 6-4).
 *
 * Semtech: "The power seen by the SX1261/2 analog front-end is affected by
 * external components such as the matching network and RF switches.  An
 * incorrect RSSI results in a sensitivity degradation in (G)FSK mode and an
 * incorrect gain selection in LoRa and GFSK mode.  An incorrect gain can
 * result in a missed detection (packet loss) or decreased resistance to
 * interference."  So this is an RX-performance register set, not telemetry
 * cosmetics.
 *
 * The chip ships calibrated for 868-915 MHz on the Semtech EVK, which is why
 * the high-band tunes are all zero -- writing them is a no-op against a fresh
 * chip and exists only so that a runtime band change (`set freq`) restores
 * them after a low-band build has installed the other set.
 *
 * IMPORTANT: the low-band column is the datasheet's 470-490 MHz EVK
 * calibration.  It is NOT a 433 MHz calibration -- Semtech publishes no such
 * column.  Applying it below 600 MHz is "the nearest published values for a
 * low band" and is expected to beat leaving the 868-915 calibration in place,
 * but a true 433 MHz figure needs the DS Sec 6.1.6 generator sweep on real
 * hardware.  Do not present these numbers as calibrated for 433.
 */
struct sx126x_zc_agc_band_cal {
	uint8_t rssi_meas_cal_h;                          /* 0x089C, bits 4:0 */
	uint8_t rssi_meas_cal_l;                          /* 0x089D */
	uint8_t gforst_powthr;                            /* 0x08B9 */
	uint8_t sensi_adjust;                             /* 0x08AC, bits 7:2 */
	uint8_t gain_tune[SX126X_AGC_GAIN_TUNE_LEN];      /* 0x08F5 .. 0x08FB */
};

static const struct sx126x_zc_agc_band_cal sx126x_zc_agc_cal_high = {
	.rssi_meas_cal_h = 0x01,
	.rssi_meas_cal_l = 0x53,
	.gforst_powthr   = 0x0A,
	.sensi_adjust    = SX126X_AGC_SENSI_ADJUST_HIGH_BAND,
	.gain_tune       = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
};

static const struct sx126x_zc_agc_band_cal sx126x_zc_agc_cal_low = {
	.rssi_meas_cal_h = 0x01,
	.rssi_meas_cal_l = 0x27,
	.gforst_powthr   = 0x04,
	.sensi_adjust    = SX126X_AGC_SENSI_ADJUST_LOW_BAND,
	/* GainTune_1_2, _3_4, _5_6, _7_8, _9_10, _11_12, _13 */
	.gain_tune       = { 0xDE, 0xE2, 0x32, 0x44, 0x33, 0x34, 0x04 },
};

/* Band split.  The datasheet only characterises 470-490 and 868-915, so any
 * threshold between them is a judgement call; 600 MHz sits clear of both the
 * 433/470 group and the 779/868/915 group that sx126x_zc_calibrate_image()
 * already distinguishes. */
#define SX126X_AGC_LOW_BAND_MAX_HZ 600000000

static const struct sx126x_zc_agc_band_cal *sx126x_zc_agc_cal_for(uint32_t freq)
{
	return (freq < SX126X_AGC_LOW_BAND_MAX_HZ) ? &sx126x_zc_agc_cal_low
						   : &sx126x_zc_agc_cal_high;
}

/* Apply the band's RSSI/AGC calibration.  Caches AgcSensiAdjust for the RX
 * gain writes, which share register 0x08AC, but does NOT touch 0x08AC itself
 * -- sx126x_zc_set_rx_gain() owns that register and runs later in
 * sx126x_zc_apply_lora_config(). */
static int sx126x_zc_apply_agc_band_cal(const struct device *dev, uint32_t freq)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_agc_band_cal *cal = sx126x_zc_agc_cal_for(freq);
	uint8_t val;
	int ret;

	data->agc_sensi_adjust = cal->sensi_adjust;

	/* Bits 4:0 only -- preserve the rest of 0x089C. */
	ret = sx126x_zc_hal_read_regs(dev, SX126X_REG_AGC_RSSI_MEAS_CAL_H, &val, 1);
	if (ret < 0) {
		return ret;
	}
	val = (val & ~0x1FU) | (cal->rssi_meas_cal_h & 0x1FU);
	ret = sx126x_zc_hal_write_regs(dev, SX126X_REG_AGC_RSSI_MEAS_CAL_H, &val, 1);
	if (ret < 0) {
		return ret;
	}

	val = cal->rssi_meas_cal_l;
	ret = sx126x_zc_hal_write_regs(dev, SX126X_REG_AGC_RSSI_MEAS_CAL_L, &val, 1);
	if (ret < 0) {
		return ret;
	}

	val = cal->gforst_powthr;
	ret = sx126x_zc_hal_write_regs(dev, SX126X_REG_AGC_GFORST_POWTHR, &val, 1);
	if (ret < 0) {
		return ret;
	}

	return sx126x_zc_hal_write_regs(dev, SX126X_REG_AGC_GAIN_TUNE_1_2,
				     cal->gain_tune,
				     SX126X_AGC_GAIN_TUNE_LEN);
}

/* Byte to write to 0x08AC: band AgcSensiAdjust in bits 7:2, gain mode in 1:0. */
static uint8_t sx126x_zc_rx_gain_byte(const struct device *dev, bool boosted)
{
	struct sx126x_zc_data *data = dev->data;

	return SX126X_RX_GAIN_VAL(data->agc_sensi_adjust, boosted);
}

static int sx126x_zc_set_rx_gain(const struct device *dev, bool boosted)
{
	uint8_t val = sx126x_zc_rx_gain_byte(dev, boosted);

	/* Host-driven RX paths re-apply the desired gain right after SetRx
	 * (after BUSY goes low, before any preamble can arrive) in
	 * sx126x_zc_rx_start().  Note that DS sec 9.6 documents
	 * the gain being lost on *warm-start wake from sleep* only -- it does
	 * not say SetRx clears it -- so that re-apply is cheap insurance
	 * rather than a documented requirement, and is kept on that basis.
	 * Duty-cycle mode is the case the datasheet does cover: its sleep->RX
	 * wakes are chip-internal warm starts the host never sees, which is
	 * why 0x08AC is in the retention list installed by
	 * sx126x_zc_install_retention_list() at chip init. */
	return sx126x_zc_hal_write_regs(dev, SX126X_REG_RX_GAIN, &val, 1);
}

static int sx126x_zc_set_tx(const struct device *dev, uint32_t timeout_ms)
{
	uint32_t timeout = SX126X_MS_TO_TIMEOUT(timeout_ms);
	uint8_t buf[3];

	sys_put_be24(timeout, buf);
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_TX, buf, 3);
}

static int sx126x_zc_set_stop_timer_on_preamble(const struct device *dev,
					    bool enable)
{
	uint8_t val = enable;

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_STOP_TIMER_ON_PREAMBLE,
				    &val, 1);
}

static int sx126x_zc_set_rx_duty_cycle(const struct device *dev,
				    uint32_t rx_period, uint32_t sleep_period)
{
	uint8_t buf[6];
	int ret;

	sys_put_be24(rx_period, &buf[0]);
	sys_put_be24(sleep_period, &buf[3]);

	ret = sx126x_zc_set_stop_timer_on_preamble(dev, true);
	if (ret < 0) {
		return ret;
	}

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_RX_DUTY_CYCLE, buf, 6);
}

static int sx126x_zc_set_rx(const struct device *dev, uint32_t timeout_ms)
{
	uint32_t timeout;

	if (timeout_ms == 0) {
		timeout = SX126X_RX_TIMEOUT_CONTINUOUS;
	} else {
		timeout = SX126X_MS_TO_TIMEOUT(timeout_ms);
	}

	uint8_t buf[3];

	sys_put_be24(timeout, buf);
	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_RX, buf, 3);
}

static int sx126x_zc_get_rx_buffer_status(const struct device *dev,
				       uint8_t *payload_len, uint8_t *offset)
{
	uint8_t buf[2];
	int ret;

	ret = sx126x_zc_hal_read_cmd(dev, SX126X_CMD_GET_RX_BUFFER_STATUS, buf, 2);
	if (ret == 0) {
		*payload_len = buf[0];
		*offset = buf[1];
	}

	return ret;
}

static int sx126x_zc_get_packet_status(const struct device *dev,
				    int16_t *rssi, int8_t *snr)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t buf[3];
	int ret;

	ret = sx126x_zc_hal_read_cmd(dev, SX126X_CMD_GET_PACKET_STATUS, buf, 3);
	if (ret == 0) {
		/* RSSI is -value/2 dBm */
		*rssi = -((int16_t)buf[0] >> 1);
		/* SNR is value/4 dB (signed) */
		*snr = ((int8_t)buf[1]) >> 2;
		/* The API above carries whole dB; keep the quarter-dB reading
		 * for sx126x_zc_get_last_snr_x4().
		 */
		data->last_snr_x4 = (int8_t)buf[1];
	}

	return ret;
}

/*
 * Add a register to the chip's internal retention list so its value
 * survives warm-start sleep cycles (STDBY_RC -> SLEEP -> STDBY_RC).
 */
static int sx126x_zc_add_reg_to_retention(const struct device *dev, uint16_t addr)
{
	uint8_t buf[9];
	uint8_t n;
	int ret;

	ret = sx126x_zc_hal_read_regs(dev, SX126X_REG_RETENTION_LIST, buf, sizeof(buf));
	if (ret < 0) {
		return ret;
	}

	n = buf[0];

	/* A blank or corrupt count byte would otherwise be taken as a live
	 * entry count and index past the end of buf[]. */
	if (n > SX126X_MAX_RETENTION_REGS) {
		n = 0;
	}

	for (uint8_t i = 0; i < n; i++) {
		if (sys_get_be16(&buf[1 + 2 * i]) == addr) {
			return 0;
		}
	}

	if (n >= SX126X_MAX_RETENTION_REGS) {
		LOG_ERR("Retention list full");
		return -ENOSPC;
	}

	buf[0] = n + 1;
	sys_put_be16(addr, &buf[1 + 2 * n]);

	return sx126x_zc_hal_write_regs(dev, SX126X_REG_RETENTION_LIST, buf, sizeof(buf));
}

static int sx126x_zc_clear_device_errors(const struct device *dev)
{
	const uint8_t buf[2] = {0};

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_CLR_DEVICE_ERRORS, buf, sizeof(buf));
}

/* The registers that must survive a warm-start wake.
 *
 * 0x08AC (Rx gain): DS sec 9.6 calls this mandatory when using
 * SetRxDutyCycle.  Without it every window after the first sleep reverts to
 * power-saving gain (-3 dB sensitivity) with no way for the host to
 * intervene, because those sleep->RX transitions are chip-internal.
 *
 * 0x0889 (Tx modulation): carries the sec 15.1 500 kHz workaround, which is
 * otherwise lost on the same wakes.
 *
 * 0x08B5 (CONFIG_ZEPHCORE_SX126X_HELTEC_REG_PATCH only): bit 0 is the Heltec
 * RX workaround set by sx126x_zc_apply_heltec_rx_patch(), lost on the same wakes. */
#ifdef CONFIG_ZEPHCORE_LORA_RETENTION_DEBUG
/* Does installing the retention list once actually hold?
 *
 * The list is what restores 0x08AC across the chip-internal sleep->RX wakes of
 * SetRxDutyCycle.  Those wakes are invisible to the host, so if the list is
 * lost, every window after the first sleep listens at power-saving gain -- a
 * silent 3 dB with nothing in the log.  This check is what makes it visible.
 *
 * Called from sx126x_zc_rx_read() *before* the re-arm rewrites the gain,
 * so what it observes is the gain the packet was actually received with rather
 * than the one we are about to reapply.  That placement costs two SPI reads
 * inside the duty-cycle deaf window, which is why this is a debug-only build
 * option: it perturbs the timing of the thing it measures, but not the gain.
 *
 * At install time the modem is not configured yet, so the gain half is
 * skipped and only the list is checked. */
static void sx126x_zc_retention_debug_check(const struct device *dev,
					 const char *when, bool check_gain)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t list[1 + 2 * SX126X_MAX_RETENTION_REGS];
	uint8_t gain = 0, want = 0;
	bool bad;

	if (sx126x_zc_hal_read_regs(dev, SX126X_REG_RETENTION_LIST,
				 list, sizeof(list)) < 0) {
		LOG_WRN("retention[%s]: list readback failed", when);
		return;
	}

	bad = (list[0] !=
	       (IS_ENABLED(CONFIG_ZEPHCORE_SX126X_HELTEC_REG_PATCH) ? 3 : 2)) ||
	      (sys_get_be16(&list[1]) != SX126X_REG_RX_GAIN) ||
	      (sys_get_be16(&list[3]) != SX126X_REG_TX_MODULATION) ||
	      (IS_ENABLED(CONFIG_ZEPHCORE_SX126X_HELTEC_REG_PATCH) &&
	       sys_get_be16(&list[5]) != 0x08B5);

	if (check_gain) {
		want = sx126x_zc_rx_gain_byte(dev, data->rx_boost_enabled);
		if (sx126x_zc_hal_read_regs(dev, SX126X_REG_RX_GAIN, &gain, 1) < 0) {
			LOG_WRN("retention[%s]: gain readback failed", when);
			return;
		}
		bad = bad || (gain != want);
		data->retention_checks++;
		if (bad) {
			data->retention_fails++;
		}
	}

	if (bad) {
		LOG_WRN("retention[%s]: FAIL n=%u [0]=0x%04X [1]=0x%04X gain=0x%02X want=0x%02X (%u of %u bad)",
			when, list[0], sys_get_be16(&list[1]),
			sys_get_be16(&list[3]), gain, want,
			data->retention_fails, data->retention_checks);
		return;
	}

	if (!check_gain) {
		LOG_INF("retention[%s]: list ok n=%u [0]=0x%04X [1]=0x%04X",
			when, list[0], sys_get_be16(&list[1]),
			sys_get_be16(&list[3]));
	} else if (data->retention_checks == 1U ||
		   (data->retention_checks % 64U) == 0U) {
		LOG_INF("retention[%s]: ok gain=0x%02X (%u checked, %u bad)",
			when, gain, data->retention_checks,
			data->retention_fails);
	}
}
#else
#define sx126x_zc_retention_debug_check(dev, when, check_gain) ((void)0)
#endif /* CONFIG_ZEPHCORE_LORA_RETENTION_DEBUG */

static int sx126x_zc_apply_heltec_rx_patch(const struct device *dev)
{
	if (!IS_ENABLED(CONFIG_ZEPHCORE_SX126X_HELTEC_REG_PATCH)) {
		return 0;
	}

	uint8_t value;
	int ret = sx126x_zc_hal_read_regs(dev, 0x08B5, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value |= 0x01;
	return sx126x_zc_hal_write_regs(dev, 0x08B5, &value, 1);
}

static int sx126x_zc_install_retention_list(const struct device *dev)
{
	int ret = sx126x_zc_add_reg_to_retention(dev, SX126X_REG_RX_GAIN);
	if (ret < 0) {
		return ret;
	}
	ret = sx126x_zc_add_reg_to_retention(dev, SX126X_REG_TX_MODULATION);
	if (ret < 0) {
		return ret;
	}
	if (IS_ENABLED(CONFIG_ZEPHCORE_SX126X_HELTEC_REG_PATCH)) {
		ret = sx126x_zc_add_reg_to_retention(dev, 0x08B5);
		if (ret < 0) {
			return ret;
		}
		ret = sx126x_zc_apply_heltec_rx_patch(dev);
		if (ret < 0) {
			return ret;
		}
	}
	sx126x_zc_retention_debug_check(dev, "install", false);
	return 0;
}

static int sx126x_zc_chip_init(const struct device *dev)
{
	const struct sx126x_zc_hal_config *config = dev->config;
	int ret;

	/* Hardware reset */
	ret = sx126x_zc_hal_reset(dev);
	if (ret < 0) {
		LOG_ERR("Reset failed: %d", ret);
		return ret;
	}

	/* Set standby mode */
	ret = sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
	if (ret < 0) {
		LOG_ERR("Set standby failed: %d", ret);
		return ret;
	}

	/* Configure TCXO if enabled */
	if (config->dio3_tcxo_enable) {
		ret = sx126x_zc_set_dio3_as_tcxo_ctrl(dev, config->dio3_tcxo_voltage,
						   config->tcxo_startup_delay_ms);
		if (ret < 0) {
			LOG_ERR("Set TCXO failed: %d", ret);
			return ret;
		}

		/* A TCXO leaves XOSC_START_ERR latched after reset. */
		ret = sx126x_zc_clear_device_errors(dev);
		if (ret < 0) {
			LOG_ERR("Clear device errors failed: %d", ret);
			return ret;
		}

		/* Run full calibration after TCXO setup */
		ret = sx126x_zc_calibrate(dev, SX126X_CALIBRATE_ALL);
		if (ret < 0) {
			LOG_ERR("Calibration failed: %d", ret);
			return ret;
		}
	}

	/* Configure DIO2 as RF switch if enabled */
	if (config->dio2_tx_enable) {
		ret = sx126x_zc_set_dio2_as_rf_switch(dev, true);
		if (ret < 0) {
			LOG_ERR("Set DIO2 RF switch failed: %d", ret);
			return ret;
		}
	}

	/* Set regulator mode */
	ret = sx126x_zc_set_regulator_mode(dev, config->regulator_ldo ?
					SX126X_REGULATOR_LDO : SX126X_REGULATOR_DCDC);
	if (ret < 0) {
		LOG_ERR("Set regulator failed: %d", ret);
		return ret;
	}

	/* Set buffer base addresses */
	ret = sx126x_zc_set_buffer_base_address(dev, 0x00, 0x00);
	if (ret < 0) {
		LOG_ERR("Set buffer base failed: %d", ret);
		return ret;
	}

	/* After TX/RX, fall back to FS mode instead of the default STDBY_RC.
	 * FS keeps both XOSC and PLL active, so the next SetRx skips both the
	 * ~500 us XOSC startup AND the ~50-100 us PLL settle -- minimising the
	 * deaf window between packets.  Costs ~5-10 mA while in this state, but
	 * we are typically only here for the brief ISR-to-handler window before
	 * sleep or the next operation.  Critical for duty-cycle restart where
	 * every microsecond of deafness can mean a missed preamble.
	 * (datasheet Table 13-23: 0x40=FS, 0x30=STDBY_XOSC, 0x20=STDBY_RC) */
	{
		uint8_t fallback = 0x40; /* FS mode */

		ret = sx126x_zc_hal_write_cmd(dev,
					   SX126X_CMD_SET_RX_TX_FALLBACK_MODE,
					   &fallback, 1);
		if (ret < 0) {
			LOG_ERR("Set fallback mode failed: %d", ret);
			return ret;
		}
	}

	/* Set packet type to LoRa */
	ret = sx126x_zc_set_packet_type(dev, SX126X_PACKET_TYPE_LORA);
	if (ret < 0) {
		LOG_ERR("Set packet type failed: %d", ret);
		return ret;
	}

	/* Global mask includes preamble + header so both are visible in the IRQ
	 * status register for sx126x_zc_is_receiving() to poll non-destructively.
	 * DIO1 excludes PREAMBLE_DETECTED only -- it fires on noise/foreign
	 * traffic and would cause spurious work-queue wakeups.  HEADER_VALID
	 * is routed to DIO1 because it fires at most once per real packet
	 * (after sync-word match + header CRC) and is the trigger that
	 * promotes the rx_packet_active latch in sx126x_zc_irq_get(). */
	uint16_t irq_mask = SX126X_IRQ_TX_DONE | SX126X_IRQ_RX_DONE |
			    SX126X_IRQ_RX_TX_TIMEOUT | SX126X_IRQ_CRC_ERR |
			    SX126X_IRQ_CAD_DONE | SX126X_IRQ_CAD_ACTIVITY_DETECTED |
			    SX126X_IRQ_PREAMBLE_DETECTED | SX126X_IRQ_HEADER_VALID |
			    SX126X_IRQ_HEADER_ERR;
	/* HEADER_ERR is unmasked (so it latches and is readable in the RX_DONE
	 * snapshot) but excluded from DIO1 -- like PREAMBLE_DETECTED, it fires
	 * on noise/foreign traffic and must not wake the work queue on its own. */
	uint16_t dio1_mask = irq_mask & ~(SX126X_IRQ_PREAMBLE_DETECTED | SX126X_IRQ_HEADER_ERR);
	ret = sx126x_zc_set_dio_irq_params(dev, irq_mask, dio1_mask, 0, 0);
	if (ret < 0) {
		LOG_ERR("Set IRQ params failed: %d", ret);
		return ret;
	}

	/* Clear any pending IRQs */
	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_ALL);
	if (ret < 0) {
		LOG_ERR("Clear IRQ failed: %d", ret);
		return ret;
	}

	/* Install the warm-start retention list once, here, rather than on
	 * every duty-cycle re-arm. */
	ret = sx126x_zc_install_retention_list(dev);
	if (ret < 0) {
		return ret;
	}

	LOG_INF("SX126x initialized");
	return 0;
}

/* DIO1 interrupt.  A CAD run inside a claim (sx126x_zc_run_cad) waits for its
 * own verdict; everything else is the operation layer's interrupt work, on
 * this driver's work queue.
 */
static void sx126x_zc_dio1_callback(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	if (atomic_get(&data->cad_waiting)) {
		k_sem_give(&data->cad_sem);
		return;
	}

	k_work_submit_to_queue(&data->dio1_wq, &data->common.irq_work);
}

/* Whether a callback reception is in flight */
static bool sx126x_zc_op_is_rx(const struct sx126x_zc_data *data)
{
	return data->common.op == LORA_RADIO_OP_RX ||
	       data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE;
}

/* Whether the radio is listening and awake, so it can take a command now:
 * in a duty-cycle sleep phase BUSY is held high.
 */
static bool sx126x_zc_rx_awake(const struct device *dev)
{
	const struct sx126x_zc_data *data = dev->data;

	return data->common.op == LORA_RADIO_OP_RX ||
	       (data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE && !sx126x_zc_hal_is_busy(dev));
}

static void sx126x_zc_set_rf_path(const struct device *dev, bool enable, bool tx)
{
	const struct sx126x_zc_hal_config *config = dev->config;
	struct sx126x_zc_data *data = dev->data;

	sx126x_zc_hal_set_antenna_enable(dev, enable);

	/* FEM receive-path select, on boards that wire one (lna-bypass-gpios).
	 * HIGH = bypass, LOW = through the LNA.  Deliberately independent of
	 * `enable`: the FEM's own chip-enable is antenna_enable, so while that
	 * is deasserted this line only decides which path the part will select
	 * when it comes back.  Leaving it in the receive state across sleep is
	 * what lets an ESP32 GPIO sleep-hold keep the RX path intact.
	 *
	 * TX drives it HIGH for the same reason the FEM vendors do: with the
	 * TX/RX path itself selected elsewhere (DIO2 into CPS), bypass is the
	 * inert state for the receive branch while the PA is keyed. */
	if (config->lna_bypass.port != NULL) {
		gpio_pin_set_dt(&config->lna_bypass, tx || data->fem_rx_off);
	}

	if (config->dio2_tx_enable) {
		/* DIO2 handles TX enable in hardware -- but rx-enable-gpios
		 * (e.g. E22-900M30S RXEN) and some board-specific tx-enable
		 * lines still need explicit GPIO control.
		 *
		 * RXEN: HIGH when receiving, LOW otherwise.
		 * TXEN: HIGH when transmitting, LOW otherwise. */
		if (config->tx_enable.port != NULL) {
			gpio_pin_set_dt(&config->tx_enable, enable && tx);
		}
		if (config->rx_enable.port != NULL) {
			gpio_pin_set_dt(&config->rx_enable, enable && !tx);
		}
	} else {
		sx126x_zc_hal_set_rf_switch(dev, enable, tx);
	}
}

#ifdef CONFIG_PM_DEVICE
static void sx126x_zc_disconnect_gpio(const struct gpio_dt_spec *gpio)
{
	if (gpio->port != NULL) {
		gpio_pin_configure(gpio->port, gpio->pin, GPIO_DISCONNECTED);
	}
}

static void sx126x_zc_disconnect_rf_gpios(const struct device *dev)
{
	const struct sx126x_zc_hal_config *config = dev->config;

	sx126x_zc_disconnect_gpio(&config->antenna_enable);
	sx126x_zc_disconnect_gpio(&config->tx_enable);
	sx126x_zc_disconnect_gpio(&config->rx_enable);
	sx126x_zc_disconnect_gpio(&config->lna_bypass);
}

static int sx126x_zc_reconnect_rf_gpios(const struct device *dev)
{
	const struct sx126x_zc_hal_config *config = dev->config;
	int ret;

	ret = sx126x_zc_hal_configure_gpio(&config->antenna_enable,
					GPIO_OUTPUT_INACTIVE, "antenna enable");
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_hal_configure_gpio(&config->tx_enable,
					GPIO_OUTPUT_INACTIVE, "TX enable");
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_hal_configure_gpio(&config->rx_enable,
					GPIO_OUTPUT_INACTIVE, "RX enable");
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_hal_configure_gpio(&config->lna_bypass,
					GPIO_OUTPUT_INACTIVE, "FEM LNA bypass");
	if (ret < 0) {
		return ret;
	}

	return 0;
}
#endif /* CONFIG_PM_DEVICE */

/* -- Duty-cycle support helpers -- */

/* Watchdog sampling period, scaled to the active preset.  The two-strike
 * design needs the period to exceed the longest legitimate preamble-detect ->
 * header gap so two consecutive parked sightings can never both fall inside
 * one real packet's gap (which would abort a live reception).  A fixed value
 * has to be sized for the slowest preset (SF12/BW62.5, ~1.9 s) -- ~15x larger
 * than needed at SF8/BW62.5, so every false-preamble park then pins the radio
 * in full RX for up to two periods, wasting the duty-cycle power savings.
 * Scale it instead: 2x the (preamble+8)-symbol grace covers the gap with
 * margin at every preset (SF8/BW62.5 ~0.3 s, SF12/BW62.5 ~3.1 s), floored so
 * fast presets don't poll the SPI bus raw.  Never costs packets -- a parked
 * radio is still receiving; the period only bounds how long it stays parked. */
#define SX126X_DC_WATCHDOG_MIN_MS 250

static uint32_t sx126x_zc_dc_watchdog_ms(struct sx126x_zc_data *data)
{
	uint32_t ms = 2U * sx126x_zc_preamble_grace_ms(data);

	return (ms < SX126X_DC_WATCHDOG_MIN_MS) ? SX126X_DC_WATCHDOG_MIN_MS : ms;
}

/* (Re)arm the parked-RX watchdog and forget any parked evidence -- called
 * from every duty-cycle (re)start site, which all bulk-clear the IRQ
 * register first. */
static void sx126x_zc_dc_watchdog_kick(struct sx126x_zc_data *data)
{
	data->dc_watchdog_strikes = 0;
	k_work_reschedule_for_queue(&data->dio1_wq, &data->dc_watchdog_work,
				    K_MSEC(sx126x_zc_dc_watchdog_ms(data)));
}

/* Leave the radio at rest.  Within sx126x_zc_hold_awake() it stays up in STDBY
 * instead, so the next operation starts without a sleep and a wake between.
 */
static int sx126x_zc_sleep(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t cfg = SX126X_SLEEP_WARM_START;
	int ret;

	if (!IS_ENABLED(CONFIG_LORA_SX126X_ZC_SLEEP)) {
		sx126x_zc_set_rf_path(dev, false, false);
		return 0;
	}

	if (data->hold_awake) {
		data->idle_awake = true;
		return 0;
	}

	/* Disable DIO1 interrupt during sleep */
	sx126x_zc_hal_set_dio1_callback(dev, NULL);

	sx126x_zc_set_rf_path(dev, false, false);

	/* SetSleep is accepted from STDBY only (DS sec 13.1.1), and TX_DONE
	 * leaves the chip in FS, the fallback mode set at init.
	 */
	ret = sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
	if (ret < 0) {
		return ret;
	}

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_SLEEP, &cfg, 1);
}

/* Get the radio ready to take commands */
static int sx126x_zc_wake(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *config = dev->config;
	int ret;

	/* Re-enable DIO1 interrupt */
	ret = sx126x_zc_hal_set_dio1_callback(dev, sx126x_zc_dio1_callback);
	if (ret < 0) {
		return ret;
	}

	if (!IS_ENABLED(CONFIG_LORA_SX126X_ZC_SLEEP)) {
		return 0;
	}

	if (data->idle_awake) {
		data->idle_awake = false;
		return 0;
	}

	/*
	 * Wake the chip from sleep by sending GET_STATUS. The NSS edge
	 * wakes the chip which then initializes into STDBY_RC (warm start
	 * retains configuration). Cannot use sx126x_zc_set_standby() here
	 * because the HAL waits for BUSY LOW before sending the SPI command,
	 * but BUSY stays HIGH until the chip is woken by an NSS edge.
	 */
	ret = sx126x_zc_hal_wakeup(dev);
	if (ret < 0) {
		return ret;
	}

	/* Clear TCXO startup errors before starting a new radio operation. */
	if (config->dio3_tcxo_enable) {
		return sx126x_zc_clear_device_errors(dev);
	}

	return 0;
}

/* Keep the radio awake across the operations a driver call strings together,
 * and put it to sleep at the end if none of them kept it busy.  Radio lock
 * held.
 */
static void sx126x_zc_hold_awake(const struct device *dev, bool hold)
{
	struct sx126x_zc_data *data = dev->data;
	int ret;

	data->hold_awake = hold;

	if (!hold && data->idle_awake) {
		data->idle_awake = false;
		ret = sx126x_zc_sleep(dev);
		if (ret < 0) {
			LOG_WRN("Sleep failed: %d", ret);
		}
	}
}

/* The chip checks the payload CRC only when the received explicit header says
 * one is present.  With CRC configured on, a header without it is a misread
 * header or noise, and the payload is unchecked: reject it like a CRC error. */
static bool sx126x_zc_rx_header_has_crc(const struct device *dev,
				     const struct sx126x_zc_data *data)
{
	uint8_t reg;

	if (data->config.packet_crc_disable) {
		return true;
	}
	if (sx126x_zc_hal_read_regs(dev, SX126X_REG_LORA_RX_HEADER_CRC, &reg, 1) < 0) {
		return true;
	}
	return (reg & SX126X_LORA_RX_HEADER_CRC_ON) != 0;
}

static int sx126x_zc_set_configured_packet_params(const struct device *dev, uint8_t payload_len,
				  bool adjust_len_implicit)
{
	struct sx126x_zc_data *data = dev->data;

	if (data->config.explicit_header_disable &&
		!adjust_len_implicit &&
		payload_len != data->config.implicit_packet_length) {
		return -EINVAL;
	}

	return sx126x_zc_set_packet_params(dev,
				data->config.preamble_len,
				data->config.explicit_header_disable ?
				SX126X_LORA_HEADER_IMPLICIT : SX126X_LORA_HEADER_EXPLICIT,
				data->config.explicit_header_disable ?
				data->config.implicit_packet_length : payload_len,
				data->config.packet_crc_disable ?
				SX126X_LORA_CRC_OFF : SX126X_LORA_CRC_ON,
				data->config.iq_inverted ?
				SX126X_LORA_IQ_INVERTED :
				SX126X_LORA_IQ_STANDARD);
}

static int sx126x_zc_config_carrier(const struct device *dev, uint32_t frequency, int8_t tx_power)
{
	int ret;

	ret = sx126x_zc_calibrate_image(dev, frequency);
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_set_rf_frequency(dev, frequency);
	if (ret < 0) {
		return ret;
	}

	return sx126x_zc_hal_configure_tx_params(dev, tx_power, frequency, SX126X_TX_RAMP_TIME);
}

/* -- Operations for the native LoRa operation layer (lora_radio.h) -- */

/* Read and clear the pending interrupts, keeping the RX-busy and CAD_RX
 * bookkeeping that sx126x_zc_is_receiving() and sx126x_zc_cad_rx_outcome() read.
 */
static int sx126x_zc_irq_get(const struct device *dev, uint32_t *irq)
{
	struct sx126x_zc_data *data = dev->data;
	uint16_t irq_status = 0;
	int ret;

	ret = sx126x_zc_get_irq_status(dev, &irq_status);
	if (ret < 0) {
		return ret;
	}

	LOG_DBG("IRQ status: 0x%04x", irq_status);

	ret = sx126x_zc_clear_irq_status(dev, irq_status);
	if (ret < 0) {
		return ret;
	}

	*irq = irq_status;
	sx126x_zc_cad_rx_note(data, irq_status);

	/* A packet completing, corrupt or not, is a real transmitter: the
	 * ground truth a CAD_RX probe waits for.
	 */
	if (irq_status & (SX126X_IRQ_RX_DONE | SX126X_IRQ_CRC_ERR)) {
		sx126x_zc_cad_rx_resolve(data, SX126X_CAD_RX_PACKET);
	}

	/* A duty-cycle preamble that led nowhere; the operation layer
	 * re-arms the cycle.
	 */
	if ((irq_status & SX126X_IRQ_RX_TX_TIMEOUT) &&
	    data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		atomic_inc(&data->dc_timeout_restarts);
	}

	/* Terminal events own the latch and win on co-fire.  HEADER_VALID
	 * alone promotes it, so sx126x_zc_is_receiving() reports busy across
	 * the payload phase.
	 */
	if (irq_status & (SX126X_IRQ_RX_DONE | SX126X_IRQ_CRC_ERR |
			  SX126X_IRQ_RX_TX_TIMEOUT)) {
		sx126x_zc_reset_rx_busy_signals(data);
	} else if (irq_status & SX126X_IRQ_HEADER_VALID) {
		uint32_t now = k_uptime_get_32();

		data->rx_packet_active = true;
		/* The latch is the truth source now */
		atomic_set(&data->preamble_seen_at_ms, 0);
		/* Start the payload deadline (sx126x_zc_max_payload_ms); 1 is the
		 * "set" sentinel if k_uptime is 0 right after boot.
		 */
		atomic_set(&data->header_seen_at_ms, (atomic_val_t)(now == 0 ? 1U : now));
	}

	return 0;
}

/* Take the radio out of the operation it is busy with */
static int sx126x_zc_stop(const struct device *dev, enum lora_radio_op op)
{
	struct sx126x_zc_data *data = dev->data;

	sx126x_zc_reset_rx_busy_signals(data);

	/*
	 * During duty cycle the BUSY pin stays asserted even in the
	 * sleep phase. Wake the radio via a raw NSS edge (bypasses
	 * BUSY check) so the standby command can go through
	 * immediately.
	 */
	if (op == LORA_RADIO_OP_RX_DUTY_CYCLE && sx126x_zc_hal_is_busy(dev)) {
		sx126x_zc_hal_wakeup(dev);
	}

	return sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
}

static uint32_t sx126x_zc_airtime(const struct device *dev, uint32_t data_len);

static int sx126x_zc_tx_start(const struct device *dev, const uint8_t *data_buf,
			   uint32_t data_len)
{
	struct sx126x_zc_data *data = dev->data;
	uint32_t air_ms, tmo_ms;
	int ret;

	sx126x_zc_reset_rx_busy_signals(data);

	/* DIO1 is edge-triggered: a status bit left from an earlier operation
	 * would hold the line high and hide TX_DONE.
	 */
	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_ALL);
	if (ret < 0) {
		return ret;
	}

	/* Set packet parameters */
	ret = sx126x_zc_set_configured_packet_params(dev, data_len, false);
	if (ret < 0) {
		return ret;
	}

	/* Write payload to buffer */
	ret = sx126x_zc_hal_write_buffer(dev, 0x00, data_buf, data_len);
	if (ret < 0) {
		return ret;
	}

	/* Sec 15.1, before each packet transmission */
	ret = sx126x_zc_apply_tx_modulation_workaround(dev, data->config.bandwidth == BW_500_KHZ);
	if (ret < 0) {
		return ret;
	}

	/* Enable antenna and set TX path */
	sx126x_zc_set_rf_path(dev, true, true);

	/* Re-assert PA config, OCP and TX power immediately before SetTx.
	 * The adapter's config cache skips lora_config() on every transmit
	 * after the first, and these live in warm-start retention RAM, where a
	 * disturbed SPI bus or a stray command corrupts them silently: the
	 * node keeps relaying tens of dB down.  ~15 bytes of SPI, after LBT.
	 * Same ramp as sx126x_zc_config_carrier().
	 */
	ret = sx126x_zc_hal_configure_tx_params(dev, data->config.tx_power,
					     data->config.frequency,
					     SX126X_TX_RAMP_TIME);
	if (ret < 0) {
		return ret;
	}

#ifdef CONFIG_LORA_SX126X_ZC_STANDALONE
	/* Sec 15.2 TX clamp, high-power PA parts only (SX1262, SX1268,
	 * LLCC68): set bits [4:1] of 0x08D8 before SetTx.  The STM32WL HAL
	 * clamps in its own configure_tx_params.
	 */
	if (((const struct sx126x_zc_hal_config *)dev->config)->variant != SX126X_SX1261) {
		uint8_t clamp;

		ret = sx126x_zc_hal_read_regs(dev, SX126X_REG_TX_CLAMP_CFG, &clamp, 1);
		if (ret < 0) {
			return ret;
		}
		clamp |= 0x1E;
		ret = sx126x_zc_hal_write_regs(dev, SX126X_REG_TX_CLAMP_CFG, &clamp, 1);
		if (ret < 0) {
			return ret;
		}
	}
#endif /* CONFIG_LORA_SX126X_ZC_STANDALONE */

	/* The Tx timer stops the transmission when it fires (DS 13.1.5), so
	 * it has to exceed the airtime: +25% +500 ms, floored at 10 s and
	 * clamped to the 24-bit field (262143 ms at 15.625 us), above the
	 * worst reachable airtime of ~229 s.
	 */
	air_ms = sx126x_zc_airtime(dev, data_len);
	tmo_ms = CLAMP(air_ms + (air_ms / 4U) + 500U, 10000U, 262143U);
	LOG_DBG("SET_TX: airtime=%u ms, timeout=%u ms", air_ms, tmo_ms);

	return sx126x_zc_set_tx(dev, tmo_ms);
}

/* Set the radio up for the receptions that follow */
static int sx126x_zc_rx_prepare(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *hal_cfg = dev->config;
	bool duty_cycle = data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE;
	int ret;

	/* A fresh duty-cycle entry starts from a clean analog front end:
	 * Calibrate(ALL), ~5 ms, once per entry and never per packet (the
	 * re-arm after a packet does not come through here).  Calibrate
	 * reverts the image calibration to 902-928 MHz and resets DIO2, so
	 * both are re-applied with the band's AGC calibration.
	 */
	if (duty_cycle && !data->rx_resume) {
		ret = sx126x_zc_calibrate(dev, SX126X_CALIBRATE_ALL);
		if (ret < 0) {
			return ret;
		}
		k_busy_wait(5000);
		ret = sx126x_zc_hal_wait_busy(dev, 50);
		if (ret < 0) {
			return ret;
		}

		ret = sx126x_zc_calibrate_image(dev, data->config.frequency);
		if (ret < 0) {
			return ret;
		}

		ret = sx126x_zc_apply_agc_band_cal(dev, data->config.frequency);
		if (ret < 0) {
			return ret;
		}

		if (hal_cfg->dio2_tx_enable) {
			ret = sx126x_zc_set_dio2_as_rf_switch(dev, true);
			if (ret < 0) {
				return ret;
			}
		}
	}

	if (duty_cycle) {
		ret = sx126x_zc_set_packet_params(dev,
					       data->config.preamble_len,
					       SX126X_LORA_HEADER_EXPLICIT,
					       SX126X_MAX_PAYLOAD_LEN,
					       data->config.packet_crc_disable ?
					       SX126X_LORA_CRC_OFF : SX126X_LORA_CRC_ON,
					       data->config.iq_inverted ?
					       SX126X_LORA_IQ_INVERTED : SX126X_LORA_IQ_STANDARD);
	} else {
		ret = sx126x_zc_set_configured_packet_params(dev, SX126X_MAX_PAYLOAD_LEN, true);
	}
	if (ret < 0) {
		return ret;
	}

	sx126x_zc_set_rf_path(dev, true, false);

	return 0;
}

/* Listen for timeout_ms, without limit when 0.  Every (re)start drops what the
 * last reception left: a stale PREAMBLE_DETECTED would pin
 * sx126x_zc_is_receiving() true.  No symbol timer in continuous RX: it counts
 * down whether or not a preamble arrives, and would fire every few symbols on
 * a quiet channel.
 */
static int sx126x_zc_rx_start(const struct device *dev, uint32_t timeout_ms)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t gain;
	int ret;

	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_ALL);
	if (ret < 0) {
		return ret;
	}
	sx126x_zc_reset_rx_busy_signals(data);

	ret = sx126x_zc_set_rx(dev, timeout_ms);
	if (ret < 0) {
		return ret;
	}

	/* Re-apply the RX gain after SetRx (the write waits out BUSY, so it
	 * lands before any preamble).  DS sec 9.6 documents the gain lost on
	 * warm-start wake only, so this is two bytes of insurance for a known
	 * gain state per packet, and it applies a changed rx_boost_enabled.
	 */
	gain = sx126x_zc_rx_gain_byte(dev, data->rx_boost_enabled);

	return sx126x_zc_hal_write_regs(dev, SX126X_REG_RX_GAIN, &gain, 1);
}

/*
 * Read this if you have trouble making the duty cycle working reliably.
 * I have wasted many hours on this so I'm passing this along.
 *
 * The driver sets StopTimerOnPreamble = true before entering duty
 * cycle mode. This makes the radio stay in RX once a preamble is
 * detected, instead of going back to sleep when the RX window
 * expires. The radio then searches for the sync word within a
 * window sized by the receiver's preamble_len. This value must
 * match the sender's: a mismatch causes the demodulator to stop
 * searching before the sync word arrives.
 *
 * Matching preamble_len — OK (works even if RX joins mid-preamble)
 *
 *   TX  |#########< 100 preamble symbols >###########|SW|HDR| payload |
 *                       ^                            ^
 *   RX  ..sleep..|==RX==|<<< stays in RX >>>>>>>>>>>>|
 *                   ^                                |
 *                   preamble detected                |
 *                   timer stops (StopTimerOnPreamble)|
 *                   search window = 100 symbols      |
 *                   sync word found -----------------+
 *                   --> full packet received, RX_DONE
 *
 * Mismatched preamble_len (RX = 8, TX = 100) — FAIL
 *
 *   TX  |#########< 100 preamble symbols >###########|SW|HDR| payload |
 *                       ^                            ^
 *   RX  ..sleep..|==RX==|<<< stays in RX             |
 *                   ^        but gives up here       |
 *                   |        |<-8->|                 |
 *                   preamble detected                |
 *                   search window = only 8 symbols   |
 *                   sync word NOT found within window
 *                   --> demodulator fails, packet lost
 *
 * See samples/drivers/lora/duty_cycle/
 */

/* 15.625 us steps for SetRxDutyCycle, at least 1 ms */
static uint32_t sx126x_zc_dc_steps(uint32_t us)
{
	return MAX((us * 64U) / 1000U, 64U);
}

/* Listen and sleep by turns.  The periods are the microsecond ones
 * sx126x_zc_lora_recv_duty_cycle_async() kept; the operation layer's
 * millisecond copies are ignored.
 */
static int sx126x_zc_rx_duty_cycle_start(const struct device *dev, uint32_t rx_ms,
				      uint32_t sleep_ms)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t gain;
	int ret;

	ARG_UNUSED(rx_ms);
	ARG_UNUSED(sleep_ms);

	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_ALL);
	if (ret < 0) {
		return ret;
	}
	sx126x_zc_reset_rx_busy_signals(data);

	/* Before SetRxDutyCycle: once the cycle runs, the chip spends most of
	 * its time asleep with BUSY high.  The chip-internal sleep->RX wakes
	 * restore 0x08AC from the retention list installed at chip init
	 * (DS sec 9.6: mandatory for SetRxDutyCycle, or every window after
	 * the first listens 3 dB down).
	 */
	gain = sx126x_zc_rx_gain_byte(dev, data->rx_boost_enabled);
	ret = sx126x_zc_hal_write_regs(dev, SX126X_REG_RX_GAIN, &gain, 1);
	if (ret < 0) {
		return ret;
	}

	/* StopTimerOnPreamble, then SetRxDutyCycle */
	ret = sx126x_zc_set_rx_duty_cycle(dev, sx126x_zc_dc_steps(data->dc_rx_us),
				       sx126x_zc_dc_steps(data->dc_sleep_us));
	if (ret < 0) {
		return ret;
	}

	sx126x_zc_dc_watchdog_kick(data);

	return 0;
}

/* Parked-RX watchdog (see the dc_watchdog_work field).  Runs on the DIO1
 * work queue, so it serialises with the interrupt work.  Stops re-arming
 * once the duty cycle is no longer running; every (re)start kicks it.
 */
static void sx126x_zc_dc_watchdog_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct sx126x_zc_data *data = CONTAINER_OF(dwork, struct sx126x_zc_data,
						dc_watchdog_work);
	const struct device *dev = data->common.dev;
	uint16_t irq_status = 0;
	bool parked = false;
	int ret;

	if (k_mutex_lock(&data->common.lock, K_NO_WAIT) != 0) {
		/* An operation is being run: not parked. */
		data->dc_watchdog_strikes = 0;
		goto rearm;
	}

	if (data->common.op != LORA_RADIO_OP_RX_DUTY_CYCLE) {
		k_mutex_unlock(&data->common.lock);
		return;
	}

	/* A packet mid-decode (HEADER_VALID latched), or BUSY high (the
	 * duty-cycle sleep phase): cycling normally.
	 */
	if (data->rx_packet_active || sx126x_zc_hal_is_busy(dev)) {
		data->dc_watchdog_strikes = 0;
		k_mutex_unlock(&data->common.lock);
		goto rearm;
	}

	if (sx126x_zc_get_irq_status(dev, &irq_status) == 0) {
		sx126x_zc_cad_rx_note(data, irq_status);
		parked = (irq_status & SX126X_IRQ_PREAMBLE_DETECTED) &&
			 !(irq_status & SX126X_IRQ_HEADER_VALID);
	}

	if (!parked) {
		data->dc_watchdog_strikes = 0;
		k_mutex_unlock(&data->common.lock);
		goto rearm;
	}

	/* First sighting: could be a real preamble whose header is still in
	 * flight.  A second one a full period later cannot be the same
	 * packet (period > worst-case preamble + sync + header airtime).
	 */
	if (++data->dc_watchdog_strikes < 2) {
		k_mutex_unlock(&data->common.lock);
		goto rearm;
	}

	/* Two strikes: a false preamble detect parked the chip in full RX.
	 * Re-arm the cycle; it re-kicks the watchdog.
	 */
	atomic_inc(&data->dc_timeout_restarts);
	ret = sx126x_zc_rx_duty_cycle_start(dev, 0, 0);
	if (ret < 0) {
		LOG_ERR("Duty-cycle re-arm failed: %d", ret);
		/* Ends the reception; the receiver's RX recovery starts anew */
		(void)lora_radio_recv_duty_cycle_async(dev, K_NO_WAIT, K_NO_WAIT, NULL, NULL);
	}
	k_mutex_unlock(&data->common.lock);
	return;

rearm:
	k_work_schedule_for_queue(&data->dio1_wq, &data->dc_watchdog_work,
				  K_MSEC(sx126x_zc_dc_watchdog_ms(data)));
}

/* Read the packet behind an RX done interrupt.  Returns its length. */
static int sx126x_zc_rx_read(const struct device *dev, uint32_t irq_status,
			  uint8_t *buf, uint8_t size, int16_t *rssi, int8_t *snr)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t payload_len = 0, offset = 0;
	int ret;

	/* Before the re-arm rewrites 0x08AC (sx126x_zc_retention_debug_check) */
	if (data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		sx126x_zc_retention_debug_check(dev, "dc-rx", true);
	}

	ret = sx126x_zc_get_rx_buffer_status(dev, &payload_len, &offset);
	if (ret < 0) {
		LOG_ERR("Failed to get RX buffer status");
		goto out;
	}

	sx126x_zc_get_packet_status(dev, rssi, snr);

	/* Reject CRC errors AND header errors.  A header error with no valid
	 * header wrote no payload, so GetRxBufferStatus still points at the
	 * previous packet: reading it would re-deliver a stale packet.  The
	 * !HEADER_VALID term keeps a valid-header-then-CRC-fail packet on the
	 * CRC_ERR path.
	 */
	if ((irq_status & SX126X_IRQ_CRC_ERR) ||
	    ((irq_status & SX126X_IRQ_HEADER_ERR) &&
	     !(irq_status & SX126X_IRQ_HEADER_VALID))) {
		LOG_WRN("RX rejected: CRC=%d HDR=%d",
			(irq_status & SX126X_IRQ_CRC_ERR) ? 1 : 0,
			(irq_status & SX126X_IRQ_HEADER_ERR) ? 1 : 0);
		ret = -EIO;
	} else if (payload_len == 0) {
		LOG_DBG("RX done: zero-length payload");
		ret = -EIO;
	} else if (!sx126x_zc_rx_header_has_crc(dev, data)) {
		LOG_WRN("RX rejected: header without CRC");
		ret = -EIO;
	} else {
		ret = sx126x_zc_hal_read_buffer(dev, offset, buf, MIN(payload_len, size));
		if (ret < 0) {
			LOG_ERR("Failed to read RX buffer");
		} else {
			ret = MIN(payload_len, size);
			LOG_DBG("RX done: %d bytes, RSSI=%d, SNR=%d", ret, *rssi, *snr);
		}
	}

out:
	/* The operation layer drops a failed reception silently.  The
	 * receiver counts them (RX errors, AGC proof of life), so it is told
	 * here, as (NULL, 0), with the radio lock held.
	 */
	if (ret < 0 && data->common.rx_cb != NULL) {
		data->common.rx_cb(dev, NULL, 0, *rssi, *snr, data->common.rx_cb_user_data);
	}

	return ret;
}

static int sx126x_zc_cw_start(const struct device *dev, uint32_t frequency, int8_t tx_power)
{
	int ret;

	ret = sx126x_zc_set_rf_frequency(dev, frequency);
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_hal_configure_tx_params(dev, tx_power, frequency, SX126X_TX_RAMP_TIME);
	if (ret < 0) {
		return ret;
	}

	sx126x_zc_set_rf_path(dev, true, true);

	return sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_TX_CONTINUOUS_WAVE, NULL, 0);
}

static uint32_t sx126x_zc_airtime(const struct device *dev, uint32_t data_len)
{
	struct sx126x_zc_data *data = dev->data;
	uint32_t t_preamble_us, t_payload_us, t_sym_us, n_payload, bw_hz;
	uint8_t sf, cr, hdr_len;
	int32_t tmp;
	bool de, crc, fine_sync;
	int ret;

	/* Calculate symbol time in microseconds */
	ret = bandwidth_to_hz(data->config.bandwidth, &bw_hz);
	__ASSERT_NO_MSG(ret == 0);
	sf = data->config.datarate;

	/* Symbol time = 2^SF / BW (seconds) */
	/* In microseconds: (2^SF * 1000000) / BW */
	t_sym_us = ((1UL << sf) * 1000000UL) / bw_hz;

	/* At SF5 and SF6 the packet has two more sync symbols and its header
	 * block carries eight more payload bits than at SF7 and up (the chip's
	 * packet format, as Semtech's and RadioLib's time-on-air code have it).
	 */
	fine_sync = (sf <= 6);

	/* Preamble time (4.25 extra symbols, 6.25 at SF5/SF6) */
	t_preamble_us = (data->config.preamble_len + 4 + (fine_sync ? 2 : 0)) * t_sym_us +
			(t_sym_us / 4);

	/* Payload symbol count calculation (from LoRa modem designer's guide) */
	de = should_enable_ldro(sf, data->config.bandwidth, dev->config);
	crc = !data->config.packet_crc_disable;
	cr = data->config.coding_rate;
	hdr_len = data->config.explicit_header_disable ? 0 : 20;

	tmp = 8 * data_len - 4 * sf + (fine_sync ? 0 : 8) + hdr_len + 16 * crc;
	if (tmp < 0) {
		tmp = 0;
	}

	n_payload = 8 + (((tmp + 4 * (sf - 2 * de) - 1) /
			  (4 * (sf - 2 * de))) * (cr + 4));
	t_payload_us = n_payload * t_sym_us;

	/* Total airtime in milliseconds */
	return (t_preamble_us + t_payload_us + 500) / 1000;
}

static int sx126x_zc_rssi_read(const struct device *dev, int16_t *rssi)
{
	uint8_t buf[1];
	int ret;

	ret = sx126x_zc_hal_read_cmd(dev, SX126X_CMD_GET_RSSI_INST, buf, 1);
	if (ret == 0) {
		/* RSSI is -value/2 dBm */
		*rssi = -((int16_t)buf[0] >> 1);
	}

	return ret;
}

static const struct lora_radio_ops sx126x_zc_radio_ops = {
	.irq_tx_done = SX126X_IRQ_TX_DONE,
	.irq_rx_done = SX126X_IRQ_RX_DONE,
	.irq_timeout = SX126X_IRQ_RX_TX_TIMEOUT,
	.sleeps = IS_ENABLED(CONFIG_LORA_SX126X_ZC_SLEEP),
	.wake = sx126x_zc_wake,
	.sleep = sx126x_zc_sleep,
	.stop = sx126x_zc_stop,
	.irq_get = sx126x_zc_irq_get,
	.irq_rearm = sx126x_zc_hal_dio1_irq_enable,
	.tx_start = sx126x_zc_tx_start,
	.rx_prepare = sx126x_zc_rx_prepare,
	.rx_start = sx126x_zc_rx_start,
	.rx_duty_cycle_start = sx126x_zc_rx_duty_cycle_start,
	.rx_read = sx126x_zc_rx_read,
	.cw_start = sx126x_zc_cw_start,
	.airtime = sx126x_zc_airtime,
	.rssi = sx126x_zc_rssi_read,
};

static int sx126x_zc_apply_lora_config(const struct device *dev, const void *cfg)
{
	const struct lora_modem_config *config = cfg;
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *hal_config = dev->config;
	uint8_t bw_reg;
	bool ldro;
	int ret;

	/* Store configuration */
	memcpy(&data->config, config, sizeof(*config));

	/*
	 * SX126x requires a minimum preamble length of 12 symbols for SF5
	 * and SF6 (DS.SX1261-2.W.APP, Rev 2.2, section 6.1.1).
	 */
	if ((config->datarate == SF_5 || config->datarate == SF_6) &&
	    data->config.preamble_len < SX126X_SF56_MIN_PREAMBLE_LEN) {
		LOG_WRN("SF%d requires minimum %d preamble symbols, clamping from %d",
			config->datarate, SX126X_SF56_MIN_PREAMBLE_LEN,
			data->config.preamble_len);
		data->config.preamble_len = SX126X_SF56_MIN_PREAMBLE_LEN;
	}

	/* Selecting the modem resets part of the radio, so it comes first
	 * (DS.SX1261-2.W.APP Rev 2.2, 13.4.2).
	 */
	ret = sx126x_zc_set_packet_type(dev, SX126X_PACKET_TYPE_LORA);
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_config_carrier(dev, config->frequency, config->tx_power);
	if (ret < 0) {
		return ret;
	}

	/* The band's RSSI/AGC calibration (DS Sec 6.1.6), before the RX gain
	 * write below, which consumes the AgcSensiAdjust it caches.  On every
	 * config, so a frequency change switches bands.
	 */
	ret = sx126x_zc_apply_agc_band_cal(dev, config->frequency);
	if (ret < 0) {
		return ret;
	}

	/* Set modulation parameters */
	ret = bandwidth_to_reg(config->bandwidth, &bw_reg);
	__ASSERT_NO_MSG(ret == 0);
	ldro = should_enable_ldro(config->datarate, config->bandwidth, hal_config);
	ret = sx126x_zc_set_modulation_params(dev, config->datarate, bw_reg, config->coding_rate,
					   ldro);
	if (ret < 0) {
		return ret;
	}

	/* Sec 15.1 TX Modulation workaround (datasheet errata). */
	ret = sx126x_zc_apply_tx_modulation_workaround(dev, config->bandwidth == BW_500_KHZ);
	if (ret < 0) {
		return ret;
	}

	/* Set sync word */
	ret = sx126x_zc_set_sync_word(dev, config);
	if (ret < 0) {
		return ret;
	}

	/* Set RX gain */
	ret = sx126x_zc_set_rx_gain(dev, hal_config->rx_boosted);
	if (ret < 0) {
		return ret;
	}

	/* Apply while awake and locked, before configuration's warm sleep. */
	ret = sx126x_zc_apply_heltec_rx_patch(dev);
	if (ret < 0) {
		return ret;
	}

	LOG_DBG("Config: freq=%u, SF=%d, BW=%d, CR=%d, power=%d",
		config->frequency, config->datarate, config->bandwidth,
		config->coding_rate, config->tx_power);

	return 0;
}

static int sx126x_zc_lora_config(const struct device *dev, const struct lora_modem_config *config)
{
	int ret;

	ret = sx126x_zc_validate_config(dev, config);
	if (ret < 0) {
		return ret;
	}

	return lora_radio_configure(dev, sx126x_zc_apply_lora_config, config);
}

/* -- CAD -- */

/* Recommended cad_detect_peak for the SX126x is SF + 13 (Semtech
 * DS.SX1261-2.W.APP p92; RadioLib setCad default; Meshtastic pairs the
 * same value with 2-symbol CAD per AN1200.48).  The DetPeak scale is
 * chip-family-specific: LR11xx wants ~48-68 for the same job -- never
 * copy values across families (56-68 here once made CAD near-blind and
 * the LBT gate inert). */
/* Recommended cadDetPeak.  The datasheet gives no table (rev 2.2 §13.4.7 only
 * says the values "must be carefully tested" and defers to AN1200.48, which is
 * paywalled), so the numbers come from Semtech's own reference stack: LoRa
 * Basics Modem v4.9.0, ral_sx126x.c ral_sx126x_zc_get_lora_cad_det_peak().
 *
 * Bandwidth matters, and it did not used to be considered here at all.  It is a
 * mild effect on this family — 1-3 counts per octave, against ~12 on the LR11xx
 * — which is why a flat SF+13 survived so long.  But Semtech's BW500 column
 * runs up to 35 at SF12 where SF+13 gives 25: ten counts too sensitive on a
 * wide-band preset, and `set bw` accepts 250 and 500.
 *
 * Below BW125 Semtech returns RAL_STATUS_UNKNOWN_VALUE.  Our default preset is
 * BW62.5, so that gap is where we normally live.  There we use the BW125 column
 * minus a constant 1, and then let the shared symbol correction below apply
 * normally — which happens to reproduce the old SF+13 heuristic exactly at SF5,
 * SF6, SF7, SF9, SF10 and SF12, and differ from it by a single count at SF8 and
 * SF11.
 *
 * Why not just keep SF+13, given it was measured right at SF7?  Because SF+13
 * has a uniform +1 slope and Semtech's measured row does not:
 *
 *     SF        5   6   7   8   9  10  11  12
 *     Semtech  20  21  22  24  24  25  27  27     steps +1 +1 +2  0 +1 +2  0
 *     SF+13    18  19  20  21  22  23  24  25     steps +1 +1 +1 +1 +1 +1 +1
 *
 * detPeak is empirical PER data; there is no reason for it to be linear in SF,
 * and we already adopted Semtech's shape for BW125, BW250 and BW500 in this
 * very function.  Keeping SF+13 below BW125 would mean the driver used two
 * different SF shapes depending on bandwidth — but bandwidth shifts the level,
 * it does not reshape the curve.  The sub-125 constant (-1 here, against -7 on
 * the LR11xx) is the level shift; Semtech's row is the shape.
 *
 * Field agreement: three SX1262s at SF7/BW62.5 — a house, a roof and a very busy
 * mountaintop — converged to 19/19/20 against this row's base of 20, unchanged
 * by this edit.  The only SF8 datum we have (that hilltop, offset +2/+3 against
 * SF+13's 21) points the same way as Semtech's +2 step at SF8.  Nothing points
 * the other way.
 *
 * Note SF+13 was already a 4-symbol figure (RadioLib programs it with
 * CAD_ON_4_SYMB, citing DS rev 1.1 p.92), which is why it was excluded from the
 * symbol correction.  The row below is a raw table value like every other
 * bracket, so it takes the correction like every other bracket — that is the
 * whole point of removing the special case. */
static uint8_t sx126x_zc_cad_detect_peak(uint8_t sf, uint32_t bw_hz, uint8_t symb_nb)
{
	/*        SF5 SF6 SF7 SF8 SF9 SF10 SF11 SF12 */
	static const uint8_t bw500[8] = { 22, 23, 25, 26, 30, 31, 33, 35 };
	static const uint8_t bw125[8] = { 20, 21, 22, 24, 24, 25, 27, 27 };
	int peak;

	if (sf < 5) {
		sf = 5;
	} else if (sf > 12) {
		sf = 12;
	}

	/* Semtech brackets only >=500 and >=125 on this family — BW250 shares
	 * the BW125 column, unlike the LR11xx which gives it its own.  Below
	 * BW125 they publish nothing; see the note above for the -1. */
	if (bw_hz >= 500000U) {
		peak = (int)bw500[sf - 5];
	} else if (bw_hz >= 125000U) {
		peak = (int)bw125[sf - 5];
	} else {
		peak = (int)bw125[sf - 5] - 1;
	}

	/* More symbols means more looks at the same correlation, so the same
	 * detection quality is reached at a lower threshold.  Semtech's
	 * correction: -1 at 4 symbols, -2 at 8 and 16.  The count comes from
	 * LoRaRadio::buildModemConfig() (LLD 03 §20). */
	if (symb_nb >= 8) {
		peak -= 2;
	} else if (symb_nb >= 4) {
		peak -= 1;
	}

	return (uint8_t)peak;
}

/* The detPeak range this driver will actually program.  Exported through
 * sx126x_zc_cad_peak_min/max() so the C++ adaptive-CAD controller can narrow its
 * offset window to match: where base+offset falls outside this, several offsets
 * collapse onto one peak and the staircase reads sampling noise between
 * identical configurations as curvature.
 *
 * The ceiling covers the highest base (35 at SF12/BW500 with 1 or 2 symbols)
 * plus the full CAD_LEVEL_MAX excursion of +12, with one count to spare.  The
 * floor stops two counts
 * above cadDetMin, which is pinned at 10 everywhere: a detPeak at or below the
 * correlator's own noise-estimate floor does not express a threshold at all.
 * At the most sensitive base (18, SF5 narrow-band) that does clip the bottom
 * rungs of the offset window — which is exactly why it is exported rather than
 * applied silently. */
#define SX126X_CAD_PEAK_MIN 12
#define SX126X_CAD_PEAK_MAX 48

uint8_t sx126x_zc_cad_peak_min(void)
{
	return SX126X_CAD_PEAK_MIN;
}

uint8_t sx126x_zc_cad_peak_max(void)
{
	return SX126X_CAD_PEAK_MAX;
}

/* Single source of truth for the base peak, so sx126x_zc_run_cad(), the exported
 * sx126x_zc_cad_base_peak() and sx126x_zc_cad_probe() cannot drift apart.  A base
 * that disagreed with the peak actually programmed would make every rung the
 * C++ staircase reasons about a lie.
 *
 * An unresolvable bandwidth (bw_hz forced to 0) falls through to the sub-125
 * branch, the most sensitive of the three — the safe direction for an unknown
 * configuration, since too sensitive costs airtime while too insensitive costs
 * collisions. */
static uint8_t sx126x_zc_cad_base_peak_cfg(struct lora_modem_config *mc)
{
	uint32_t bw_hz;
	uint8_t symb_nb = mc->cad.symbol_num ? (uint8_t)mc->cad.symbol_num : 2;

	if (bandwidth_to_hz(mc->bandwidth, &bw_hz) < 0) {
		bw_hz = 0;
	}

	return sx126x_zc_cad_detect_peak((uint8_t)mc->datarate, bw_hz, symb_nb);
}

/* Blocking-CAD wait budget scaled to the actual CAD duration:
 * nSym * Tsym + 32/BW radio-side, plus IRQ latency / work-queue margin.
 * The old fixed 200 ms fit 2-symbol CAD everywhere but is exceeded by
 * 4-symbol CAD on slow presets (SF12 @ 62.5 kHz = ~262 ms). */
static uint32_t sx126x_zc_cad_timeout_ms(struct sx126x_zc_data *data)
{
	struct lora_modem_config *mc = &data->config;
	uint8_t sf = (uint8_t)mc->datarate;
	uint8_t symb_nb = mc->cad.symbol_num ?
			  (uint8_t)mc->cad.symbol_num : 2;
	uint32_t bw_hz;

	if (bandwidth_to_hz(mc->bandwidth, &bw_hz) < 0 || sf < 5 || sf > 12) {
		return 200;
	}

	uint32_t tsym_us = ((1UL << sf) * 1000000UL) / bw_hz;
	/* +1 symbol covers the 32/BW startup + internal processing tail */
	uint32_t ms = ((symb_nb + 1U) * tsym_us) / 1000U + 100U;

	return MAX(ms, 200U);
}

/* cadSymbolNum is a code, not a count (DS Table 13-72): 1, 2, 4, 8, 16
 * symbols are 0x00..0x04.  A count of 4 written as-is asks for 16. */
static uint8_t sx126x_zc_cad_symb_code(uint8_t symb_nb)
{
	if (symb_nb >= 16) {
		return 0x04;
	} else if (symb_nb >= 8) {
		return 0x03;
	} else if (symb_nb >= 4) {
		return 0x02;
	} else if (symb_nb >= 2) {
		return 0x01;
	}
	return 0x00;
}

/* Run one CAD on the claimed, awake radio and wait for its verdict: 1 for
 * activity, 0 for a free channel.  probe_peak, when non-zero, replaces the
 * detPeak for this CAD.
 */
static int sx126x_zc_run_cad(const struct device *dev, uint8_t probe_peak)
{
	struct sx126x_zc_data *data = dev->data;
	struct lora_modem_config *mc = &data->config;
	/* sx126x_zc_cad_base_peak_cfg() reads SF, bandwidth and symbol count off
	 * mc itself, which keeps it agreeing with sx126x_zc_cad_base_peak().
	 */
	uint8_t symb_nb = mc->cad.symbol_num ? (uint8_t)mc->cad.symbol_num : 2;
	uint8_t detect_peak = sx126x_zc_cad_base_peak_cfg(mc);
	uint16_t irq_status = 0;
	uint8_t buf[7];
	int ret;

	if (mc->cad.detection_peak != 0) {
		detect_peak = mc->cad.detection_peak;
	} else if (data->cad_peak_offset != 0) {
		/* Adaptive-CAD operating offset (base +/- learned delta) */
		detect_peak = (uint8_t)CLAMP((int)detect_peak + data->cad_peak_offset,
					     SX126X_CAD_PEAK_MIN, SX126X_CAD_PEAK_MAX);
	}
	if (probe_peak != 0) {
		detect_peak = probe_peak;
	}

	/* SetCad runs from STDBY_RC (DS) */
	ret = sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
	if (ret < 0) {
		return ret;
	}

	/* SetCadParams: symbol count code, detPeak, detMin, exit mode, timeout.
	 * LBT and the calibration probe program the same CAD, so the probe
	 * measures exactly what LBT runs.  Always CAD_ONLY: a CAD_RX exit
	 * does not re-program the RTC that SetRxDutyCycle left behind
	 * (errata 15.3), so on a duty-cycled node its Rx never ended.  The
	 * probe arms its own reception instead (sx126x_zc_cad_probe()).
	 */
	buf[0] = sx126x_zc_cad_symb_code(symb_nb);
	buf[1] = detect_peak;
	buf[2] = mc->cad.detection_minimum ? mc->cad.detection_minimum : 10;
	buf[3] = 0x00;
	sys_put_be24(0, &buf[4]);

	ret = sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_CAD_PARAMS, buf, 7);
	if (ret < 0) {
		return ret;
	}

	/* DIO1 is edge-triggered: any bit left set would hold the line high
	 * and hide CAD_DONE.
	 */
	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_ALL);
	if (ret < 0) {
		return ret;
	}

	k_sem_reset(&data->cad_sem);
	atomic_set(&data->cad_waiting, 1);

	/* Enable antenna in RX mode for CAD */
	sx126x_zc_set_rf_path(dev, true, false);
	ret = sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_CAD, NULL, 0);
	if (ret == 0) {
		(void)k_sem_take(&data->cad_sem, K_MSEC(sx126x_zc_cad_timeout_ms(data)));
	}
	atomic_set(&data->cad_waiting, 0);
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_get_irq_status(dev, &irq_status);
	if (ret < 0) {
		return ret;
	}

	ret = sx126x_zc_clear_irq_status(dev, SX126X_IRQ_CAD_DONE |
					   SX126X_IRQ_CAD_ACTIVITY_DETECTED);
	if (ret < 0) {
		return ret;
	}

	if (!(irq_status & SX126X_IRQ_CAD_DONE)) {
		LOG_WRN("CAD timeout");
		(void)sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
		return -ETIMEDOUT;
	}

	LOG_DBG("CAD done: %s",
		(irq_status & SX126X_IRQ_CAD_ACTIVITY_DETECTED) ? "activity" : "free");

	return (irq_status & SX126X_IRQ_CAD_ACTIVITY_DETECTED) ? 1 : 0;
}

struct sx126x_zc_cad_req {
	uint8_t probe_peak;
	int result;
};

/* The operation layer has no CAD operation; lora_radio_configure() is how a
 * driver claims the radio for a step of its own.  The step returns 0 so the
 * configuration stays valid, and the verdict travels in the request.
 */
static int sx126x_zc_cad_fn(const struct device *dev, const void *arg)
{
	struct sx126x_zc_cad_req *req = (struct sx126x_zc_cad_req *)arg;

	req->result = sx126x_zc_run_cad(dev, req->probe_peak);

	return 0;
}

/* One CAD in a claim of its own.  The radio must be configured: the claim
 * would otherwise mark it so.
 */
static int sx126x_zc_cad_claimed(const struct device *dev, uint8_t probe_peak)
{
	struct sx126x_zc_cad_req req = { .probe_peak = probe_peak, .result = -EIO };
	int ret;

	ret = lora_radio_configure(dev, sx126x_zc_cad_fn, &req);

	return (ret < 0) ? ret : req.result;
}

/* Stop the callback reception in flight, if any, and say what it was.  Radio
 * lock held.
 */
static void sx126x_zc_rx_suspend(const struct device *dev, struct sx126x_zc_rx_ctx *rx)
{
	struct sx126x_zc_data *data = dev->data;

	rx->op = LORA_RADIO_OP_NONE;
	rx->cb = data->common.rx_cb;
	rx->user_data = data->common.rx_cb_user_data;

	if (rx->cb == NULL) {
		return;
	}

	if (data->common.op == LORA_RADIO_OP_RX) {
		rx->op = LORA_RADIO_OP_RX;
		(void)lora_radio_recv_async(dev, NULL, NULL);
	} else if (data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		rx->op = LORA_RADIO_OP_RX_DUTY_CYCLE;
		(void)lora_radio_recv_duty_cycle_async(dev, K_NO_WAIT, K_NO_WAIT, NULL, NULL);
	}
}

/* Start a callback reception of the given kind.  Radio lock held. */
static int sx126x_zc_rx_begin(const struct device *dev, enum lora_radio_op op,
			   lora_recv_cb cb, void *user_data)
{
	struct sx126x_zc_data *data = dev->data;

	if (op == LORA_RADIO_OP_RX_DUTY_CYCLE) {
		return lora_radio_recv_duty_cycle_async(dev, K_USEC(data->dc_rx_us),
							K_USEC(data->dc_sleep_us), cb, user_data);
	}

	return lora_radio_recv_async(dev, cb, user_data);
}

/* Resume what sx126x_zc_rx_suspend() stopped, as a re-entry: no fresh-entry
 * recalibration.  Radio lock held.
 */
static void sx126x_zc_rx_resume(const struct device *dev, const struct sx126x_zc_rx_ctx *rx)
{
	struct sx126x_zc_data *data = dev->data;
	int ret;

	if (rx->op == LORA_RADIO_OP_NONE) {
		return;
	}

	data->rx_resume = true;
	ret = sx126x_zc_rx_begin(dev, rx->op, rx->cb, rx->user_data);
	data->rx_resume = false;

	if (ret < 0) {
		LOG_WRN("RX resume failed: %d", ret);
	}
}

/* What the receiver had latched just before LBT replaces it, for
 * sx126x_zc_lbt_rx_evidence().  Radio lock held.
 */
static void sx126x_zc_lbt_note_pre(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	uint16_t pre_irq = 0;
	atomic_val_t pre = 0;

	if (sx126x_zc_rx_awake(dev) && sx126x_zc_get_irq_status(dev, &pre_irq) == 0) {
		pre = ((pre_irq & SX126X_IRQ_PREAMBLE_DETECTED) ? SX126X_LBT_PRE_PREAMBLE : 0) |
		      ((pre_irq & SX126X_IRQ_HEADER_VALID) ? SX126X_LBT_PRE_HEADER : 0) |
		      ((pre_irq & SX126X_IRQ_HEADER_ERR) ? SX126X_LBT_PRE_HEADER_ERR : 0);
	}
	atomic_set(&data->lbt_pre_flags, pre);
}

/* Send from rest or from a callback reception, which this stops.  With
 * LORA_CAD_MODE_LBT a CAD comes first; a busy channel puts the reception back
 * and returns -EBUSY.  A sent packet leaves the radio at rest: the receiver
 * re-enters RX when it completes.
 */
static int sx126x_zc_lora_send_async(const struct device *dev, uint8_t *data_buf,
				  uint32_t data_len, struct k_poll_signal *async)
{
	struct sx126x_zc_data *data = dev->data;
	struct sx126x_zc_rx_ctx rx;
	bool lbt;
	int ret;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	lbt = data->common.configured && data->config.cad.mode == LORA_CAD_MODE_LBT;

	sx126x_zc_hold_awake(dev, true);

	if (lbt) {
		sx126x_zc_lbt_note_pre(dev);
	}

	sx126x_zc_rx_suspend(dev, &rx);

	if (lbt) {
		ret = sx126x_zc_cad_claimed(dev, 0);
		if (ret != 0) {
			if (ret > 0) {
				LOG_DBG("LBT: channel busy");
				ret = -EBUSY;
			} else {
				LOG_WRN("LBT: CAD failed (%d), restoring RX", ret);
			}
			sx126x_zc_rx_resume(dev, &rx);
			goto out;
		}
	}

	ret = lora_radio_send_async(dev, data_buf, data_len, async);

out:
	sx126x_zc_hold_awake(dev, false);
	k_mutex_unlock(&data->common.lock);

	return ret;
}

/* Callback reception.  Already listening, the call only swaps the callback;
 * NULL stops either kind of reception.
 */
static int sx126x_zc_lora_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data)
{
	struct sx126x_zc_data *data = dev->data;
	struct sx126x_zc_rx_ctx rx;
	int ret = 0;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	if (cb == NULL) {
		sx126x_zc_rx_suspend(dev, &rx);
		goto unlock;
	}

	/* The caller has chosen the mode: a CAD_RX probe does not give its own back */
	data->cad_rx_return.op = LORA_RADIO_OP_NONE;

	if (data->common.op == LORA_RADIO_OP_RX && data->common.rx_cb != NULL) {
		data->common.rx_cb = cb;
		data->common.rx_cb_user_data = user_data;
		goto unlock;
	}

	sx126x_zc_hold_awake(dev, true);
	sx126x_zc_rx_suspend(dev, &rx);
	ret = lora_radio_recv_async(dev, cb, user_data);
	sx126x_zc_hold_awake(dev, false);

unlock:
	k_mutex_unlock(&data->common.lock);

	return ret;
}

/* Duty-cycled callback reception, with explicit periods only: the caller owns
 * the window sizing.  Already cycling on the same periods, the call only swaps
 * the callback; from a running reception it re-arms without the fresh-entry
 * recalibration.
 */
static int sx126x_zc_lora_recv_duty_cycle_async(const struct device *dev, k_timeout_t rx_period,
					     k_timeout_t sleep_period, lora_recv_cb cb,
					     void *user_data)
{
	struct sx126x_zc_data *data = dev->data;
	struct sx126x_zc_rx_ctx rx;
	uint32_t rx_us, sleep_us;
	int ret = 0;

	if (cb != NULL && (K_TIMEOUT_EQ(rx_period, K_FOREVER) ||
			   K_TIMEOUT_EQ(sleep_period, K_FOREVER))) {
		LOG_ERR("recv_duty_cycle: explicit rx/sleep periods required");
		return -EINVAL;
	}

	k_mutex_lock(&data->common.lock, K_FOREVER);

	if (cb == NULL) {
		sx126x_zc_rx_suspend(dev, &rx);
		goto unlock;
	}

	data->cad_rx_return.op = LORA_RADIO_OP_NONE;

	rx_us = k_ticks_to_us_ceil32(rx_period.ticks);
	sleep_us = k_ticks_to_us_ceil32(sleep_period.ticks);

	if (data->common.op == LORA_RADIO_OP_RX_DUTY_CYCLE && data->common.rx_cb != NULL &&
	    rx_us == data->dc_rx_us && sleep_us == data->dc_sleep_us) {
		data->common.rx_cb = cb;
		data->common.rx_cb_user_data = user_data;
		goto unlock;
	}

	sx126x_zc_hold_awake(dev, true);
	sx126x_zc_rx_suspend(dev, &rx);
	data->dc_rx_us = rx_us;
	data->dc_sleep_us = sleep_us;
	data->rx_resume = (rx.op != LORA_RADIO_OP_NONE);
	ret = lora_radio_recv_duty_cycle_async(dev, rx_period, sleep_period, cb, user_data);
	data->rx_resume = false;
	sx126x_zc_hold_awake(dev, false);

	LOG_DBG("recv_duty_cycle: rx=%uus sleep=%uus (%d)", rx_us, sleep_us, ret);

unlock:
	k_mutex_unlock(&data->common.lock);

	return ret;
}

/* End of a CAD_RX probe's listening window: settle the outcome if no packet
 * did, and give a duty-cycled node its cycle back.
 */
static void sx126x_zc_cad_rx_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct sx126x_zc_data *data = CONTAINER_OF(dwork, struct sx126x_zc_data, cad_rx_work);
	const struct device *dev = data->common.dev;
	struct sx126x_zc_rx_ctx rx;
	int ret;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	if (data->rx_packet_active && data->common.op == LORA_RADIO_OP_RX) {
		/* A packet is still arriving: let it finish */
		k_work_reschedule_for_queue(&data->dio1_wq, &data->cad_rx_work,
					    K_MSEC(sx126x_zc_preamble_grace_ms(data)));
		goto unlock;
	}

	sx126x_zc_cad_rx_resolve(data, atomic_get(&data->cad_rx_signal) ?
				    SX126X_CAD_RX_PREAMBLE : SX126X_CAD_RX_TMOUT);

	if (data->cad_rx_return.op == LORA_RADIO_OP_RX_DUTY_CYCLE &&
	    data->common.op == LORA_RADIO_OP_RX && data->common.rx_cb != NULL) {
		sx126x_zc_hold_awake(dev, true);
		sx126x_zc_rx_suspend(dev, &rx);
		data->rx_resume = true;
		ret = sx126x_zc_rx_begin(dev, LORA_RADIO_OP_RX_DUTY_CYCLE, rx.cb, rx.user_data);
		data->rx_resume = false;
		sx126x_zc_hold_awake(dev, false);
		if (ret < 0) {
			LOG_WRN("Duty cycle not resumed after CAD probe: %d", ret);
		}
	}

	data->cad_rx_return.op = LORA_RADIO_OP_NONE;

unlock:
	k_mutex_unlock(&data->common.lock);
}

/* -- Extension API (sx126x_zc_ext.h) -- */

bool sx126x_zc_is_chip_busy(const struct device *dev)
{
	return sx126x_zc_hal_is_busy(dev);
}

int16_t sx126x_zc_get_rssi_inst(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	uint8_t buf[1];
	int ret;

	/* GPIO read -- bail before stalling wait_busy on the duty-cycle
	 * sleep phase. wait_busy's recovery would force-wake the chip and
	 * break duty cycle. */
	if (sx126x_zc_hal_is_busy(dev)) {
		return -128;
	}
	if (k_mutex_lock(&data->common.lock, K_NO_WAIT) != 0) {
		return -128;
	}

	if (sx126x_zc_hal_is_busy(dev)) {
		k_mutex_unlock(&data->common.lock);
		return -128;
	}

	ret = sx126x_zc_hal_read_cmd(dev, SX126X_CMD_GET_RSSI_INST, buf, 1);
	k_mutex_unlock(&data->common.lock);

	if (ret < 0) {
		return -128;
	}

	return -((int16_t)buf[0] >> 1);
}

bool sx126x_zc_is_receiving(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	uint16_t irq_status = 0;

	/* Primary source of truth: software latch set by the work handler on
	 * HEADER_VALID, cleared by terminal events (RX_DONE / CRC_ERR /
	 * RX_TX_TIMEOUT) and RX (re)start sites.  Covers the entire payload
	 * phase without an SPI access.
	 *
	 * Bounded by a payload deadline: in continuous RX no terminal IRQ is
	 * guaranteed, so a HEADER_VALID that never completes would otherwise pin
	 * this gate true forever and mute TX until reboot. */
	if (data->rx_packet_active) {
		uint32_t seen = (uint32_t)atomic_get(&data->header_seen_at_ms);
		uint32_t now = k_uptime_get_32();

		if (seen == 0 || (now - seen) < sx126x_zc_max_payload_ms(data)) {
			return true;
		}

		if (k_mutex_lock(&data->common.lock, K_NO_WAIT) != 0) {
			/* Chip is busy elsewhere; re-check on the next poll. */
			return true;
		}
		LOG_WRN("RX latch stuck %u ms after HEADER_VALID, releasing TX gate",
			now - seen);
		/* Drop the sticky reception bits so the next poll starts clean. */
		if (sx126x_zc_rx_awake(dev)) {
			sx126x_zc_clear_irq_status(dev, SX126X_IRQ_PREAMBLE_DETECTED |
						     SX126X_IRQ_SYNC_WORD_VALID |
						     SX126X_IRQ_HEADER_VALID |
						     SX126X_IRQ_HEADER_ERR);
		}
		sx126x_zc_reset_rx_busy_signals(data);
		k_mutex_unlock(&data->common.lock);
		return false;
	}

	if (k_mutex_lock(&data->common.lock, K_NO_WAIT) != 0) {
		/* Mutex contended.  Conservative: if the chip should be in RX,
		 * assume we're receiving (the work handler is likely mid-RxDone
		 * holding the mutex).  Avoids racing TX into a packet that's
		 * being decoded right now. */
		return sx126x_zc_op_is_rx(data);
	}

	/* Asleep between operations, or in a duty-cycle sleep phase, the radio
	 * receives nothing and takes no command.
	 */
	if (!sx126x_zc_rx_awake(dev)) {
		k_mutex_unlock(&data->common.lock);
		return false;
	}

	sx126x_zc_get_irq_status(dev, &irq_status);
	sx126x_zc_cad_rx_note(data, irq_status);

	/* HEADER_VALID raw bit, bounded.  Normally this is just the narrow
	 * window between DIO1 firing and the work handler running, and the
	 * latch above takes over within microseconds -- but that holds only
	 * while DIO1 interrupts are actually arriving.  If they stop (a
	 * stalled work queue, or an SoC returning from light sleep with the
	 * pad no longer routed to the GPIO matrix) the handler never runs, the
	 * chip's sticky IRQ bits are never cleared, and rx_packet_active is
	 * never set -- so the bounded latch path above is never reached and
	 * every poll lands here instead.  An unbounded "return true" then
	 * mutes TX until something else intervenes, which in practice means
	 * the Dispatcher's 4 s CAD-timeout recovery: every single transmit
	 * costs 4 s and the node looks like a dying radio rather than a
	 * driver that stopped being interrupted.
	 *
	 * Same deadline as the latch, for the same reason -- releasing early
	 * would let TX start on top of a packet that is still arriving.  This
	 * is a stuck-state safety net, not a timing mechanism. */
	if (irq_status & SX126X_IRQ_HEADER_VALID) {
		uint32_t now = k_uptime_get_32();
		uint32_t seen = (uint32_t)atomic_get(&data->raw_header_seen_at_ms);

		if (seen == 0) {
			/* First observation in this RX cycle.  Use 1 as the
			 * "I am set" sentinel if k_uptime returns 0 at boot. */
			atomic_set(&data->raw_header_seen_at_ms,
			           (atomic_val_t)(now == 0 ? 1U : now));
			k_mutex_unlock(&data->common.lock);
			return true;
		}
		if ((now - seen) < sx126x_zc_max_payload_ms(data)) {
			k_mutex_unlock(&data->common.lock);
			return true;
		}
		LOG_WRN("HEADER_VALID stuck %u ms with no work handler "
			"(DIO1 not arriving?), releasing TX gate",
			now - seen);
		/* Drop the sticky reception bits so the next poll starts clean. */
		sx126x_zc_clear_irq_status(dev, SX126X_IRQ_PREAMBLE_DETECTED |
					     SX126X_IRQ_SYNC_WORD_VALID |
					     SX126X_IRQ_HEADER_VALID |
					     SX126X_IRQ_HEADER_ERR);
		sx126x_zc_reset_rx_busy_signals(data);
		k_mutex_unlock(&data->common.lock);
		return false;
	}

	/* PREAMBLE_DETECTED with SF-aware grace.  PREAMBLE_DETECTED is masked
	 * off DIO1 (chip_init) so the work handler never auto-clears it for
	 * us, and the chip never auto-clears it on foreign-sync-word
	 * mismatch either.  Without a software bound, treating it as
	 * "receiving" pins TX forever on a foreign preamble; treating it as
	 * "not receiving" lets TX abort a real packet in the
	 * PREAMBLE_DETECTED -> HEADER_VALID gap (up to ~530 ms at SF12).
	 *
	 * Compromise: track the first observation timestamp.  Within
	 * preamble + sync + header airtime ("grace"), keep returning true so
	 * a real packet has time to land its HEADER_VALID and promote the
	 * latch.  After grace expires, assume foreign sync word and clear
	 * the bit so TX is allowed.  Grace scales with SF: ~82 ms at SF8,
	 * ~786 ms at SF12. */
	if (irq_status & SX126X_IRQ_PREAMBLE_DETECTED) {
		uint32_t now = k_uptime_get_32();
		uint32_t seen = (uint32_t)atomic_get(&data->preamble_seen_at_ms);

		if (seen == 0) {
			/* First observation in this RX cycle.  Use 1 as the
			 * "I am set" sentinel if k_uptime returns 0 at boot. */
			atomic_set(&data->preamble_seen_at_ms,
				   (atomic_val_t)(now == 0 ? 1U : now));
			k_mutex_unlock(&data->common.lock);
			return true;
		}
		if ((now - seen) < sx126x_zc_preamble_grace_ms(data)) {
			k_mutex_unlock(&data->common.lock);
			return true;
		}
		/* Grace expired with no HEADER_VALID: assume foreign sync
		 * word, release the bit so TX can proceed.  Hardware CAD
		 * inside send_async still gates over actually-busy channel. */
		atomic_set(&data->foreign_pre_ms, (atomic_val_t)seen);
		atomic_inc(&data->foreign_pre_count);
		sx126x_zc_clear_irq_status(dev, SX126X_IRQ_PREAMBLE_DETECTED);
		atomic_set(&data->preamble_seen_at_ms, 0);
		k_mutex_unlock(&data->common.lock);
		return false;
	}

	/* No preamble bit, no header bit: nothing in flight.  Defensive
	 * reset in case a stale timestamp survived a mode change. */
	atomic_set(&data->preamble_seen_at_ms, 0);
	atomic_set(&data->raw_header_seen_at_ms, 0);
	k_mutex_unlock(&data->common.lock);
	return false;
}

void sx126x_zc_set_rx_boost(const struct device *dev, bool enable)
{
	struct sx126x_zc_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	data->rx_boost_enabled = enable;

	/* Now if the radio is listening; otherwise the next reception
	 * applies it.
	 */
	if (sx126x_zc_rx_awake(dev)) {
		ret = sx126x_zc_set_rx_gain(dev, enable);
		if (ret < 0) {
			LOG_WRN("RX gain write failed: %d", ret);
		}
	}

	k_mutex_unlock(&data->common.lock);
}

bool sx126x_zc_set_fem_rx_enable(const struct device *dev, bool enable)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *config = dev->config;

	/* False when the board wires no receive-path select: there is no FEM
	 * RX gain to trade away.  Boards whose only FEM line is the chip
	 * enable land here too -- dropping that would not lower the gain, it
	 * would shut the part down.
	 */
	if (config->lna_bypass.port == NULL) {
		/* Still record it: a board can gain the line later */
		data->fem_rx_off = !enable;
		return false;
	}

	/* Under the radio lock, which sx126x_zc_set_rf_path()'s callers hold:
	 * this runs on the CLI thread, and a TX starting meanwhile drives the
	 * line HIGH, which the write below must not undo.
	 */
	k_mutex_lock(&data->common.lock, K_FOREVER);

	data->fem_rx_off = !enable;

	/* Apply now: a bare GPIO, and a node in continuous RX may not change
	 * operation for minutes.  Only while receiving: TX drives the line
	 * itself, sleep leaves it where it was parked.
	 */
	if (sx126x_zc_op_is_rx(data)) {
		gpio_pin_set_dt(&config->lna_bypass, data->fem_rx_off);
	}

	k_mutex_unlock(&data->common.lock);

	return true;
}

/* Warm sleep then Calibrate(ALL): Semtech's remedy for a jammed AGC.  Runs in
 * a claim of its own and returns 0, so the configuration stays valid.
 */
static int sx126x_zc_reset_agc_fn(const struct device *dev, const void *arg)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *config = dev->config;
	uint8_t sleep_cfg = SX126X_SLEEP_WARM_START;
	int ret;

	ARG_UNUSED(arg);

	/* Calibrate is accepted from STDBY_RC only (DS sec 13.1.12) */
	ret = sx126x_zc_set_standby(dev, SX126X_STANDBY_RC);
	if (ret < 0) {
		goto out;
	}

	/* Warm sleep powers down the analog front end, which resets the AGC,
	 * and keeps the register configuration.
	 */
	ret = sx126x_zc_hal_write_cmd(dev, SX126X_CMD_SET_SLEEP, &sleep_cfg, 1);
	if (ret < 0) {
		goto out;
	}
	k_busy_wait(500);

	/* Back to STDBY_RC through a raw NSS edge, never sx126x_zc_set_standby():
	 * BUSY is high in sleep, and the HAL would burn its 1 s wait_busy()
	 * before sending anything.  The chip initialises into STDBY_RC with
	 * its configuration retained (DS sec 13.1.1).
	 */
	ret = sx126x_zc_hal_wakeup(dev);
	if (ret < 0) {
		goto out;
	}

	/* Full recalibration: ADC, PLL, image, RC oscillators */
	ret = sx126x_zc_calibrate(dev, SX126X_CALIBRATE_ALL);
	if (ret < 0) {
		goto out;
	}
	k_busy_wait(5000);
	ret = sx126x_zc_hal_wait_busy(dev, 50);
	if (ret < 0) {
		goto out;
	}

	/* Calibrate(ALL) defaults the image calibration to 902-928 MHz */
	ret = sx126x_zc_calibrate_image(dev, data->config.frequency);
	if (ret < 0) {
		goto out;
	}

	/* The one operation that might disturb the retention list, off the
	 * packet path: re-assert it here.  Idempotent.
	 */
	ret = sx126x_zc_install_retention_list(dev);
	if (ret < 0) {
		goto out;
	}

	if (config->dio2_tx_enable) {
		ret = sx126x_zc_set_dio2_as_rf_switch(dev, true);
		if (ret < 0) {
			goto out;
		}
	}

	if (data->rx_boost_enabled) {
		ret = sx126x_zc_set_rx_gain(dev, true);
	}

out:
	if (ret < 0) {
		LOG_ERR("AGC reset failed: %d", ret);
	}

	return 0;
}

/* Leaves the radio at rest, out of any reception: the caller re-enters RX. */
void sx126x_zc_reset_agc(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	struct sx126x_zc_rx_ctx rx;
	int ret;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	/* A claim on an unconfigured radio would mark it configured */
	if (data->common.configured) {
		sx126x_zc_rx_suspend(dev, &rx);
		ret = lora_radio_configure(dev, sx126x_zc_reset_agc_fn, NULL);
		if (ret < 0) {
			LOG_WRN("AGC reset skipped: %d", ret);
		}
	}

	k_mutex_unlock(&data->common.lock);
}

uint32_t sx126x_zc_get_dc_timeout_restarts(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	return (uint32_t)atomic_get(&data->dc_timeout_restarts);
}

void sx126x_zc_reset_dc_timeout_restarts(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	atomic_set(&data->dc_timeout_restarts, 0);
}

uint32_t sx126x_zc_get_wakeup_time_us(const struct device *dev)
{
	const struct sx126x_zc_hal_config *config = dev->config;
	/* Context restore + PLL lock: "around 1 ms" per DS fig 13-2 ("not
	 * accurate and may vary"), plus 500 us margin for the save side. */
	uint32_t us = 1500;

	/* DS rev 2.2 sec 13.1.7 note: with a chip-controlled TCXO, the
	 * programmed startup delay is inserted between the sleep and RX
	 * periods of every duty-cycle wake -- pure deaf time, outside both
	 * programmed periods. */
	if (config->dio3_tcxo_enable) {
		us += config->tcxo_startup_delay_ms * 1000U;
	}
	return us;
}

/* -- Extension API: adaptive CAD -- */

void sx126x_zc_cad_set_peak_offset(const struct device *dev, int8_t offset)
{
	struct sx126x_zc_data *data = dev->data;

	data->cad_peak_offset = offset;
}

uint8_t sx126x_zc_cad_base_peak(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	return sx126x_zc_cad_base_peak_cfg(&data->config);
}

/* One CAD at base + peak_offset, from a callback reception.  0 free, 1 busy
 * with the radio at rest, 2 busy with the radio listening on what it found
 * for up to sx126x_zc_cad_rx_timeout_ms(): the caller must not re-enter RX, and
 * reads sx126x_zc_cad_rx_outcome() after that.  A duty-cycled node gets its cycle
 * back when the window closes.
 */
int sx126x_zc_cad_probe(const struct device *dev, int8_t peak_offset)
{
	struct sx126x_zc_data *data = dev->data;
	int peak = CLAMP((int)sx126x_zc_cad_base_peak(dev) + peak_offset,
			 SX126X_CAD_PEAK_MIN, SX126X_CAD_PEAK_MAX);
	struct sx126x_zc_rx_ctx rx;
	int ret;

	k_mutex_lock(&data->common.lock, K_FOREVER);

	if (!data->common.configured) {
		ret = -EINVAL;
		goto unlock;
	}

	(void)k_work_cancel_delayable(&data->cad_rx_work);
	atomic_set(&data->cad_rx_state, SX126X_CAD_RX_IDLE);

	sx126x_zc_hold_awake(dev, true);
	sx126x_zc_rx_suspend(dev, &rx);

	ret = sx126x_zc_cad_claimed(dev, (uint8_t)peak);

	/* Activity: listen on the signal found, so the probe learns whether
	 * it was a packet.  Continuous even on a duty-cycled node, whose sleep
	 * would miss it.
	 */
	if (ret > 0 && rx.op != LORA_RADIO_OP_NONE) {
		atomic_set(&data->cad_rx_signal, 0);
		atomic_set(&data->cad_rx_state, SX126X_CAD_RX_ARMED);
		data->rx_resume = true;
		ret = lora_radio_recv_async(dev, rx.cb, rx.user_data);
		data->rx_resume = false;
		if (ret == 0) {
			data->cad_rx_return = rx;
			k_work_reschedule_for_queue(&data->dio1_wq, &data->cad_rx_work,
						    K_MSEC(sx126x_zc_max_payload_ms(data)));
			ret = 2;
		} else {
			atomic_set(&data->cad_rx_state, SX126X_CAD_RX_IDLE);
		}
	}

	sx126x_zc_hold_awake(dev, false);

unlock:
	k_mutex_unlock(&data->common.lock);

	return ret;
}

int8_t sx126x_zc_get_last_snr_x4(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	return data->last_snr_x4;
}

void sx126x_zc_lbt_rx_evidence(const struct device *dev, uint8_t *pre_flags,
			    uint32_t *foreign_ms, uint32_t *foreign_count)
{
	struct sx126x_zc_data *data = dev->data;

	*pre_flags = (uint8_t)atomic_get(&data->lbt_pre_flags);
	*foreign_ms = (uint32_t)atomic_get(&data->foreign_pre_ms);
	*foreign_count = (uint32_t)atomic_get(&data->foreign_pre_count);
}

uint32_t sx126x_zc_cad_rx_timeout_ms(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;

	/* The window sx126x_zc_cad_probe() listens for */
	return sx126x_zc_max_payload_ms(data);
}

int sx126x_zc_cad_rx_outcome(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	atomic_val_t st = atomic_get(&data->cad_rx_state);

	if (st != SX126X_CAD_RX_PACKET && st != SX126X_CAD_RX_TMOUT &&
	    st != SX126X_CAD_RX_PREAMBLE) {
		return 0;  /* nothing armed, or still listening */
	}

	atomic_set(&data->cad_rx_state, SX126X_CAD_RX_IDLE);
	/* 1 packet, 2 nothing seen, 3 preamble/header but nothing decoded */
	return (st == SX126X_CAD_RX_PACKET) ? 1 :
	       (st == SX126X_CAD_RX_PREAMBLE) ? 3 : 2;
}

static DEVICE_API(lora, sx126x_zc_lora_api) = {
	.config = sx126x_zc_lora_config,
	.send = lora_radio_send,
	.send_async = sx126x_zc_lora_send_async,
	.recv = lora_radio_recv,
	.recv_async = sx126x_zc_lora_recv_async,
	.recv_duty_cycle_async = sx126x_zc_lora_recv_duty_cycle_async,
	.airtime = lora_radio_airtime,
	.test_cw = lora_radio_test_cw,
	.rssi = lora_radio_rssi,
};

#ifdef CONFIG_PM_DEVICE
static int sx126x_zc_pm_action(const struct device *dev,
			    enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		sx126x_zc_disconnect_rf_gpios(dev);
		return 0;
	case PM_DEVICE_ACTION_RESUME:
		return sx126x_zc_reconnect_rf_gpios(dev);
	default:
		return -ENOTSUP;
	}
}
#endif

static int sx126x_zc_init(const struct device *dev)
{
	struct sx126x_zc_data *data = dev->data;
	const struct sx126x_zc_hal_config *config = dev->config;
	int ret;

	/* Initialize data structures */
	lora_radio_init(dev);
	k_sem_init(&data->cad_sem, 0, 1);
	sx126x_zc_reset_rx_busy_signals(data);
	/* The DTS rx-boosted property until sx126x_zc_set_rx_boost() says otherwise */
	data->rx_boost_enabled = config->rx_boosted;
	/* The calibration the chip ships with, so a 0x08AC write before the
	 * first configuration keeps the factory AgcSensiAdjust.
	 */
	data->agc_sensi_adjust = SX126X_AGC_SENSI_ADJUST_HIGH_BAND;
	k_work_init_delayable(&data->dc_watchdog_work, sx126x_zc_dc_watchdog_handler);
	k_work_init_delayable(&data->cad_rx_work, sx126x_zc_cad_rx_work_handler);

	k_work_queue_start(&data->dio1_wq, sx126x_zc_dio1_wq_stack,
			   K_THREAD_STACK_SIZEOF(sx126x_zc_dio1_wq_stack),
			   CONFIG_SYSTEM_WORKQUEUE_PRIORITY,
			   &(const struct k_work_queue_config){ .name = "sx126x_zc_dio1" });

	/* Initialize HAL */
	ret = sx126x_zc_hal_init(dev);
	if (ret < 0) {
		LOG_ERR("HAL init failed: %d", ret);
		return ret;
	}

	/* Setup DIO1 interrupt callback */
	ret = sx126x_zc_hal_set_dio1_callback(dev, sx126x_zc_dio1_callback);
	if (ret < 0) {
		LOG_ERR("DIO1 callback setup failed: %d", ret);
		return ret;
	}

	/* Initialize chip */
	ret = sx126x_zc_chip_init(dev);
	if (ret < 0) {
		LOG_ERR("Chip init failed: %d", ret);
		return ret;
	}

	/*
	 * Place the radio into sleep mode upon boot.
	 * The required lora_config call before transmission or reception
	 * will wake the radio. It is automatically placed back into sleep
	 * mode upon TX or RX completion.
	 */
	if (IS_ENABLED(CONFIG_LORA_SX126X_ZC_SLEEP)) {
		ret = sx126x_zc_sleep(dev);
		if (ret < 0) {
			LOG_ERR("Initial sleep failed: %d", ret);
			return ret;
		}
	}

	return 0;
}

/*
 * External SX126x device instantiation
 */
#ifdef CONFIG_LORA_SX126X_ZC_STANDALONE

#define SX126X_INIT(node_id, variant_in)							\
	static struct sx126x_zc_data sx126x_zc_data_##node_id;					\
												\
	static const struct sx126x_zc_hal_config sx126x_zc_config_##node_id = {			\
		.common = { .ops = &sx126x_zc_radio_ops },						\
		.spi = SPI_DT_SPEC_GET(node_id, SPI_WORD_SET(8) | SPI_TRANSFER_MSB),		\
		.reset = GPIO_DT_SPEC_GET(node_id, reset_gpios),				\
		.busy = GPIO_DT_SPEC_GET(node_id, busy_gpios),					\
		.dio1 = GPIO_DT_SPEC_GET(node_id, dio1_gpios),					\
		.variant = variant_in,								\
		.antenna_enable = GPIO_DT_SPEC_GET_OR(node_id, antenna_enable_gpios, {0}),	\
		.tx_enable = GPIO_DT_SPEC_GET_OR(node_id, tx_enable_gpios, {0}),		\
		.rx_enable = GPIO_DT_SPEC_GET_OR(node_id, rx_enable_gpios, {0}),		\
		.lna_bypass = GPIO_DT_SPEC_GET_OR(node_id, lna_bypass_gpios, {0}),		\
		.dio2_tx_enable = DT_PROP(node_id, dio2_tx_enable),				\
		.dio3_tcxo_enable = DT_NODE_HAS_PROP(node_id, dio3_tcxo_voltage),		\
		.dio3_tcxo_voltage = DT_PROP_OR(node_id, dio3_tcxo_voltage, 0),			\
		.tcxo_startup_delay_ms = DT_PROP_OR(node_id, tcxo_power_startup_delay_ms, 10),	\
		.rx_boosted = DT_PROP(node_id, rx_boosted),					\
		.regulator_ldo = DT_PROP(node_id, regulator_ldo),				\
		.force_ldro = DT_PROP(node_id, force_ldro),					\
	};											\
												\
	PM_DEVICE_DT_DEFINE(node_id, sx126x_zc_pm_action);						\
												\
	DEVICE_DT_DEFINE(node_id, sx126x_zc_init, PM_DEVICE_DT_GET(node_id),			\
			 &sx126x_zc_data_##node_id, &sx126x_zc_config_##node_id,			\
			 POST_KERNEL, CONFIG_LORA_INIT_PRIORITY,				\
			 &sx126x_zc_lora_api);

DT_FOREACH_STATUS_OKAY_VARGS(semtech_sx1262, SX126X_INIT, SX126X_SX1262)
DT_FOREACH_STATUS_OKAY_VARGS(semtech_sx1261, SX126X_INIT, SX126X_SX1261)
DT_FOREACH_STATUS_OKAY_VARGS(semtech_sx1268, SX126X_INIT, SX126X_SX1268)
DT_FOREACH_STATUS_OKAY_VARGS(semtech_llcc68, SX126X_INIT, SX126X_LLCC68)

#endif /* CONFIG_LORA_SX126X_ZC_STANDALONE */

/*
 * STM32WL Sub-GHz radio device instantiation
 */
#ifdef CONFIG_LORA_SX126X_ZC_STM32WL

#define SX126X_STM32WL_PA_OUTPUT(inst)						\
	COND_CODE_1(DT_INST_ENUM_IDX(inst, power_amplifier_output),		\
		    (SX126X_PA_OUTPUT_RFO_HP), (SX126X_PA_OUTPUT_RFO_LP))

#define SX126X_STM32WL_INIT(inst)						\
	static struct sx126x_zc_data sx126x_zc_stm32wl_data_##inst;		\
										\
	static const struct sx126x_zc_hal_config sx126x_zc_stm32wl_config_##inst = { \
		.common = { .ops = &sx126x_zc_radio_ops },			\
		.spi = SPI_DT_SPEC_INST_GET(inst,				\
					    SPI_WORD_SET(8) | SPI_TRANSFER_MSB), \
		.pa_output = SX126X_STM32WL_PA_OUTPUT(inst),			\
		.rfo_lp_max_power = DT_INST_PROP(inst, rfo_lp_max_power),	\
		.rfo_hp_max_power = DT_INST_PROP(inst, rfo_hp_max_power),	\
		.variant = SX126X_STM32WL,					\
		.antenna_enable = GPIO_DT_SPEC_INST_GET_OR(inst,		\
							   antenna_enable_gpios, \
							   {0}),		\
		.tx_enable = GPIO_DT_SPEC_INST_GET_OR(inst, tx_enable_gpios,	\
						      {0}),			\
		.rx_enable = GPIO_DT_SPEC_INST_GET_OR(inst, rx_enable_gpios,	\
						      {0}),			\
		.lna_bypass = GPIO_DT_SPEC_INST_GET_OR(inst, lna_bypass_gpios,	\
						       {0}),			\
		.dio2_tx_enable = DT_INST_PROP(inst, dio2_tx_enable),		\
		.dio3_tcxo_enable = DT_INST_NODE_HAS_PROP(inst, dio3_tcxo_voltage), \
		.dio3_tcxo_voltage = DT_INST_PROP_OR(inst, dio3_tcxo_voltage, 0), \
		.tcxo_startup_delay_ms = DT_INST_PROP_OR(inst,			\
						tcxo_power_startup_delay_ms, 10), \
		.rx_boosted = DT_INST_PROP(inst, rx_boosted),			\
		.regulator_ldo = DT_INST_PROP(inst, regulator_ldo),		\
		.force_ldro = DT_INST_PROP(inst, force_ldro),			\
	};									\
										\
	PM_DEVICE_DT_INST_DEFINE(inst, sx126x_zc_pm_action);			\
										\
	DEVICE_DT_INST_DEFINE(inst, sx126x_zc_init,				\
			      PM_DEVICE_DT_INST_GET(inst),			\
			      &sx126x_zc_stm32wl_data_##inst,			\
			      &sx126x_zc_stm32wl_config_##inst,			\
			      POST_KERNEL, CONFIG_LORA_INIT_PRIORITY,		\
			      &sx126x_zc_lora_api);

#define DT_DRV_COMPAT st_stm32wl_subghz_radio
DT_INST_FOREACH_STATUS_OKAY(SX126X_STM32WL_INIT)

#undef DT_DRV_COMPAT

#endif /* CONFIG_LORA_SX126X_ZC_STM32WL */
