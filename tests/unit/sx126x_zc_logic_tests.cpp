#include "test.h"
#include <cerrno>
#include <cstdint>

namespace {
// The generated include holds the sx126x_zc driver's own reception wrappers and
// interrupt bookkeeping. lora_radio's RX entry points, the bus and the kernel are
// modelled here: a claimed radio refuses another reception, NULL stops only the
// matching kind, as in drivers/lora/native/common/lora_radio.c.
using atomic_t = long;
using atomic_val_t = long;
bool atomic_cas(atomic_t *target, atomic_val_t old_value, atomic_val_t new_value)
{
	if (*target != old_value) return false;
	*target = new_value;
	return true;
}
atomic_val_t atomic_get(const atomic_t *target) { return *target; }
void atomic_set(atomic_t *target, atomic_val_t value) { *target = value; }
void atomic_inc(atomic_t *target) { ++*target; }

uint32_t now_ms = 0;
uint32_t k_uptime_get_32() { return now_ms; }

struct k_timeout_t { int64_t ticks; };
constexpr k_timeout_t K_FOREVER{-1};
constexpr k_timeout_t K_NO_WAIT{0};
#define K_TIMEOUT_EQ(a, b) ((a).ticks == (b).ticks)
// One tick per microsecond, so periods read back exactly
uint32_t k_ticks_to_us_ceil32(int64_t ticks) { return uint32_t(ticks); }
k_timeout_t us(int64_t value) { return k_timeout_t{value}; }

struct k_mutex { int depth = 0; };
int k_mutex_lock(k_mutex *mutex, k_timeout_t) { ++mutex->depth; return 0; }
void k_mutex_unlock(k_mutex *mutex) { --mutex->depth; }

template<typename... Args> void log_boundary(Args...) {}
#define LOG_DBG(...) log_boundary(__VA_ARGS__)
#define LOG_ERR(...) log_boundary(__VA_ARGS__)
template<typename T> T MAX(T a, T b) { return a > b ? a : b; }

enum lora_radio_op {
	LORA_RADIO_OP_NONE = 0, LORA_RADIO_OP_CONFIG, LORA_RADIO_OP_TX, LORA_RADIO_OP_CW,
	LORA_RADIO_OP_RX, LORA_RADIO_OP_RX_DUTY_CYCLE,
};
struct device;
typedef void (*lora_recv_cb)(const device *, uint8_t *, uint16_t, int16_t, int8_t, void *);
struct lora_radio_data {
	k_mutex lock;
	lora_radio_op op = LORA_RADIO_OP_NONE;
	lora_recv_cb rx_cb = nullptr;
	void *rx_cb_user_data = nullptr;
};
struct sx126x_zc_rx_ctx { lora_radio_op op; lora_recv_cb cb; void *user_data; };

constexpr uint16_t SX126X_IRQ_TX_DONE = 0x0001, SX126X_IRQ_RX_DONE = 0x0002,
	SX126X_IRQ_PREAMBLE_DETECTED = 0x0004, SX126X_IRQ_HEADER_VALID = 0x0010,
	SX126X_IRQ_HEADER_ERR = 0x0020, SX126X_IRQ_CRC_ERR = 0x0040,
	SX126X_IRQ_RX_TX_TIMEOUT = 0x0200;
constexpr int SX126X_CAD_RX_IDLE = 0, SX126X_CAD_RX_ARMED = 1, SX126X_CAD_RX_PACKET = 2;

struct sx126x_zc_data {
	lora_radio_data common;
	uint32_t dc_rx_us = 0, dc_sleep_us = 0;
	bool rx_resume = false, rx_packet_active = false;
	atomic_t preamble_seen_at_ms = 0, header_seen_at_ms = 0, raw_header_seen_at_ms = 0;
	atomic_t dc_timeout_restarts = 0, cad_rx_state = 0, cad_rx_signal = 0;
	sx126x_zc_rx_ctx cad_rx_return{LORA_RADIO_OP_NONE, nullptr, nullptr};
	// Model state
	uint16_t pending_irq = 0;
	int status_error = 0;
	unsigned rx_starts = 0, dc_starts = 0, holds = 0;
	bool resume_at_start = false;
};
struct device { sx126x_zc_data *data; };

int sx126x_zc_get_irq_status(const device *dev, uint16_t *status)
{
	if (dev->data->status_error) return dev->data->status_error;
	*status = dev->data->pending_irq;
	return 0;
}
int sx126x_zc_clear_irq_status(const device *dev, uint16_t mask)
{
	dev->data->pending_irq &= uint16_t(~mask);
	return 0;
}
void sx126x_zc_hold_awake(const device *dev, bool hold) { dev->data->holds += hold; }

int lora_radio_recv_async(const device *dev, lora_recv_cb cb, void *user_data)
{
	auto &c = dev->data->common;
	if (cb == nullptr) {
		if (c.op == LORA_RADIO_OP_RX) { c.op = LORA_RADIO_OP_NONE; c.rx_cb = nullptr; }
		return 0;
	}
	if (c.op != LORA_RADIO_OP_NONE) return -EBUSY;
	c.op = LORA_RADIO_OP_RX; c.rx_cb = cb; c.rx_cb_user_data = user_data;
	++dev->data->rx_starts;
	dev->data->resume_at_start = dev->data->rx_resume;
	return 0;
}
int lora_radio_recv_duty_cycle_async(const device *dev, k_timeout_t, k_timeout_t,
				     lora_recv_cb cb, void *user_data)
{
	auto &c = dev->data->common;
	if (cb == nullptr) {
		if (c.op == LORA_RADIO_OP_RX_DUTY_CYCLE) { c.op = LORA_RADIO_OP_NONE; c.rx_cb = nullptr; }
		return 0;
	}
	if (c.op != LORA_RADIO_OP_NONE) return -EBUSY;
	c.op = LORA_RADIO_OP_RX_DUTY_CYCLE; c.rx_cb = cb; c.rx_cb_user_data = user_data;
	++dev->data->dc_starts;
	dev->data->resume_at_start = dev->data->rx_resume;
	return 0;
}

#include "sx126x_zc_logic.inc"

void cb_a(const device *, uint8_t *, uint16_t, int16_t, int8_t, void *) {}
void cb_b(const device *, uint8_t *, uint16_t, int16_t, int8_t, void *) {}
} // namespace

TEST(sx126x_zc_dc_steps, "UNIT-SX126X-ZC-001", "Duty-cycle periods convert to 15.625 us steps, at least 1 ms") {
	CHECK(sx126x_zc_dc_steps(1000) == 64);
	CHECK(sx126x_zc_dc_steps(15625) == 1000);
	CHECK(sx126x_zc_dc_steps(1500) == 96);
	CHECK(sx126x_zc_dc_steps(500) == 64);
	CHECK(sx126x_zc_dc_steps(0) == 64);
}

TEST(sx126x_zc_recv_async_idempotent, "UNIT-SX126X-ZC-002", "recv_async swaps the callback of a running reception and cancels either kind") {
	sx126x_zc_data d; device dev{&d};
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_a, nullptr) == 0);
	CHECK(d.common.op == LORA_RADIO_OP_RX && d.rx_starts == 1);
	int user = 0;
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_b, &user) == 0);
	CHECK(d.rx_starts == 1 && d.common.rx_cb == cb_b && d.common.rx_cb_user_data == &user);
	CHECK(sx126x_zc_lora_recv_async(&dev, nullptr, nullptr) == 0);
	CHECK(d.common.op == LORA_RADIO_OP_NONE);

	// From a running duty cycle: stopped, then continuous
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1000), us(9000), cb_a, nullptr) == 0);
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_b, nullptr) == 0);
	CHECK(d.common.op == LORA_RADIO_OP_RX && d.rx_starts == 2 && d.common.rx_cb == cb_b);

	// Cancel stops a duty cycle too
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1000), us(9000), cb_a, nullptr) == 0);
	CHECK(sx126x_zc_lora_recv_async(&dev, nullptr, nullptr) == 0);
	CHECK(d.common.op == LORA_RADIO_OP_NONE);

	// A transmission owns the radio: refused, not swapped
	d.common.op = LORA_RADIO_OP_TX;
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_a, nullptr) == -EBUSY);
	CHECK(d.common.lock.depth == 0);
}

TEST(sx126x_zc_recv_dc_rearm, "UNIT-SX126X-ZC-003", "recv_duty_cycle_async keeps same periods, re-arms changed ones without recalibration") {
	sx126x_zc_data d; device dev{&d};
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, K_FOREVER, us(9000), cb_a, nullptr) == -EINVAL);
	CHECK(d.dc_starts == 0);

	// Fresh entry: recalibrates
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1000), us(9000), cb_a, nullptr) == 0);
	CHECK(d.dc_starts == 1 && !d.resume_at_start);
	CHECK(d.dc_rx_us == 1000 && d.dc_sleep_us == 9000);

	// Same periods: callback swap only
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1000), us(9000), cb_b, nullptr) == 0);
	CHECK(d.dc_starts == 1 && d.common.rx_cb == cb_b);

	// New periods from a running cycle: re-armed as a re-entry
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1200), us(8000), cb_b, nullptr) == 0);
	CHECK(d.dc_starts == 2 && d.resume_at_start && !d.rx_resume);
	CHECK(d.dc_rx_us == 1200 && d.dc_sleep_us == 8000);

	// From continuous RX: a re-entry too
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_a, nullptr) == 0);
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1200), us(8000), cb_a, nullptr) == 0);
	CHECK(d.dc_starts == 3 && d.resume_at_start);

	// The caller choosing a mode drops a CAD probe's return mode
	d.cad_rx_return.op = LORA_RADIO_OP_RX_DUTY_CYCLE;
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, us(1200), us(8000), cb_a, nullptr) == 0);
	CHECK(d.cad_rx_return.op == LORA_RADIO_OP_NONE);

	// Cancel stops continuous reception too
	CHECK(sx126x_zc_lora_recv_async(&dev, nullptr, nullptr) == 0);
	CHECK(sx126x_zc_lora_recv_async(&dev, cb_a, nullptr) == 0);
	CHECK(sx126x_zc_lora_recv_duty_cycle_async(&dev, K_NO_WAIT, K_NO_WAIT, nullptr, nullptr) == 0);
	CHECK(d.common.op == LORA_RADIO_OP_NONE && d.common.lock.depth == 0);
}

TEST(sx126x_zc_irq_latch, "UNIT-SX126X-ZC-004", "irq_get keeps the RX-busy latch, DC timeout count and CAD_RX outcome") {
	sx126x_zc_data d; device dev{&d};
	uint32_t irq = 0;

	// HEADER_VALID alone promotes the latch; 1 stands in for a zero uptime
	now_ms = 0;
	d.preamble_seen_at_ms = 5;
	d.pending_irq = SX126X_IRQ_HEADER_VALID;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(irq == SX126X_IRQ_HEADER_VALID && d.pending_irq == 0);
	CHECK(d.rx_packet_active && d.header_seen_at_ms == 1 && d.preamble_seen_at_ms == 0);

	// A terminal event wins on co-fire
	now_ms = 700;
	d.pending_irq = SX126X_IRQ_HEADER_VALID | SX126X_IRQ_RX_DONE;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(!d.rx_packet_active && d.header_seen_at_ms == 0);

	// Timeouts count in duty cycle only
	d.common.op = LORA_RADIO_OP_RX;
	d.pending_irq = SX126X_IRQ_RX_TX_TIMEOUT;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(d.dc_timeout_restarts == 0);
	d.common.op = LORA_RADIO_OP_RX_DUTY_CYCLE;
	d.pending_irq = SX126X_IRQ_RX_TX_TIMEOUT;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(d.dc_timeout_restarts == 1);

	// An armed CAD_RX notes a preamble, and a completed packet resolves it
	d.cad_rx_state = SX126X_CAD_RX_ARMED;
	d.pending_irq = SX126X_IRQ_PREAMBLE_DETECTED;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(d.cad_rx_signal == 1 && d.cad_rx_state == SX126X_CAD_RX_ARMED);
	d.pending_irq = SX126X_IRQ_RX_DONE | SX126X_IRQ_CRC_ERR;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(d.cad_rx_state == SX126X_CAD_RX_PACKET);

	// Nothing armed: a packet resolves nothing
	d.cad_rx_state = SX126X_CAD_RX_IDLE;
	d.pending_irq = SX126X_IRQ_RX_DONE;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == 0);
	CHECK(d.cad_rx_state == SX126X_CAD_RX_IDLE);

	// A failed status read is returned and changes nothing
	d.status_error = -EIO;
	d.pending_irq = SX126X_IRQ_HEADER_VALID;
	CHECK(sx126x_zc_irq_get(&dev, &irq) == -EIO);
	CHECK(!d.rx_packet_active && d.pending_irq == SX126X_IRQ_HEADER_VALID);
}
