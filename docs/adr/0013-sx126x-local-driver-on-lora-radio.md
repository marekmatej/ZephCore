# ADR 0013 — SX126x is a ZephCore-local driver on upstream's `lora_radio` layer

Status: accepted (recorded 2026-11-29)

## Context

Patch `0003` carried ZephCore's SX126x changes against upstream `drivers/lora/native/sx126x`: its own operation
state machine (RX duty cycle, CAD and LBT inside `send_async`, the RX-busy gate, the parked-RX watchdog), chip
fixes, and the extension API the C++ adapter uses. Between 2026-11-13 and 11-23 upstream moved the driver's
operation handling into a shared layer, `drivers/lora/native/common/lora_radio.c` (Carlo Caione,
`8bee9cab8aa..d18a27f75b3`): the layer owns the claim, the lock, TX/RX/CW, the waiting caller and the interrupt
work, and the driver supplies `struct lora_radio_ops`. `0003` no longer applied.

Keeping ZephCore's state machine would mean a patch that undoes upstream's move. The goal is the opposite: get
closer to upstream and keep every ZephCore fix. `lora_radio` has no CAD operation, refuses a send while a
reception runs, drops failed receptions silently, keeps duty-cycle periods in ms and runs on the system work
queue; the adapter (`zephcore/adapters/radio/LoRaRadio.cpp`) relies on all of those working the other way.

## Decision

- ZephCore keeps its own copy of the driver, in `patches/zephyr-new/drivers/lora/sx126x_zc/`, copied into the
  Zephyr tree at configure time like `lr11xx` and `lr20xx`. Files and symbols carry a `zc` suffix
  (`sx126x_zc.c`, `sx126x_zc_*`, `CONFIG_LORA_SX126X_ZC*`, `<zephyr/drivers/lora/sx126x_zc_ext.h>`), so nothing
  is mistaken for upstream's. Register and command macros keep the datasheet names.
- It is built on `lora_radio` **unmodified**: `select LORA_NATIVE_RADIO`, `lora_radio.h` from
  `${ZEPHYR_BASE}/drivers/lora/native/common`. It binds the same compatibles as upstream's driver (SX1261/2/8,
  LLCC68, STM32WL sub-GHz), so board devicetrees do not change; `zephcore_common.conf` sets
  `CONFIG_LORA_SX126X_NATIVE=n`, and `LORA_SX126X_ZC` depends on it being off. GFSK is not carried.
- Patch `0001` hooks the driver into `drivers/lora/{Kconfig,CMakeLists.txt}`. Patch `0003` shrinks to the
  `lna-bypass-gpios` property in `semtech,sx126x-base.yaml`.
- Chip-level fixes live in the ops and their helpers: band AGC calibration, retention list, Sec 15.1 per TX,
  Sec 15.2 clamp, airtime-scaled SetTx timeout, PA/OCP re-assert, 800 µs ramp, CRC-flag and header-error
  rejects, quarter-dB SNR, standby before every sleep, the fresh-duty-cycle-entry recalibration (in
  `rx_prepare`).
- What `lora_radio` does not provide is built from its public API in the driver:
  - **Interrupt bookkeeping** in the `irq_get` op: the HEADER_VALID latch, CAD_RX outcome, duty-cycle timeout
    count.
  - **DIO1 work queue**: the DIO1 callback submits `common.irq_work` to the driver's own `sx126x_dio1` queue.
  - **CAD**: run inside a `lora_radio_configure()` claim (the step returns 0, so the configuration stays
    valid); the DIO1 callback signals its verdict.
  - **Send from RX, LBT**: `send_async` stops the reception, runs the CAD claim, and on a busy channel resumes
    the reception and returns `-EBUSY`; otherwise `lora_radio_send_async()`. A hold-awake flag keeps the radio in
    STDBY between the operations of one call, so LBT gains no sleep and wake.
  - **Idempotent reception**: `recv_async` / `recv_duty_cycle_async` swap the callback when already receiving the
    same way, re-arm without recalibration from a running reception, and `NULL` stops either kind.
  - **Duty-cycle periods** are kept in µs by the driver; the `rx_duty_cycle_start` op ignores `lora_radio`'s ms.
  - **Failed receptions** reach the callback as `(NULL, 0)` from the `rx_read` op.
  - **CAD probe**: CAD in a claim, then on activity a continuous reception for one maximum-length packet; a
    delayable work closes the window, settles the outcome and gives a duty-cycled node its cycle back.
  - **AGC reset**: a `lora_radio_configure()` step, after stopping the reception.
  - The extension API takes `common.lock` and only talks to an awake receiver.
- The `.cad` / `.cad_async` API slots are not provided (no caller); `.send`, `.recv`, `.test_cw`, `.rssi` and
  `.airtime` are `lora_radio`'s.

## Consequences

- Taken from upstream with the layer: interrupt work under the lock, every operation ending in one place, stale
  interrupts cleared after an abort, configuration invalidated by a failed configure, an operation aborted when
  the interrupt status cannot be read, RSSI and airtime under the lock. These retire the hand-made fixes for the
  "stranded state machine" and the Tx timeout under duty cycle.
- Behaviour changes, built only, not yet run on air:
  - RX is re-armed after the callback returns instead of before it.
  - A positive CAD probe listens continuously for one maximum-length packet and returns to the duty cycle when
    that window closes, instead of when the chip's own Rx timeout fires.
  - The duty-cycle re-arm after a packet writes the RX gain before SetRxDutyCycle, not after (which waited out
    BUSY into the next window).
  - `is_receiving`, `set_rx_boost` and the RSSI read no longer send commands to a sleeping radio.
  - Interrupt status is cleared before every TX and CAD (DIO1 is edge-triggered).
  - A failed watchdog re-arm ends the reception (the adapter's RX recovery restarts it) instead of being ignored.
- Upstream changes to `drivers/lora/native/sx126x` no longer surface as rebase conflicts; they are followed by
  hand on each Zephyr bump. `lora_radio` changes reach the driver directly.
- Exit path: propose the generic parts to upstream (a CAD operation with LBT, a standing background reception that
  a send may interrupt, failed receptions reported to async receivers, µs duty-cycle periods, a work-queue
  choice). Each one accepted thins this driver; the end state is upstream's driver plus configuration.
