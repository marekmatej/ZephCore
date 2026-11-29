# Copyright (c) 2026 Carlo Caione <ccaione@baylibre.com>
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

# lora_radio.h, the native operation layer's header
zephyr_library_include_directories(${ZEPHYR_BASE}/drivers/lora/native/common)

zephyr_library_sources(
  sx126x_zc.c
  sx126x_zc_hal_common.c
)

zephyr_library_sources_ifdef(CONFIG_LORA_SX126X_ZC_STANDALONE
  sx126x_zc_hal.c
)

zephyr_library_sources_ifdef(CONFIG_LORA_SX126X_ZC_STM32WL
  sx126x_zc_hal_stm32wl.c
)
