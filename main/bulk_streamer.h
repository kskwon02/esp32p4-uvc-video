/* bulk_streamer.h — USB vendor-class bulk MPEG-TS streamer public API
 *
 * Registers a TinyUSB vendor interface (class=0xFF) with:
 *   EP 0x01 OUT — 1-byte commands from host
 *   EP 0x81 IN  — MPEG-TS H.264 stream to host
 *
 * Usage:
 *   1. Call bulk_streamer_init() once from app_main after other subsystems.
 *   2. The module self-manages state based on host commands:
 *        'P' -> attach to encoder_pipeline, begin streaming
 *        'X' -> detach, stop streaming
 *        '?' -> send one-line stats on IN endpoint
 *   3. No further interaction needed; USB mount/unmount are handled internally.
 */
#pragma once
#include "esp_err.h"

/*
 * Initialize the bulk streamer.
 *
 * Installs the TinyUSB driver (vendor class, NULL descriptors — driven by
 * Kconfig), creates the internal management task pinned to CPU1 at priority 24,
 * and arms the OUT endpoint for command reception.
 *
 * Must be called from task context (not ISR). Call once.
 * Returns ESP_OK on success, or propagates tinyusb_driver_install() error.
 */
esp_err_t bulk_streamer_init(void);
