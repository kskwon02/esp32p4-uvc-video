/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the performance monitor task
 *
 * Periodically (every 5s) logs CPU usage per core and heap memory stats
 * to the serial console. Streaming stats are reported by bulk_streamer
 * itself via the '?' command.
 *
 * @return ESP_OK on success, ESP_FAIL if task creation fails
 */
esp_err_t perf_monitor_start(void);

#ifdef __cplusplus
}
#endif
