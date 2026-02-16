/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unified network initialization supporting Ethernet and/or WiFi via Kconfig.
 */

#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize all configured network interfaces (Ethernet and/or WiFi)
 *
 * Reads CONFIG_NET_ETHERNET and CONFIG_NET_WIFI to determine which interfaces
 * to initialize.  Starts TCP/IP stack and event loop.  Non-blocking — DHCP
 * and WiFi association run in background.
 *
 * @return ESP_OK if at least one interface initialized successfully
 */
esp_err_t net_init(void);

/**
 * @brief Get the IP address of the first active network interface
 *
 * Checks WiFi first, then Ethernet.  Returns "0.0.0.0" if no interface has IP.
 *
 * @param buf     Buffer to write dotted-decimal IP string
 * @param buflen  Buffer size (at least 16 bytes)
 */
void net_get_local_ip(char *buf, size_t buflen);

/**
 * @brief Check if any network interface has a valid IP address
 *
 * @return true if at least one interface is connected with IP
 */
bool net_is_connected(void);

#ifdef __cplusplus
}
#endif
