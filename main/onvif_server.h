/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ONVIF Profile S service: HTTP SOAP handlers + WS-Discovery.
 * Allows NVR/VMS clients to auto-discover the camera and get stream URIs.
 *
 * Note: ONVIF snapshot (CONFIG_ONVIF_SNAPSHOT_ENABLED) is disabled on this
 * branch. The encoder is dedicated to bulk/RTSP streaming and cannot switch
 * formats at runtime without stopping the pipeline.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the ONVIF service (HTTP server + WS-Discovery)
 *
 * Starts an HTTP server on CONFIG_ONVIF_HTTP_PORT with SOAP endpoints
 * for ONVIF device and media services, plus a WS-Discovery responder
 * on UDP multicast port 3702.
 *
 * @return ESP_OK on success
 */
esp_err_t onvif_server_start(void);

#ifdef __cplusplus
}
#endif
