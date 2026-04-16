/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal RTSP 1.0 server (RFC 2326) for H.264 streaming over RTP.
 *
 * Registered as a frame_consumer_t with encoder_pipeline — the pipeline
 * feeds H.264 AUs directly; there is no self-capture loop on this branch.
 * The encoder_pipeline attach/detach lifecycle is driven by PLAY/TEARDOWN.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the RTSP server
 *
 * Allocates the frame buffer, creates synchronization primitives, and
 * spawns the RTSP control task (TCP port CONFIG_ETH_RTSP_PORT) and the
 * RTP sender task.
 *
 * When a client sends PLAY, the server attaches to encoder_pipeline.
 * On TEARDOWN or disconnect, it detaches.
 *
 * Supports one active client at a time.
 *
 * @return ESP_OK on success
 */
esp_err_t rtsp_server_start(void);

#ifdef __cplusplus
}
#endif
