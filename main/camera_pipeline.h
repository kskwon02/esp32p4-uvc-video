/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAM_BUFFER_COUNT    2
#define ISP_NUM_PROFILES    6

typedef struct {
    int cap_fd;                             /* V4L2 capture device fd (/dev/video0) */
    uint8_t *cap_buffer[CAM_BUFFER_COUNT];  /* MMAP'd capture buffers */
    uint32_t cap_buf_size[CAM_BUFFER_COUNT];
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;                  /* Current ISP output format */
} camera_ctx_t;

/**
 * @brief Initialize the video subsystem (MIPI CSI + ISP + sensor)
 */
esp_err_t camera_init(void);

/**
 * @brief Open the camera capture device and query capabilities
 */
esp_err_t camera_open(camera_ctx_t *ctx);

/**
 * @brief Configure camera format, allocate buffers, and start streaming
 *
 * @param ctx       Camera context
 * @param width     Desired width
 * @param height    Desired height
 * @param pixfmt    V4L2 pixel format for ISP output (e.g. V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YUV420)
 */
esp_err_t camera_start(camera_ctx_t *ctx, uint32_t width, uint32_t height, uint32_t pixfmt);

/**
 * @brief Stop streaming and release buffers
 */
esp_err_t camera_stop(camera_ctx_t *ctx);

/**
 * @brief Dequeue a captured frame. Returns buffer index.
 */
esp_err_t camera_dequeue(camera_ctx_t *ctx, uint32_t *buf_index, uint32_t *bytesused);

/**
 * @brief Re-queue a buffer after processing
 */
esp_err_t camera_enqueue(camera_ctx_t *ctx, uint32_t buf_index);

/**
 * @brief Apply an ISP color profile (CCM + WB + gamma + sharpen + BF + demosaic)
 *
 * @param profile_idx  -1 = NEUTRAL (skip all overrides, driver defaults)
 *                     0..ISP_NUM_PROFILES-1 = calibrated preset
 */
void camera_apply_isp_profile(int profile_idx);

/* ---- Individual ISP runtime setters (safe to call while streaming).
 * All write via the cached ISP fd; changes take effect on next frame.
 * Pass enable=false to disable a block. Pass NaN values? No — callers
 * supply valid floats; sentinel logic lives in bulk_streamer.c. */

void camera_isp_set_wb(bool enable, float red_gain, float blue_gain);

/* 3×3 row-major matrix; coefficients typically in range -4..+4. */
void camera_isp_set_ccm(bool enable, const float ccm[9]);

/* 16-point curve. x[] is driver-fixed to {16,32,...240,255}; caller
 * supplies only the 16 y values. */
void camera_isp_set_gamma(bool enable, const uint8_t y_points[16]);

void camera_isp_set_sharpen(bool enable,
                            uint8_t h_thresh, uint8_t l_thresh,
                            float h_coeff, float m_coeff);

/* level: 2..20. Higher = more smoothing, more detail loss. */
void camera_isp_set_bf(bool enable, uint8_t level);

void camera_isp_set_demosaic(bool enable, float grad_ratio);

#ifdef __cplusplus
}
#endif
