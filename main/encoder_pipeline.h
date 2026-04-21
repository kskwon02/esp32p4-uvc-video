/* encoder_pipeline.h — Free-running camera→H.264 encoder task with
 * consumer fan-out via frame_consumer_t callbacks.
 *
 * Architecture:
 *   encoder_pipeline_init()   — opens camera_ctx_t + encoder_ctx_t (H.264).
 *   encoder_pipeline_attach() — adds a consumer; first attach starts camera+encoder.
 *   encoder_pipeline_detach() — removes a consumer; last detach stops camera+encoder.
 *
 * The pipeline task runs on CPU0 at priority 23 and calls each registered
 * consumer's feed() with every encoded H.264 Annex-B access unit.
 *
 * Camera always captures 1920x1080 YUV420 — no crop path needed on this branch.
 */

#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Sensor native resolution (replaces uvc_frame_config.h for this branch) */
#define CAMERA_CAPTURE_WIDTH   1920
#define CAMERA_CAPTURE_HEIGHT  1080

/* Callback invoked by the pipeline task for every encoded H.264 access unit.
 *   ctx       — opaque pointer supplied at attach time
 *   h264      — Annex-B H.264 bytes (valid only for duration of this call)
 *   len       — byte count
 *   keyframe  — true if AU starts with an IDR NAL (type 5)
 *   pts_us    — esp_timer_get_time() value captured at camera dequeue
 */
typedef void (*frame_consumer_feed_fn)(void *ctx,
                                       const uint8_t *h264, size_t len,
                                       bool keyframe, int64_t pts_us);

typedef struct frame_consumer {
    frame_consumer_feed_fn feed;
    void *ctx;
} frame_consumer_t;

/* One-time init: opens camera device and H.264 encoder, creates the pipeline
 * task.  The task blocks on a semaphore until the first consumer attaches.
 * Call once from app_main before any attach(). */
esp_err_t encoder_pipeline_init(void);

/* Register a consumer.
 * First attach (refcount 0→1) starts the camera + encoder.
 * Subsequent attaches add to the fan-out list without restarting hardware.
 * Returns ESP_ERR_NO_MEM if the consumer array is full (max 4 consumers). */
esp_err_t encoder_pipeline_attach(const frame_consumer_t *c);

/* Unregister a consumer.
 * Last detach (refcount 1→0) stops camera + encoder and the pipeline task
 * blocks again until the next attach().
 * No-op if the consumer was not found. */
esp_err_t encoder_pipeline_detach(const frame_consumer_t *c);

/* Runtime-reconfigure the H.264 encoder parameters.
 *
 * Any sentinel value (0 for bitrate/i_period, 0xFF for qp) means "keep
 * current". Remembered values are used for every subsequent hw start.
 *
 * If the pipeline is currently running, tries a mild live update via
 * VIDIOC_S_EXT_CTRLS (bitrate / GOP / QP adjustable on many V4L2 M2M
 * drivers mid-stream). On rejection, returns ESP_ERR_NOT_SUPPORTED and
 * the caller should decide whether to bounce the pipeline (detach+attach)
 * to force a clean reconfigure.
 *
 * If not running, just stores the values for the next hw_start(). */
esp_err_t encoder_pipeline_set_params(uint32_t bitrate_bps,
                                      uint16_t i_period,
                                      uint8_t min_qp,
                                      uint8_t max_qp);

/* Current effective encoder params (for stats/UI feedback). */
void encoder_pipeline_get_params(uint32_t *bitrate_bps,
                                 uint16_t *i_period,
                                 uint8_t *min_qp,
                                 uint8_t *max_qp);

/* Request the next encoded AU to be an IDR (keyframe) via
 * V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME. Used on 'P' so new consumers
 * can start decoding immediately instead of waiting up to one full
 * GOP for the next natural IDR.
 *
 * Returns ESP_OK if requested (or if HW isn't running — no-op).
 * Returns ESP_FAIL if the ioctl failed. */
esp_err_t encoder_pipeline_force_idr(void);

/* Set the target frame rate. Valid range 1..30 fps; anything higher is
 * clamped to 30 (the sensor native). Uses a Bresenham-style accumulator
 * in the pipeline task to evenly distribute dropped frames.
 *
 * No HW restart — applies on the next capture loop iteration. */
esp_err_t encoder_pipeline_set_fps(uint8_t target_fps);

/* Set the output resolution via center-crop from the native 1920x1080
 * sensor output. Valid crop_mode:
 *   1 = 1920x1080 (native, no crop)
 *   2 = 1280x720
 *   3 = 960x540
 *   4 = 640x480
 *
 * When the pipeline is running, returns ESP_ERR_NOT_SUPPORTED and the
 * caller MUST bounce (detach+attach) because the H.264 encoder format
 * is negotiated only at VIDIOC_S_FMT time. When not running, updates
 * the active dimensions for the next hw_start() and returns ESP_OK. */
esp_err_t encoder_pipeline_set_crop(uint8_t crop_mode);

/* Current active encoding dimensions (for stats/UI feedback). */
void encoder_pipeline_get_resolution(uint16_t *width, uint16_t *height);
