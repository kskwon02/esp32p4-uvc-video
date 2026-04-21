/* encoder_pipeline.c — Free-running camera→H.264 encoder pipeline.
 *
 * Single pipeline task (CPU0, prio 23) continuously dequeues raw frames,
 * encodes them with the HW H.264 M2M encoder, and fans the output out to
 * every registered frame_consumer_t.
 *
 * Lifecycle:
 *   init()     — opens devices, creates task + sync primitives; task blocks.
 *   attach()   — adds consumer; first attach gives the run-semaphore, starts hw.
 *   detach()   — removes consumer; last detach stops hw, task re-blocks.
 *
 * H.264 params come from Kconfig:
 *   CONFIG_BULK_H264_BITRATE   — target bitrate (bps)
 *   CONFIG_BULK_H264_I_PERIOD  — IDR interval (frames)
 *   CONFIG_BULK_H264_MIN_QP    — min quantiser
 *   CONFIG_BULK_H264_MAX_QP    — max quantiser
 *
 * Keyframe detection: scans first 128 bytes of encoded output for
 * Annex-B start code + NAL type 5 (IDR).
 */

#include <sys/ioctl.h>
#include <errno.h>
#include "linux/videodev2.h"
#include "linux/v4l2-controls.h"
#include "encoder_pipeline.h"
#include "camera_pipeline.h"
#include "encoder_manager.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "enc_pipeline";

/*---------------------------------------------------------------------------
 * Constants
 *--------------------------------------------------------------------------*/

#define EP_MAX_CONSUMERS  4
#define EP_TASK_STACK     (8 * 1024)
#define EP_TASK_PRIO      23
#define EP_TASK_CPU       0

/*---------------------------------------------------------------------------
 * State
 *--------------------------------------------------------------------------*/

static camera_ctx_t  s_cam;
static encoder_ctx_t s_enc;

/* Consumer list — protected by s_mutex */
static frame_consumer_t  s_consumers[EP_MAX_CONSUMERS];
static bool              s_consumer_used[EP_MAX_CONSUMERS];
static int               s_consumer_count;
static SemaphoreHandle_t s_mutex;

/* Run semaphore: task blocks (take) when count==0; give on 0→1 transition */
static SemaphoreHandle_t s_run_sem;

static bool s_hw_running;  /* true when camera+encoder have been started */

/* Runtime encoder params (seeded from Kconfig, mutable via set_params). */
static uint32_t s_enc_bitrate  = CONFIG_BULK_H264_BITRATE;
static uint16_t s_enc_i_period = CONFIG_BULK_H264_I_PERIOD;
static uint8_t  s_enc_min_qp   = CONFIG_BULK_H264_MIN_QP;
static uint8_t  s_enc_max_qp   = CONFIG_BULK_H264_MAX_QP;

/* Tier B: frame-rate + ISP-native resolution via OV5647 multi-mode select.
 *
 * The OV5647 sensor driver publishes 5 register-table modes (see
 * esp_cam_sensor/sensors/ov5647/ov5647.c). The one active at any moment
 * is picked at VIDIOC_S_FMT time. Each mode has its own native fps, so
 * s_native_fps tracks whatever the active mode publishes; the frame-skip
 * accumulator uses that as its denominator.
 *
 * s_target_fps is what we emit — Bresenham accumulator drops frames
 * evenly when target < native. Updated live, no HW restart. */

static uint8_t  s_native_fps       = 50;    /* updated in hw_start from active mode */
static uint8_t  s_target_fps       = 25;
static int      s_fps_acc          = 0;

static uint8_t  s_resolution_mode  = 3;          /* 3 = 800x800 RAW8 50fps */
static uint16_t s_active_w         = 800;
static uint16_t s_active_h         = 800;

typedef struct { uint16_t w, h; uint8_t fps; const char *label; } resolution_mode_t;

/* Must stay in sync with tune_gui.py RESOLUTION_MODES and the
 * CONFIG_CAMERA_OV5647_MIPI_* flags compiled into the sensor driver. */
static const resolution_mode_t s_resolutions[] = {
    [1] = { 1920, 1080, 30, "1920x1080 RAW10 30fps" },
    [2] = { 1280,  960, 45, "1280x960 RAW10 binning 45fps" },
    [3] = {  800,  800, 50, "800x800 RAW8 50fps" },
    [4] = {  800,  640, 50, "800x640 RAW8 50fps" },
    [5] = {  800, 1280, 50, "800x1280 RAW8 50fps (portrait)" },
};
#define RESOLUTION_MODE_COUNT (sizeof(s_resolutions) / sizeof(s_resolutions[0]))

static inline void resolution_mode_to_dims(uint8_t mode, uint16_t *w, uint16_t *h)
{
    if (mode >= 1 && mode < RESOLUTION_MODE_COUNT && s_resolutions[mode].w != 0) {
        *w = s_resolutions[mode].w;
        *h = s_resolutions[mode].h;
    } else {
        *w = CAMERA_CAPTURE_WIDTH;
        *h = CAMERA_CAPTURE_HEIGHT;
    }
}

/*---------------------------------------------------------------------------
 * Keyframe detection
 *--------------------------------------------------------------------------*/

/* Scan first 128 bytes of Annex-B H.264 for NAL type 5 (IDR). */
static bool is_keyframe(const uint8_t *buf, size_t len)
{
    size_t scan = (len < 128) ? len : 128;
    for (size_t i = 0; i + 3 < scan; i++) {
        /* 4-byte start code 00 00 00 01 */
        if (buf[i] == 0x00 && buf[i+1] == 0x00 &&
            buf[i+2] == 0x00 && buf[i+3] == 0x01) {
            if (i + 4 < scan && (buf[i+4] & 0x1F) == 5) return true;
            i += 3;
            continue;
        }
        /* 3-byte start code 00 00 01 */
        if (buf[i] == 0x00 && buf[i+1] == 0x00 && buf[i+2] == 0x01) {
            if (i + 3 < scan && (buf[i+3] & 0x1F) == 5) return true;
            i += 2;
        }
    }
    return false;
}

/*---------------------------------------------------------------------------
 * Hardware start / stop (called from pipeline task context only)
 *--------------------------------------------------------------------------*/

static esp_err_t hw_start(void)
{
    /* Set H.264 params from runtime state (seeded by Kconfig, mutable) */
    s_enc.h264_bitrate  = (int)s_enc_bitrate;
    s_enc.h264_i_period = (int)s_enc_i_period;
    s_enc.h264_min_qp   = (int)s_enc_min_qp;
    s_enc.h264_max_qp   = (int)s_enc_max_qp;

    /* Refresh native fps from the resolution table so the Bresenham
     * frame-skip uses the correct denominator for this mode. */
    if (s_resolution_mode >= 1 && s_resolution_mode < RESOLUTION_MODE_COUNT &&
        s_resolutions[s_resolution_mode].fps != 0) {
        s_native_fps = s_resolutions[s_resolution_mode].fps;
    } else {
        s_native_fps = 30;
    }
    if (s_target_fps > s_native_fps) s_target_fps = s_native_fps;

    /* Ask the ISP for the target resolution via VIDIOC_S_FMT. If the
     * driver rejects the ask (e.g. a Kconfig flag wasn't enabled, or
     * the ISP can't handle a RAW8 mode), we fall back to native. */
    esp_err_t ret = camera_start(&s_cam,
                                 s_active_w,
                                 s_active_h,
                                 V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "camera_start %ux%u failed — ISP/CSI driver does not support "
                      "this resolution; falling back to native %dx%d",
                 (unsigned)s_active_w, (unsigned)s_active_h,
                 CAMERA_CAPTURE_WIDTH, CAMERA_CAPTURE_HEIGHT);
        s_active_w        = CAMERA_CAPTURE_WIDTH;
        s_active_h        = CAMERA_CAPTURE_HEIGHT;
        s_resolution_mode = 1;
        ret = camera_start(&s_cam,
                           s_active_w, s_active_h,
                           V4L2_PIX_FMT_YUV420);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "camera_start %dx%d (native fallback) also failed: %s",
                     CAMERA_CAPTURE_WIDTH, CAMERA_CAPTURE_HEIGHT, esp_err_to_name(ret));
            return ret;
        }
    }

    /* Snap s_active_w/h to what the driver actually gave us (handles the
     * cooperative case where S_FMT succeeds but returns different dims). */
    if (s_cam.width != s_active_w || s_cam.height != s_active_h) {
        ESP_LOGW(TAG, "driver negotiated %lux%lu (requested %ux%u) — encoder will match",
                 (unsigned long)s_cam.width, (unsigned long)s_cam.height,
                 (unsigned)s_active_w, (unsigned)s_active_h);
        s_active_w = (uint16_t)s_cam.width;
        s_active_h = (uint16_t)s_cam.height;
    }

    ret = encoder_start(&s_enc,
                        s_active_w,
                        s_active_h,
                        V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "encoder_start failed: %s", esp_err_to_name(ret));
        camera_stop(&s_cam);
        return ret;
    }

    /* Reset frame-skip accumulator so a new stream always emits its first frame */
    s_fps_acc = 0;

    s_hw_running = true;
    ESP_LOGI(TAG, "Pipeline started: %ux%u (crop_mode=%u) @ %u fps (native=%u) "
                  "H.264 %ubps GOP=%u QP[%u-%u]",
             (unsigned)s_active_w, (unsigned)s_active_h, (unsigned)s_resolution_mode,
             (unsigned)s_target_fps, (unsigned)s_native_fps,
             (unsigned)s_enc_bitrate, (unsigned)s_enc_i_period,
             (unsigned)s_enc_min_qp, (unsigned)s_enc_max_qp);
    return ESP_OK;
}

static void hw_stop(void)
{
    encoder_stop(&s_enc);
    camera_stop(&s_cam);
    s_hw_running = false;
    ESP_LOGI(TAG, "Pipeline stopped");
}

/*---------------------------------------------------------------------------
 * Pipeline task
 *--------------------------------------------------------------------------*/

static void pipeline_task(void *arg)
{
    ESP_LOGI(TAG, "Pipeline task ready (CPU%d prio %d)", EP_TASK_CPU, EP_TASK_PRIO);

    for (;;) {
        /* Block until at least one consumer is registered */
        xSemaphoreTake(s_run_sem, portMAX_DELAY);

        /* Start hardware */
        if (hw_start() != ESP_OK) {
            /* Back-off and retry — give semaphore so next attach retries */
            vTaskDelay(pdMS_TO_TICKS(1000));
            xSemaphoreGive(s_run_sem);
            continue;
        }

        /* Capture loop */
        while (1) {
            /* Check if we still have consumers (mutex-free volatile check
             * is safe: s_consumer_count is int, written under mutex, read
             * here for early exit only — correctness guaranteed by the
             * semaphore protocol). */
            if (s_consumer_count == 0) {
                break;
            }

            /* Dequeue a raw frame from the camera */
            uint32_t buf_idx   = 0;
            uint32_t bytesused = 0;
            int64_t  pts_us    = esp_timer_get_time();

            if (camera_dequeue(&s_cam, &buf_idx, &bytesused) != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }

            /* Bresenham frame-skip: accumulator advances by target_fps per
             * native-fps tick; emit only when it would overflow native_fps.
             * Evenly-spaced keeps vs. drops without floating point. */
            uint8_t tfps = s_target_fps;
            if (tfps == 0 || tfps > s_native_fps) tfps = s_native_fps;
            s_fps_acc += tfps;
            if (s_fps_acc < s_native_fps) {
                /* Skip this frame — just return the camera buffer and move on. */
                camera_enqueue(&s_cam, buf_idx);
                continue;
            }
            s_fps_acc -= s_native_fps;

            /* Encode the ISP output directly — camera was negotiated at
             * s_active_w/h so no software crop is needed. */
            uint8_t  *enc_buf = NULL;
            uint32_t  enc_len = 0;
            esp_err_t ret = encoder_encode(&s_enc,
                                           s_cam.cap_buffer[buf_idx],
                                           bytesused,
                                           &enc_buf,
                                           &enc_len);

            /* Return camera buffer as early as possible */
            camera_enqueue(&s_cam, buf_idx);

            if (ret != ESP_OK || enc_len == 0 || enc_buf == NULL) {
                /* Re-queue encoder capture buffer for next cycle */
                struct v4l2_buffer qbuf = {
                    .index  = 0,
                    .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                    .memory = V4L2_MEMORY_MMAP,
                };
                ioctl(s_enc.m2m_fd, VIDIOC_QBUF, &qbuf);
                continue;
            }

            bool kf = is_keyframe(enc_buf, enc_len);

            /* Fan out to all consumers (take mutex for snapshot) */
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            for (int i = 0; i < EP_MAX_CONSUMERS; i++) {
                if (s_consumer_used[i] && s_consumers[i].feed) {
                    s_consumers[i].feed(s_consumers[i].ctx,
                                        enc_buf, enc_len,
                                        kf, pts_us);
                }
            }
            xSemaphoreGive(s_mutex);

            /* Re-queue encoder capture buffer for next encode */
            struct v4l2_buffer qbuf = {
                .index  = 0,
                .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                .memory = V4L2_MEMORY_MMAP,
            };
            ioctl(s_enc.m2m_fd, VIDIOC_QBUF, &qbuf);
        }

        /* No consumers — stop hardware and wait */
        hw_stop();
    }
}

/*---------------------------------------------------------------------------
 * Public API
 *--------------------------------------------------------------------------*/

esp_err_t encoder_pipeline_init(void)
{
    memset(&s_cam, 0, sizeof(s_cam));
    memset(&s_enc, 0, sizeof(s_enc));
    memset(s_consumers, 0, sizeof(s_consumers));
    memset(s_consumer_used, 0, sizeof(s_consumer_used));
    s_consumer_count = 0;
    s_hw_running     = false;

    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    /* Binary semaphore used as a run gate — start at 0 (task blocks) */
    s_run_sem = xSemaphoreCreateBinary();
    if (!s_run_sem) {
        ESP_LOGE(TAG, "Failed to create run semaphore");
        return ESP_ERR_NO_MEM;
    }

    /* No software crop buffer — ISP produces the target resolution directly
     * via VIDIOC_S_FMT negotiation. */

    /* Open camera and encoder devices once (device nodes stay open) */
    esp_err_t ret = camera_open(&s_cam);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "camera_open failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = encoder_open(&s_enc, ENCODER_TYPE_H264);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "encoder_open (H264) failed: %s", esp_err_to_name(ret));
        return ret;
    }

    BaseType_t r = xTaskCreatePinnedToCore(
        pipeline_task,
        "enc_pipeline",
        EP_TASK_STACK,
        NULL,
        EP_TASK_PRIO,
        NULL,
        EP_TASK_CPU);

    if (r != pdPASS) {
        ESP_LOGE(TAG, "Failed to create pipeline task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Encoder pipeline initialised (camera opened, task created)");
    return ESP_OK;
}

esp_err_t encoder_pipeline_attach(const frame_consumer_t *c)
{
    if (!c || !c->feed) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    /* Find a free slot */
    int slot = -1;
    for (int i = 0; i < EP_MAX_CONSUMERS; i++) {
        if (!s_consumer_used[i]) {
            slot = i;
            break;
        }
    }

    if (slot < 0) {
        xSemaphoreGive(s_mutex);
        ESP_LOGE(TAG, "Consumer array full (max %d)", EP_MAX_CONSUMERS);
        return ESP_ERR_NO_MEM;
    }

    s_consumers[slot]      = *c;
    s_consumer_used[slot]  = true;
    int new_count          = ++s_consumer_count;

    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "Consumer attached (slot %d, total %d)", slot, new_count);

    if (new_count == 1) {
        /* First consumer: wake the pipeline task */
        xSemaphoreGive(s_run_sem);
    }

    return ESP_OK;
}

esp_err_t encoder_pipeline_detach(const frame_consumer_t *c)
{
    if (!c) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    int found = -1;
    for (int i = 0; i < EP_MAX_CONSUMERS; i++) {
        if (s_consumer_used[i] &&
            s_consumers[i].feed == c->feed &&
            s_consumers[i].ctx  == c->ctx) {
            found = i;
            break;
        }
    }

    if (found < 0) {
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "Consumer not found in list");
        return ESP_OK;
    }

    memset(&s_consumers[found], 0, sizeof(frame_consumer_t));
    s_consumer_used[found] = false;
    int new_count = --s_consumer_count;

    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "Consumer detached (slot %d, remaining %d)", found, new_count);
    /* Pipeline task detects count==0 in its capture loop and stops hw itself */

    return ESP_OK;
}

/*---------------------------------------------------------------------------
 * Runtime encoder reconfigure
 *--------------------------------------------------------------------------*/

esp_err_t encoder_pipeline_set_params(uint32_t bitrate_bps,
                                      uint16_t i_period,
                                      uint8_t min_qp,
                                      uint8_t max_qp)
{
    /* Sentinel: 0 for bitrate/i_period, 0xFF for qp → keep current */
    if (bitrate_bps != 0) s_enc_bitrate  = bitrate_bps;
    if (i_period    != 0) s_enc_i_period = i_period;
    if (min_qp    != 0xFF) s_enc_min_qp  = min_qp;
    if (max_qp    != 0xFF) s_enc_max_qp  = max_qp;

    /* HW encoder (esp_h264_enc_hw_new) rejects min_qp > max_qp with
     * "Invalid h264 QP parameter" → STREAMON fails on every subsequent
     * Stop→Start. Also clamp to the H.264 valid range [1..51]. */
    if (s_enc_min_qp < 1)  s_enc_min_qp = 1;
    if (s_enc_max_qp > 51) s_enc_max_qp = 51;
    if (s_enc_min_qp > s_enc_max_qp) {
        ESP_LOGW(TAG, "QP invalid (min=%u > max=%u); swapping to keep encoder happy",
                 (unsigned)s_enc_min_qp, (unsigned)s_enc_max_qp);
        uint8_t t = s_enc_min_qp;
        s_enc_min_qp = s_enc_max_qp;
        s_enc_max_qp = t;
    }

    ESP_LOGI(TAG, "set_params: bitrate=%u gop=%u qp[%u-%u]%s",
             (unsigned)s_enc_bitrate, (unsigned)s_enc_i_period,
             (unsigned)s_enc_min_qp,  (unsigned)s_enc_max_qp,
             s_hw_running ? " (live)" : " (pending — not streaming)");

    if (!s_hw_running) {
        return ESP_OK;   /* will take effect at next hw_start() */
    }

    /* Try mild live reconfigure via VIDIOC_S_EXT_CTRLS. Many V4L2 M2M
     * drivers accept these mid-stream; ESP_H264 status unknown but rejection
     * is benign — we log and signal NOT_SUPPORTED so the caller can decide
     * whether to bounce (detach+attach forces a clean hw cycle). */
    struct v4l2_ext_control ctrls_arr[] = {
        { .id = V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, .value = (int)s_enc_i_period },
        { .id = V4L2_CID_MPEG_VIDEO_BITRATE,       .value = (int)s_enc_bitrate },
        { .id = V4L2_CID_MPEG_VIDEO_H264_MIN_QP,   .value = (int)s_enc_min_qp },
        { .id = V4L2_CID_MPEG_VIDEO_H264_MAX_QP,   .value = (int)s_enc_max_qp },
    };
    struct v4l2_ext_controls ext = {
        .ctrl_class = V4L2_CID_CODEC_CLASS,
        .count      = sizeof(ctrls_arr) / sizeof(ctrls_arr[0]),
        .controls   = ctrls_arr,
    };

    if (ioctl(s_enc.m2m_fd, VIDIOC_S_EXT_CTRLS, &ext) == 0) {
        ESP_LOGI(TAG, "live encoder reconfigure OK");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "live VIDIOC_S_EXT_CTRLS rejected (errno=%d); "
                  "params stored — detach+attach required to apply cleanly", errno);
    return ESP_ERR_NOT_SUPPORTED;
}

void encoder_pipeline_get_params(uint32_t *bitrate_bps,
                                 uint16_t *i_period,
                                 uint8_t *min_qp,
                                 uint8_t *max_qp)
{
    if (bitrate_bps) *bitrate_bps = s_enc_bitrate;
    if (i_period)    *i_period    = s_enc_i_period;
    if (min_qp)      *min_qp      = s_enc_min_qp;
    if (max_qp)      *max_qp      = s_enc_max_qp;
}

esp_err_t encoder_pipeline_force_idr(void)
{
    if (!s_hw_running) {
        /* No encoder instance to poke yet — next hw_start() produces an IDR
         * naturally as its first output, so nothing to do. */
        return ESP_OK;
    }
    struct v4l2_control ctrl = {
        .id    = V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
        .value = 1,
    };
    if (ioctl(s_enc.m2m_fd, VIDIOC_S_CTRL, &ctrl) != 0) {
        ESP_LOGW(TAG, "force IDR failed: errno=%d (driver may not support it)", errno);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "force IDR requested — next AU will be SPS+PPS+IDR");
    return ESP_OK;
}

esp_err_t encoder_pipeline_set_fps(uint8_t target_fps)
{
    if (target_fps < 1)        target_fps = 1;
    if (target_fps > s_native_fps) target_fps = s_native_fps;
    s_target_fps = target_fps;
    /* Reset the accumulator so the new rate takes effect from a clean edge. */
    s_fps_acc = 0;
    ESP_LOGI(TAG, "target fps = %u (native=%u, live)", target_fps, s_native_fps);
    return ESP_OK;
}

esp_err_t encoder_pipeline_set_crop(uint8_t crop_mode)
{
    if (crop_mode < 1 || crop_mode > 4) {
        ESP_LOGW(TAG, "invalid crop_mode=%u (valid 1..4)", crop_mode);
        return ESP_ERR_INVALID_ARG;
    }
    if (crop_mode == s_resolution_mode) {
        ESP_LOGI(TAG, "resolution_mode already %u — no change", crop_mode);
        return ESP_OK;
    }

    s_resolution_mode = crop_mode;
    resolution_mode_to_dims(crop_mode, &s_active_w, &s_active_h);
    ESP_LOGI(TAG, "crop_mode set to %u (%ux%u); pipeline bounce required",
             crop_mode, s_active_w, s_active_h);

    /* Encoder format (VIDIOC_S_FMT) is fixed at encoder_start() — changing
     * the dimensions requires a full hw_stop()+hw_start() cycle. Signal to
     * the caller (bulk_streamer) that it should bounce the pipeline. */
    if (s_hw_running) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

void encoder_pipeline_get_resolution(uint16_t *width, uint16_t *height)
{
    if (width)  *width  = s_active_w;
    if (height) *height = s_active_h;
}
