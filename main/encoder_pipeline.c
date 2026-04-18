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
#define EP_TASK_STACK     (6 * 1024)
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

    esp_err_t ret = camera_start(&s_cam,
                                 CAMERA_CAPTURE_WIDTH,
                                 CAMERA_CAPTURE_HEIGHT,
                                 V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "camera_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = encoder_start(&s_enc,
                        CAMERA_CAPTURE_WIDTH,
                        CAMERA_CAPTURE_HEIGHT,
                        V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "encoder_start failed: %s", esp_err_to_name(ret));
        camera_stop(&s_cam);
        return ret;
    }

    s_hw_running = true;
    ESP_LOGI(TAG, "Pipeline started: %dx%d H.264 %ubps GOP=%u QP[%u-%u]",
             CAMERA_CAPTURE_WIDTH, CAMERA_CAPTURE_HEIGHT,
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

            /* Encode the raw frame to H.264 */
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
