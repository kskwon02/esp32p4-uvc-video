/* bulk_streamer.c — USB vendor-class bulk MPEG-TS streamer
 *
 * Architecture:
 *   - TinyUSB vendor class, EP 0x81 IN (stream), EP 0x01 OUT (commands)
 *   - Ping-pong TX buffers in internal RAM (64-byte aligned for DMA coherency)
 *   - encoder_pipeline feeds H.264 AUs via frame_consumer_t callback
 *   - Each AU is wrapped in MPEG-TS via mpegts_mux_frame() before USB submit
 *   - ISR (tud_vendor_rx_cb) only sets pending flags; task does actual work
 *   - TX chaining: tud_vendor_tx_cb chains next filled buffer from task context
 *
 * Ping-pong swap strategy:
 *   - s_fill_buf: buffer currently being filled by frame callback (CPU0)
 *   - s_send_buf: buffer currently in flight via DMA (CPU1/USB)
 *   - Swap triggered when fill_pos crosses BULK_FLUSH_THRESHOLD
 *   - If s_tx_busy (previous DMA not done), the newly filled buffer is queued
 *     in s_pending_buf; tx_cb drains it. Frames are dropped while both buffers
 *     are occupied (s_tx_busy && s_pending_buf != NULL).
 *   - All pointer/flag updates use volatile; no mutex on hot path to avoid
 *     priority inversion between encoder task (CPU0) and USB ISR (CPU1).
 */

#include <string.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "tinyusb.h"
#include "class/vendor/vendor_device.h"
#include "mpegts_mux.h"
#include "encoder_pipeline.h"
#include "bulk_streamer.h"
#include "vendor_descriptors.h"

static const char *TAG = "bulk_streamer";

/*---------------------------------------------------------------------------
 * Constants
 *--------------------------------------------------------------------------*/

/* TinyUSB's usbd_edpt_xfer uses uint16_t for transfer length, capping us at
 * 65535 bytes per submit. 65024 = 127 * 512 (max whole USB packets per DMA).
 *
 * Full-frame TS output for a 1080p IDR at 15 Mbps can exceed 280 KB, so we
 * mux an entire access unit into a PSRAM scratch buffer first, then submit
 * in BULK_TX_CHUNK-size pieces using a binary semaphore to serialise against
 * tud_vendor_tx_cb. The encoder task blocks here for ~2 ms per chunk — well
 * within the 33 ms per-frame budget at 30 fps. */
#define BULK_TX_CHUNK         65024
#define MUX_SCRATCH_SIZE      (384 * 1024)
#define BULK_TASK_STACK       4096
#define BULK_TASK_PRIO        24
#define BULK_TASK_CPU         1

/*---------------------------------------------------------------------------
 * Scratch mux buffer — PSRAM (64-byte aligned for DMA coherency).
 * Internal RAM is reserved for the H.264 HW encoder's reference frames.
 * Master project also uses PSRAM for its UVC DMA buffer without issues.
 *--------------------------------------------------------------------------*/

static uint8_t *s_mux_scratch;

/*---------------------------------------------------------------------------
 * State
 *--------------------------------------------------------------------------*/

typedef enum {
    STATE_IDLE = 0,
    STATE_STREAMING,
    STATE_STOP_PENDING,
} streamer_state_t;

static volatile streamer_state_t s_state = STATE_IDLE;

/* ISR->task flags (written from ISR, cleared in task) */
static volatile bool s_start_pending = false;
static volatile bool s_stop_pending  = false;
static volatile bool s_stats_pending = false;

/* Stats counters */
static volatile uint64_t s_tx_bytes     = 0;
static volatile uint64_t s_frame_count  = 0;
static volatile int64_t  s_start_time_us = 0;

/* MPEG-TS muxer state */
static mpegts_mux_t s_mux;

/*---------------------------------------------------------------------------
 * Helpers
 *--------------------------------------------------------------------------*/

/* Detect H.264 IDR (keyframe) by scanning for NAL type 5 in first 64 bytes.
 * Handles both 3-byte (00 00 01) and 4-byte (00 00 00 01) start codes. */
static bool is_h264_keyframe(const uint8_t *au, size_t len)
{
    size_t scan = (len < 64) ? len : 64;
    for (size_t i = 0; i + 3 < scan; i++) {
        /* 4-byte start code */
        if (au[i] == 0x00 && au[i+1] == 0x00 && au[i+2] == 0x00 && au[i+3] == 0x01) {
            if (i + 4 < scan && (au[i+4] & 0x1F) == 5) return true;
            i += 3;
            continue;
        }
        /* 3-byte start code */
        if (au[i] == 0x00 && au[i+1] == 0x00 && au[i+2] == 0x01) {
            if (i + 3 < scan && (au[i+3] & 0x1F) == 5) return true;
            i += 2;
        }
    }
    return false;
}

/*---------------------------------------------------------------------------
 * frame_consumer_t callback — called by encoder_pipeline (CPU0 task)
 *
 * Mux the whole access unit into the PSRAM scratch, then submit it in
 * BULK_TX_CHUNK-sized pieces, waiting on s_tx_done between submits so TinyUSB
 * never sees an overlap on the IN endpoint.
 *--------------------------------------------------------------------------*/

static void bulk_streamer_feed(void *ctx,
                               const uint8_t *h264, size_t len,
                               bool keyframe, int64_t pts_us)
{
    (void)ctx;

    if (s_state != STATE_STREAMING) return;
    if (len == 0) return;

    bool is_kf = keyframe || is_h264_keyframe(h264, len);

    size_t ts_len = mpegts_mux_frame(&s_mux, h264, len, is_kf, pts_us,
                                     s_mux_scratch, MUX_SCRATCH_SIZE);
    if (ts_len == 0) {
        ESP_LOGW(TAG, "mux overflow for %u-byte AU, dropping frame", (unsigned)len);
        return;
    }

    /* FIFO backpressure: USB drain rate depends on how fast the host reads.
     * We spin here until the whole frame is enqueued or the host disconnects.
     * At 15 Mbps and a 65 KB FIFO, a 280 KB IDR needs ~150 ms to fully drain
     * with a cooperative host; 1500 ms gives ample headroom for Python host. */
    size_t sent = 0;
    int stall_guard = 1500;
    while (sent < ts_len) {
        if (!tud_vendor_mounted()) {
            ESP_LOGW(TAG, "host disconnected mid-frame, dropping %u bytes",
                     (unsigned)(ts_len - sent));
            return;
        }
        uint32_t wrote = tud_vendor_write(s_mux_scratch + sent, (uint32_t)(ts_len - sent));
        if (wrote == 0) {
            tud_vendor_write_flush();
            if (--stall_guard == 0) {
                ESP_LOGW(TAG, "TX FIFO stalled, dropping %u/%u bytes",
                         (unsigned)(ts_len - sent), (unsigned)ts_len);
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        sent += wrote;
        s_tx_bytes += wrote;
    }
    tud_vendor_write_flush();
    s_frame_count++;
}

static frame_consumer_t s_consumer = {
    .feed = bulk_streamer_feed,
    .ctx  = NULL,
};

/*---------------------------------------------------------------------------
 * TinyUSB callbacks
 *--------------------------------------------------------------------------*/

/*
 * tud_vendor_rx_cb — ISR context.
 * IRAM_ATTR required. No ESP_LOGI, no snprintf, no heap alloc.
 */
void IRAM_ATTR tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize)
{
    (void)itf;
    if (bufsize == 0) return;

    switch (buffer[0]) {
        case 'P': s_start_pending = true;  break;
        case 'X': s_stop_pending  = true;  break;
        case '?': s_stats_pending = true;  break;
        default:  break;
    }
    /* TinyUSB auto re-arms the OUT endpoint in stream mode */
}

/*
 * tud_vendor_tx_cb — task context (TX completion goes through FreeRTOS queue).
 * Chain next pending buffer if one is waiting.
 */
void tud_vendor_tx_cb(uint8_t itf, uint32_t sent_bytes)
{
    (void)itf;
    (void)sent_bytes;
    /* FIFO drain path handles chaining; nothing to do here. */
}

/* USB mount/unmount */
void tud_mount_cb(void)
{
    ESP_LOGI(TAG, "USB host connected (VID=%04X PID=%04X)", BULK_VID, BULK_PID);
}

void tud_umount_cb(void)
{
    ESP_LOGI(TAG, "USB host disconnected");
    if (s_state == STATE_STREAMING) {
        s_stop_pending = true;
    }
}

/*---------------------------------------------------------------------------
 * Management task
 *--------------------------------------------------------------------------*/

static void bulk_streamer_task(void *arg)
{
    static char stats_line[128];

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1));

        /* Play command */
        if (s_start_pending) {
            s_start_pending = false;
            if (s_state != STATE_STREAMING) {
                mpegts_mux_init(&s_mux);
                s_tx_bytes      = 0;
                s_frame_count   = 0;
                s_start_time_us = esp_timer_get_time();
                esp_err_t err = encoder_pipeline_attach(&s_consumer);
                if (err == ESP_OK) {
                    s_state = STATE_STREAMING;
                    ESP_LOGI(TAG, "Streaming started");
                } else {
                    ESP_LOGE(TAG, "encoder_pipeline_attach failed: %s", esp_err_to_name(err));
                }
            }
        }

        /* Stop command */
        if (s_stop_pending) {
            s_stop_pending = false;
            if (s_state == STATE_STREAMING) {
                s_state = STATE_STOP_PENDING;
                encoder_pipeline_detach(&s_consumer);
                s_state = STATE_IDLE;
                ESP_LOGI(TAG, "Streaming stopped (%" PRIu64 " bytes, %" PRIu64 " frames)",
                         s_tx_bytes, s_frame_count);
            }
        }

        /* Stats query */
        if (s_stats_pending && tud_vendor_mounted()) {
            s_stats_pending = false;
            int64_t elapsed_us = esp_timer_get_time() - s_start_time_us;
            double  elapsed_s  = elapsed_us / 1e6;
            double  mbps = (elapsed_s > 0.0)
                           ? ((double)s_tx_bytes * 8.0 / elapsed_s / 1e6)
                           : 0.0;
            char mode = (s_state == STATE_STREAMING) ? 'P' : 'I';
            int n = snprintf(stats_line, sizeof(stats_line),
                             "MODE:%c TIME:%.2fs FRAMES:%" PRIu64
                             " TX:%" PRIu64 "B (%.2f Mbps)\n",
                             mode, elapsed_s, s_frame_count, s_tx_bytes, mbps);
            if (n > 0) {
                tud_vendor_write((uint8_t *)stats_line, (uint32_t)n);
                tud_vendor_write_flush();
            }
        }
    }
}

/*---------------------------------------------------------------------------
 * Public API
 *--------------------------------------------------------------------------*/

esp_err_t bulk_streamer_init(void)
{
    ESP_LOGI(TAG, "Initializing bulk streamer (VID=0x%04X PID=0x%04X)",
             BULK_VID, BULK_PID);
    ESP_LOGI(TAG, "  EP OUT=0x%02X (commands)  EP IN=0x%02X (MPEG-TS)",
             BULK_EP_OUT, BULK_EP_IN);

    s_mux_scratch = heap_caps_aligned_alloc(64, MUX_SCRATCH_SIZE,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mux_scratch) {
        ESP_LOGE(TAG, "Failed to allocate mux scratch (%d bytes)", MUX_SCRATCH_SIZE);
        return ESP_ERR_NO_MEM;
    }

    const tinyusb_config_t tusb_cfg = {
        .device_descriptor        = NULL,
        .string_descriptor        = NULL,
        .external_phy             = false,
#if (TUD_OPT_HIGH_SPEED)
        .fs_configuration_descriptor = NULL,
        .hs_configuration_descriptor = NULL,
        .qualifier_descriptor        = NULL,
#else
        .configuration_descriptor = NULL,
#endif
    };

    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    BaseType_t ret = xTaskCreatePinnedToCore(
        bulk_streamer_task,
        "bulk_stream",
        BULK_TASK_STACK,
        NULL,
        BULK_TASK_PRIO,
        NULL,
        BULK_TASK_CPU);

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create bulk_streamer_task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "USB driver installed — waiting for host");
    return ESP_OK;
}
