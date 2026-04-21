/* bulk_streamer.c — USB vendor-class bulk MPEG-TS streamer
 *
 * Architecture (ring-decoupled producer / consumer):
 *
 *   encoder_pipeline (CPU0 prio 23)           usb_drain_task (CPU1 prio 22)
 *   ─────────────────────────────             ─────────────────────────────
 *   bulk_streamer_feed()                      loop:
 *     mux AU → s_mux_scratch (PSRAM)            ring_pop_contiguous()
 *     ring_push(scratch, ts_len)                tud_vendor_write() + flush()
 *     (drops whole frame if ring full)          vTaskDelay on FIFO backpressure
 *
 * The encoder NEVER blocks on USB. Backpressure only happens when the ring
 * (RING_SIZE = 4 MB PSRAM) fills; then whole frames are dropped with a
 * rate-limited log. The drain task saturates the tud_vendor_write() FIFO
 * from internal RAM, independent of encoder cadence.
 *
 * Ring is a power-of-two byte buffer, single-producer single-consumer,
 * lock-free via volatile head/tail. head advances in feed(); tail advances
 * in drain(). (head - tail) mod RING_SIZE = bytes used.
 *
 * ISR:  tud_vendor_rx_cb sets pending flags; management task does the work.
 * ISR:  tud_vendor_tx_cb is a no-op (FIFO drain path handles chaining).
 */

#include <string.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tinyusb.h"
#include "class/vendor/vendor_device.h"
#include "mpegts_mux.h"
#include "encoder_pipeline.h"
#include "camera_pipeline.h"
#include "bulk_streamer.h"
#include "vendor_descriptors.h"

static const char *TAG = "bulk_streamer";

/*---------------------------------------------------------------------------
 * Constants
 *--------------------------------------------------------------------------*/

/* 4 MB ring (power of two). At 15 Mbps = ~2 MB/s, this buffers ~2 s of
 * video if USB stalls briefly. IDR frames (~280 KB) cost ~7% of capacity. */
#define RING_SIZE             (4u * 1024u * 1024u)
#define RING_MASK             (RING_SIZE - 1u)

/* Per-drain TX chunk cap. TinyUSB's tu_fifo_write_n copies up to this many
 * bytes into the TX FIFO in one call; larger chunks amortise the call
 * overhead but can't exceed CFG_TUD_VENDOR_TX_BUFSIZE. */
#define DRAIN_CHUNK_MAX       65024u

/* Full 1080p IDR worst case is ~280 KB AU → ~286 KB TS; 384 KB covers it. */
#define MUX_SCRATCH_SIZE      (384u * 1024u)

#define MGMT_TASK_STACK       4096
#define MGMT_TASK_PRIO        24
#define MGMT_TASK_CPU         1

#define DRAIN_TASK_STACK      4096
#define DRAIN_TASK_PRIO       22   /* lower than USB task (24), higher than idle */
#define DRAIN_TASK_CPU        1

/*---------------------------------------------------------------------------
 * Scratch + ring buffers — PSRAM (64-byte aligned for DMA coherency).
 *--------------------------------------------------------------------------*/

static uint8_t *s_mux_scratch;
static uint8_t *s_ring;
static volatile size_t s_ring_head = 0;   /* producer writes here */
static volatile size_t s_ring_tail = 0;   /* consumer reads from here */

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
static volatile bool s_cfg_pending   = false;
static bulk_config_t s_pending_cfg;     /* staged under s_cfg_pending */

/* Stats counters */
static volatile uint64_t s_tx_bytes      = 0;
static volatile uint64_t s_frame_count   = 0;
static volatile uint64_t s_drop_bytes    = 0;
static volatile uint64_t s_drop_frames   = 0;
static volatile int64_t  s_start_time_us = 0;

/* MPEG-TS muxer state */
static mpegts_mux_t s_mux;

/*---------------------------------------------------------------------------
 * Ring buffer (SPSC, lock-free via volatile head/tail, power-of-two size)
 *--------------------------------------------------------------------------*/

static inline size_t ring_used(size_t head, size_t tail)
{
    return (head - tail) & RING_MASK;
}

static inline size_t ring_free(size_t head, size_t tail)
{
    /* Leave one byte unused so head == tail unambiguously means empty. */
    return (RING_SIZE - 1u) - ring_used(head, tail);
}

static bool ring_push(const uint8_t *data, size_t len)
{
    size_t head = s_ring_head;
    size_t tail = s_ring_tail;
    if (ring_free(head, tail) < len) return false;

    size_t first = RING_SIZE - head;
    if (first > len) first = len;
    memcpy(s_ring + head, data, first);
    if (first < len) {
        memcpy(s_ring, data + first, len - first);
    }
    s_ring_head = (head + len) & RING_MASK;
    return true;
}

/* Returns pointer to a contiguous readable region (no wrap) and its length,
 * capped at `max_len`. 0 = empty. */
static size_t ring_pop_contiguous(const uint8_t **out_ptr, size_t max_len)
{
    size_t head = s_ring_head;
    size_t tail = s_ring_tail;
    if (head == tail) { *out_ptr = NULL; return 0; }

    size_t used = ring_used(head, tail);
    size_t end  = RING_SIZE - tail;
    size_t n = used;
    if (n > end)     n = end;
    if (n > max_len) n = max_len;
    *out_ptr = s_ring + tail;
    return n;
}

static inline void ring_advance(size_t n)
{
    s_ring_tail = (s_ring_tail + n) & RING_MASK;
}

static inline void ring_reset(void)
{
    s_ring_head = 0;
    s_ring_tail = 0;
}

/*---------------------------------------------------------------------------
 * Helpers
 *--------------------------------------------------------------------------*/

/* Detect H.264 IDR (NAL type 5) in first 64 bytes of AU. */
static bool is_h264_keyframe(const uint8_t *au, size_t len)
{
    size_t scan = (len < 64) ? len : 64;
    for (size_t i = 0; i + 3 < scan; i++) {
        if (au[i] == 0x00 && au[i+1] == 0x00 && au[i+2] == 0x00 && au[i+3] == 0x01) {
            if (i + 4 < scan && (au[i+4] & 0x1F) == 5) return true;
            i += 3;
            continue;
        }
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
 * Mux the whole AU into PSRAM scratch, then push into the ring. Never
 * blocks on USB — if the ring is full, this frame is dropped and the
 * drop counter bumped. The drain task handles USB submission separately.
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
        ESP_LOGW(TAG, "mux overflow for %u-byte AU", (unsigned)len);
        s_drop_frames++;
        return;
    }

    if (!ring_push(s_mux_scratch, ts_len)) {
        /* Ring full — drop, rate-limited log. */
        s_drop_frames++;
        s_drop_bytes += ts_len;
        static int64_t last_log_us = 0;
        int64_t now = esp_timer_get_time();
        if (now - last_log_us > 1000000) {   /* 1 Hz */
            ESP_LOGW(TAG, "ring full: dropped %" PRIu64 " frames / %" PRIu64 " B so far",
                     s_drop_frames, s_drop_bytes);
            last_log_us = now;
        }
        return;
    }
    s_frame_count++;
}

static frame_consumer_t s_consumer = {
    .feed = bulk_streamer_feed,
    .ctx  = NULL,
};

/*---------------------------------------------------------------------------
 * USB drain task — CPU1 prio 22
 *
 * Continuously pulls bytes from the ring and feeds them to TinyUSB via
 * tud_vendor_write() + flush(). Yields briefly when the FIFO is full.
 * Lives alongside the TinyUSB task (prio 24) so the USB stack always
 * runs when there is work to do.
 *--------------------------------------------------------------------------*/

static void usb_drain_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (s_state != STATE_STREAMING || !tud_vendor_mounted()) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        const uint8_t *p;
        size_t n = ring_pop_contiguous(&p, DRAIN_CHUNK_MAX);
        if (n == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        uint32_t wrote = tud_vendor_write((uint8_t *)p, (uint32_t)n);
        if (wrote > 0) {
            ring_advance(wrote);
            s_tx_bytes += wrote;
            /* Flush opportunistically to let the USB task kick DMA. */
            tud_vendor_write_flush();
        } else {
            /* FIFO full — let the USB task drain, then retry. */
            tud_vendor_write_flush();
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

/*---------------------------------------------------------------------------
 * TinyUSB callbacks
 *--------------------------------------------------------------------------*/

void IRAM_ATTR tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize)
{
    (void)itf;
    if (bufsize == 0) return;

    switch (buffer[0]) {
        case 'P': s_start_pending = true;  break;
        case 'X': s_stop_pending  = true;  break;
        case '?': s_stats_pending = true;  break;
        case 'C':
            /* Config packet: 1 byte 'C' + sizeof(bulk_config_t) bytes.
             * Stage into s_pending_cfg; mgmt task applies in task context. */
            if (bufsize >= 1 + sizeof(bulk_config_t) && !s_cfg_pending) {
                memcpy(&s_pending_cfg, buffer + 1, sizeof(bulk_config_t));
                s_cfg_pending = true;
            }
            break;
        default:  break;
    }
}

void tud_vendor_tx_cb(uint8_t itf, uint32_t sent_bytes)
{
    (void)itf;
    (void)sent_bytes;
    /* FIFO drain path handles chaining. */
}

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
 * Config application — task-context only. Reads s_pending_cfg (staged by
 * the ISR rx_cb) and dispatches to the appropriate reconfigure path.
 *
 * Fallback strategy when a live encoder update is rejected:
 *   detach the streaming consumer → pipeline stops hw → re-attach → pipeline
 *   restarts hw with the stored params. The TS stream pauses ~100 ms and
 *   emits fresh SPS/PPS on the first IDR; decoders resync cleanly.
 *--------------------------------------------------------------------------*/

static void apply_bulk_config(const bulk_config_t *cfg)
{
    /* ---- encoder knobs: try live, fall back to bounce ---- */
    bool enc_change = (cfg->bitrate_bps != 0) || (cfg->i_period != 0) ||
                      (cfg->min_qp != 0xFF)   || (cfg->max_qp != 0xFF);

    if (enc_change) {
        esp_err_t r = encoder_pipeline_set_params(
            cfg->bitrate_bps, cfg->i_period, cfg->min_qp, cfg->max_qp);
        if (r == ESP_ERR_NOT_SUPPORTED && s_state == STATE_STREAMING) {
            ESP_LOGI(TAG, "bouncing pipeline to apply encoder params");
            encoder_pipeline_detach(&s_consumer);
            vTaskDelay(pdMS_TO_TICKS(50));
            encoder_pipeline_attach(&s_consumer);
        }
    }

    /* ---- ISP profile preset (applies all six blocks at once) ---- */
    if (cfg->isp_profile != -128) {
        camera_apply_isp_profile(cfg->isp_profile);
    }

    /* ---- ISP individual knobs — override AFTER preset if specified ---- */

    if (cfg->wb_enable != 0xFF) {
        /* 0 for gain → keep current preset value (a zero gain is invalid anyway) */
        float r = (cfg->wb_red_gain_x1000  != 0) ? cfg->wb_red_gain_x1000  / 1000.0f : 1.0f;
        float b = (cfg->wb_blue_gain_x1000 != 0) ? cfg->wb_blue_gain_x1000 / 1000.0f : 1.0f;
        camera_isp_set_wb(cfg->wb_enable != 0, r, b);
    }

    if (cfg->ccm_enable != 0xFF) {
        float ccm9[9] = {0};
        bool all_zero = true;
        for (int i = 0; i < 9; i++) {
            ccm9[i] = cfg->ccm_x1000[i] / 1000.0f;
            if (cfg->ccm_x1000[i] != 0) all_zero = false;
        }
        /* All zeros → identity so the caller can disable via enable=0 without
         * sending a real matrix */
        if (all_zero) {
            ccm9[0] = ccm9[4] = ccm9[8] = 1.0f;
        }
        camera_isp_set_ccm(cfg->ccm_enable != 0, ccm9);
    }

    if (cfg->gamma_enable != 0xFF) {
        bool all_zero = true;
        for (int i = 0; i < 16; i++) if (cfg->gamma_y[i] != 0) { all_zero = false; break; }
        if (!all_zero) {
            camera_isp_set_gamma(cfg->gamma_enable != 0, cfg->gamma_y);
        } else {
            /* enable flag changed but no y curve provided — use a linear
             * fallback so the driver has valid points to work with */
            static const uint8_t linear_y[16] = {
                16,32,48,64,80,96,112,128,144,160,176,192,208,224,240,255
            };
            camera_isp_set_gamma(cfg->gamma_enable != 0, linear_y);
        }
    }

    if (cfg->sharpen_enable != 0xFF) {
        uint8_t ht = (cfg->sharpen_h_thresh != 0xFF) ? cfg->sharpen_h_thresh : 40;
        uint8_t lt = (cfg->sharpen_l_thresh != 0xFF) ? cfg->sharpen_l_thresh : 10;
        float hc = (cfg->sharpen_h_coeff_x100 != 0) ? cfg->sharpen_h_coeff_x100 / 100.0f : 1.5f;
        float mc = (cfg->sharpen_m_coeff_x100 != 0) ? cfg->sharpen_m_coeff_x100 / 100.0f : 0.5f;
        camera_isp_set_sharpen(cfg->sharpen_enable != 0, ht, lt, hc, mc);
    }

    if (cfg->bf_enable != 0xFF) {
        uint8_t lvl = (cfg->bf_level != 0xFF) ? cfg->bf_level : 8;
        camera_isp_set_bf(cfg->bf_enable != 0, lvl);
    }

    if (cfg->demosaic_enable != 0xFF) {
        float gr = (cfg->demosaic_grad_ratio_x100 != 0) ? cfg->demosaic_grad_ratio_x100 / 100.0f : 1.0f;
        camera_isp_set_demosaic(cfg->demosaic_enable != 0, gr);
    }

    /* ---- Tier B: FPS + crop resolution ---- */
    if (cfg->target_fps != 0) {
        encoder_pipeline_set_fps(cfg->target_fps);
    }

    if (cfg->crop_mode != 0) {
        esp_err_t r = encoder_pipeline_set_crop(cfg->crop_mode);
        if (r == ESP_ERR_NOT_SUPPORTED && s_state == STATE_STREAMING) {
            /* Encoder format can only change via hw_stop()+hw_start(); do a
             * detach/attach bounce. This stream pauses ~200-400 ms while the
             * camera+encoder restart. force-IDR on attach keeps ffplay happy. */
            ESP_LOGI(TAG, "bouncing pipeline to apply crop_mode=%u", cfg->crop_mode);
            encoder_pipeline_detach(&s_consumer);
            vTaskDelay(pdMS_TO_TICKS(50));
            encoder_pipeline_attach(&s_consumer);
        }
    }
}

/*---------------------------------------------------------------------------
 * Management task
 *--------------------------------------------------------------------------*/

static void bulk_streamer_task(void *arg)
{
    (void)arg;
    static char stats_line[160];

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1));

        /* Drain the RX FIFO. rx_cb already consumed the command byte(s) from
         * ep_buf, but TinyUSB's default stream path also copies the same
         * bytes into tu_fifo. If we don't empty it, the FIFO fills and the
         * OUT endpoint can't re-arm → subsequent host writes time out. */
        if (tud_vendor_mounted() && tud_vendor_available() > 0) {
            static uint8_t drain_buf[64];
            while (tud_vendor_available() > 0) {
                uint32_t n = tud_vendor_read(drain_buf, sizeof(drain_buf));
                if (n == 0) break;
            }
        }

        /* Play */
        if (s_start_pending) {
            s_start_pending = false;
            if (s_state != STATE_STREAMING) {
                mpegts_mux_init(&s_mux);
                ring_reset();
                s_tx_bytes      = 0;
                s_frame_count   = 0;
                s_drop_bytes    = 0;
                s_drop_frames   = 0;
                s_start_time_us = esp_timer_get_time();
                esp_err_t err = encoder_pipeline_attach(&s_consumer);
                if (err == ESP_OK) {
                    s_state = STATE_STREAMING;
                    ESP_LOGI(TAG, "Streaming started (ring=%u KB, scratch=%u KB)",
                             (unsigned)(RING_SIZE / 1024), (unsigned)(MUX_SCRATCH_SIZE / 1024));
                } else {
                    ESP_LOGE(TAG, "encoder_pipeline_attach failed: %s", esp_err_to_name(err));
                }
            } else {
                ESP_LOGI(TAG, "'P' received while already streaming — forcing IDR for new consumer");
            }
            /* Always force IDR: fresh hw_start() produces one naturally on the
             * first frame, but a re-issued 'P' while streaming needs an explicit
             * poke so the new consumer can decode without waiting a full GOP. */
            encoder_pipeline_force_idr();
        }

        /* Stop */
        if (s_stop_pending) {
            s_stop_pending = false;
            if (s_state == STATE_STREAMING) {
                s_state = STATE_STOP_PENDING;
                encoder_pipeline_detach(&s_consumer);
                s_state = STATE_IDLE;
                ESP_LOGI(TAG, "Streaming stopped (%" PRIu64 " B sent, %" PRIu64
                              " frames, dropped %" PRIu64 " frames / %" PRIu64 " B)",
                         s_tx_bytes, s_frame_count, s_drop_frames, s_drop_bytes);
            }
        }

        /* Config */
        if (s_cfg_pending) {
            s_cfg_pending = false;
            /* Snapshot then apply — avoids a second rx overwriting mid-apply */
            bulk_config_t snap = s_pending_cfg;
            apply_bulk_config(&snap);
        }

        /* Stats */
        if (s_stats_pending && tud_vendor_mounted()) {
            s_stats_pending = false;
            int64_t elapsed_us = esp_timer_get_time() - s_start_time_us;
            double  elapsed_s  = elapsed_us / 1e6;
            double  mbps = (elapsed_s > 0.0)
                           ? ((double)s_tx_bytes * 8.0 / elapsed_s / 1e6)
                           : 0.0;
            size_t  used = ring_used(s_ring_head, s_ring_tail);
            char mode = (s_state == STATE_STREAMING) ? 'P' : 'I';
            int n = snprintf(stats_line, sizeof(stats_line),
                "MODE:%c TIME:%.2fs FRAMES:%" PRIu64
                " TX:%" PRIu64 "B (%.2f Mbps) DROP:%" PRIu64
                " RING:%uKB/%uKB\n",
                mode, elapsed_s, s_frame_count, s_tx_bytes, mbps,
                s_drop_frames,
                (unsigned)(used / 1024), (unsigned)(RING_SIZE / 1024));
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
        ESP_LOGE(TAG, "Failed to allocate mux scratch (%u bytes)",
                 (unsigned)MUX_SCRATCH_SIZE);
        return ESP_ERR_NO_MEM;
    }

    s_ring = heap_caps_aligned_alloc(64, RING_SIZE,
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_ring) {
        ESP_LOGE(TAG, "Failed to allocate ring buffer (%u bytes)",
                 (unsigned)RING_SIZE);
        return ESP_ERR_NO_MEM;
    }
    ring_reset();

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
        bulk_streamer_task, "bulk_mgmt",
        MGMT_TASK_STACK, NULL, MGMT_TASK_PRIO, NULL, MGMT_TASK_CPU);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create management task");
        return ESP_ERR_NO_MEM;
    }

    ret = xTaskCreatePinnedToCore(
        usb_drain_task, "bulk_drain",
        DRAIN_TASK_STACK, NULL, DRAIN_TASK_PRIO, NULL, DRAIN_TASK_CPU);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create drain task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "USB driver installed — waiting for host");
    return ESP_OK;
}
