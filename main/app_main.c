/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP32-P4 USB HS Bulk H.264 / MPEG-TS Streamer
 *
 * Streams MIPI CSI H.264 over a USB vendor-class bulk endpoint as MPEG-TS.
 * Network streaming (RTSP/RTP + ONVIF) is retained as a second consumer of
 * the shared encoder_pipeline.
 *
 * Target board: Olimex ESP32-P4-DevKit (OV5647 MIPI CSI, IP101GR Ethernet)
 */

#include "esp_log.h"
#include "sdkconfig.h"
#include "camera_pipeline.h"
#include "encoder_pipeline.h"
#include "bulk_streamer.h"
#include "perf_monitor.h"
#include "net_init.h"
#include "rtsp_server.h"
#if CONFIG_ONVIF_ENABLED
#include "onvif_server.h"
#endif

static const char *TAG = "app_main";

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32-P4 USB HS Bulk H.264 / MPEG-TS Streamer ===");
    ESP_LOGI(TAG, "Sensor: OV5647 1920x1080 RAW10 30fps (MIPI CSI 2-lane)");
    ESP_LOGI(TAG, "Board:  Olimex ESP32-P4-DevKit");

    /* Phase 1: Initialize camera + ISP + sensor via esp_video.
     * Note: esp_video_init() is not idempotent — call once only. */
    esp_err_t ret = camera_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: %s", esp_err_to_name(ret));
        ESP_LOGE(TAG, "Check: OV5647 ribbon cable, I2C wiring, camera power.");
        return;
    }

    /* Phase 2: Open camera/encoder devices and create the pipeline task.
     * Task blocks on semaphore until first consumer attaches. */
    ret = encoder_pipeline_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Encoder pipeline init failed: %s", esp_err_to_name(ret));
        return;
    }

    /* Phase 3: Initialize USB vendor bulk streamer.
     * Installs TinyUSB driver (vendor class) and creates management task.
     * Streaming starts only when host sends 'P' command. */
    ret = bulk_streamer_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Bulk streamer init failed: %s", esp_err_to_name(ret));
        return;
    }

    /* Phase 4: Initialize network (Ethernet and/or WiFi, non-blocking) */
    ret = net_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Network init failed: %s (RTSP/ONVIF unavailable)",
                 esp_err_to_name(ret));
    } else {
        /* Phase 5: Start RTSP server (registers as frame_consumer_t,
         * attaches to encoder_pipeline when a client sends PLAY) */
        ret = rtsp_server_start();
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "RTSP server start failed: %s", esp_err_to_name(ret));
        }

#if CONFIG_ONVIF_ENABLED
        /* Phase 6: Start ONVIF service (HTTP + WS-Discovery) */
        ret = onvif_server_start();
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "ONVIF server start failed: %s", esp_err_to_name(ret));
        }
#endif
    }

    /* Phase 7: Start performance monitor (CPU + heap every 5s) */
    perf_monitor_start();

    ESP_LOGI(TAG, "Ready.");
    ESP_LOGI(TAG, "USB: connect to host, run: tools/bulk_ts_host.py play | ffplay -f mpegts -i -");
    ESP_LOGI(TAG, "RTSP: rtsp://<device-ip>:%d/stream", CONFIG_ETH_RTSP_PORT);
#if CONFIG_ONVIF_ENABLED
    ESP_LOGI(TAG, "ONVIF discovery enabled (port %d)", CONFIG_ONVIF_HTTP_PORT);
#endif
}
