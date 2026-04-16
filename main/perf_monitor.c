/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Runtime performance monitor (bulk-streamer branch).
 *
 * Logs every 5 seconds:
 *   - Per-core CPU usage (IDLE task runtime deltas)
 *   - Heap: internal SRAM and PSRAM (free / allocated / min-ever-free)
 *
 * Streaming stats (fps, MB/s) are reported by bulk_streamer itself via
 * the '?' USB command — no UVC context needed here.
 */

#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "perf_monitor.h"

static const char *TAG = "perf_mon";

#define PERF_INTERVAL_MS    5000
#define MAX_TASKS           40
#define PERF_TASK_STACK     4096

#if configGENERATE_RUN_TIME_STATS
static uint32_t s_prev_idle0_runtime;
static uint32_t s_prev_idle1_runtime;
static uint32_t s_prev_total_runtime;
#endif

static void log_cpu_usage(void)
{
#if configGENERATE_RUN_TIME_STATS
    TaskStatus_t *tasks = malloc(MAX_TASKS * sizeof(TaskStatus_t));
    if (!tasks) return;

    uint32_t total_runtime;
    UBaseType_t count = uxTaskGetSystemState(tasks, MAX_TASKS, &total_runtime);

    uint32_t idle0_rt = 0, idle1_rt = 0;
    for (UBaseType_t i = 0; i < count; i++) {
        if (strcmp(tasks[i].pcTaskName, "IDLE0") == 0) {
            idle0_rt = tasks[i].ulRunTimeCounter;
        } else if (strcmp(tasks[i].pcTaskName, "IDLE1") == 0) {
            idle1_rt = tasks[i].ulRunTimeCounter;
        }
    }

    uint32_t dt = total_runtime - s_prev_total_runtime;
    if (dt > 0) {
        float cpu0 = 100.0f * (1.0f - (float)(idle0_rt - s_prev_idle0_runtime) / dt);
        float cpu1 = 100.0f * (1.0f - (float)(idle1_rt - s_prev_idle1_runtime) / dt);
        if (cpu0 < 0) cpu0 = 0;
        if (cpu1 < 0) cpu1 = 0;
        ESP_LOGI(TAG, "CPU: core0=%.1f%% (encoder) | core1=%.1f%% (USB)", cpu0, cpu1);
    }

    s_prev_idle0_runtime = idle0_rt;
    s_prev_idle1_runtime = idle1_rt;
    s_prev_total_runtime = total_runtime;

    free(tasks);
#else
    ESP_LOGI(TAG, "CPU: runtime stats not enabled");
#endif
}

static void log_memory_usage(void)
{
    multi_heap_info_t internal, spiram;
    heap_caps_get_info(&internal, MALLOC_CAP_INTERNAL);
    heap_caps_get_info(&spiram, MALLOC_CAP_SPIRAM);

    ESP_LOGI(TAG, "Heap internal: %lu free, %lu alloc, %lu min-free  (total %lu)",
             (unsigned long)internal.total_free_bytes,
             (unsigned long)internal.total_allocated_bytes,
             (unsigned long)internal.minimum_free_bytes,
             (unsigned long)(internal.total_free_bytes + internal.total_allocated_bytes));
    ESP_LOGI(TAG, "Heap PSRAM:    %lu free, %lu alloc, %lu min-free  (total %lu)",
             (unsigned long)spiram.total_free_bytes,
             (unsigned long)spiram.total_allocated_bytes,
             (unsigned long)spiram.minimum_free_bytes,
             (unsigned long)(spiram.total_free_bytes + spiram.total_allocated_bytes));
}

static void perf_monitor_task(void *arg)
{
    /* Let the system settle before first report */
    vTaskDelay(pdMS_TO_TICKS(3000));

    /* Prime the snapshot so first delta is meaningful */
#if configGENERATE_RUN_TIME_STATS
    {
        TaskStatus_t *tasks = malloc(MAX_TASKS * sizeof(TaskStatus_t));
        if (tasks) {
            uint32_t total;
            UBaseType_t count = uxTaskGetSystemState(tasks, MAX_TASKS, &total);
            for (UBaseType_t i = 0; i < count; i++) {
                if (strcmp(tasks[i].pcTaskName, "IDLE0") == 0)
                    s_prev_idle0_runtime = tasks[i].ulRunTimeCounter;
                else if (strcmp(tasks[i].pcTaskName, "IDLE1") == 0)
                    s_prev_idle1_runtime = tasks[i].ulRunTimeCounter;
            }
            s_prev_total_runtime = total;
            free(tasks);
        }
    }
#endif

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(PERF_INTERVAL_MS));

        ESP_LOGI(TAG, "========== Performance Report ==========");
        log_cpu_usage();
        log_memory_usage();
        ESP_LOGI(TAG, "(streaming stats: send '?' command via bulk_ts_host.py info)");
    }
}

esp_err_t perf_monitor_start(void)
{
    BaseType_t ret = xTaskCreatePinnedToCore(
        perf_monitor_task,
        "perf_mon",
        PERF_TASK_STACK,
        NULL,
        1,              /* Low priority — must not interfere with streaming */
        NULL,
        tskNO_AFFINITY  /* Can run on either core */
    );

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create perf monitor task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Performance monitor started (interval=%ds)", PERF_INTERVAL_MS / 1000);
    return ESP_OK;
}
