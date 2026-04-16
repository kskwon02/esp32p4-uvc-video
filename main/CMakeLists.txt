# Apply TinyUSB patches after dep manager populates managed_components.
set(PATCH_SCRIPT "${CMAKE_SOURCE_DIR}/../apply_tinyusb_patches.sh")
if(NOT EXISTS "${PATCH_SCRIPT}")
    set(PATCH_SCRIPT "${CMAKE_SOURCE_DIR}/apply_tinyusb_patches.sh")
endif()
if(EXISTS "${PATCH_SCRIPT}" AND EXISTS "${CMAKE_SOURCE_DIR}/managed_components")
    execute_process(
        COMMAND bash "${PATCH_SCRIPT}"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE PATCH_RESULT
    )
    if(NOT PATCH_RESULT EQUAL 0)
        message(WARNING "TinyUSB patch script exited non-zero (${PATCH_RESULT})")
    endif()
endif()

set(srcs
    "app_main.c"
    "camera_pipeline.c"
    "encoder_manager.c"
    "encoder_pipeline.c"
    "bulk_streamer.c"
    "mpegts_mux.c"
    "perf_monitor.c"
    "net_init.c"
    "rtsp_server.c"
    "rtp_sender.c"
    "onvif_server.c"
    "onvif_discovery.c"
)

set(requires
    esp_timer
    esp_hw_support
    esp_cam_sensor
    esp_video
    espressif__esp_tinyusb
    esp_eth
    esp_netif
    esp_event
    esp_http_server
)

if(CONFIG_NET_WIFI)
    list(APPEND requires esp_wifi)
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "."
    PRIV_REQUIRES ${requires}
)
