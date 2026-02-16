set(srcs
    "app_main.c"
    "camera_pipeline.c"
    "encoder_manager.c"
    "uvc_streaming.c"
    "uvc_controls.c"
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
    espressif__tinyusb
    usb_device_uvc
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
