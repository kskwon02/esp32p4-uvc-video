/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal ONVIF Profile S service over HTTP (esp_http_server).
 *
 * Implements two SOAP POST endpoints:
 *   /onvif/device_service  -- GetDeviceInformation, GetCapabilities, etc.
 *   /onvif/media_service   -- GetProfiles, GetStreamUri, GetSnapshotUri, etc.
 *
 * Plus a GET endpoint:
 *   /onvif/snapshot        -- Returns a single JPEG frame
 *
 * No XML parser: actions are detected by substring search, responses are
 * built with snprintf.  No authentication (most NVRs try unauthenticated first).
 */

#include "onvif_server.h"
#include "net_init.h"
#include "rtsp_server.h"
#include "uvc_streaming.h"
#include "camera_pipeline.h"
#include "encoder_manager.h"
#include "uvc_frame_config.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_mac.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>
#include <stdio.h>
#include <time.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include "linux/videodev2.h"

static const char *TAG = "onvif";

/* From onvif_discovery.c */
esp_err_t onvif_discovery_start(void);

static uvc_stream_ctx_t *s_uvc_ctx;
static httpd_handle_t s_httpd;
static SemaphoreHandle_t s_snapshot_mutex;

/* 4KB response buffer — safe because httpd processes one request at a time */
#define RESP_BUF_SIZE 4096
static char s_resp[RESP_BUF_SIZE];

/* ---- SOAP envelope helpers ---- */

#define SOAP_OPEN \
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" \
    "<s:Envelope" \
    " xmlns:s=\"http://www.w3.org/2003/05/soap-envelope\"" \
    " xmlns:tds=\"http://www.onvif.org/ver10/device/wsdl\"" \
    " xmlns:tt=\"http://www.onvif.org/ver10/schema\"" \
    " xmlns:trt=\"http://www.onvif.org/ver10/media/wsdl\">" \
    "<s:Body>"

#define SOAP_CLOSE \
    "</s:Body></s:Envelope>"

static void get_device_uuid(char *buf, size_t buflen)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_ETH);
    snprintf(buf, buflen,
             "%02x%02x%02x%02x-%02x%02x-1000-8000-%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

/* Read POST body into stack buffer, NUL-terminate.  Returns length or -1. */
static int read_post_body(httpd_req_t *req, char *buf, size_t buflen)
{
    int total = req->content_len;
    if (total <= 0 || total >= (int)buflen) return -1;
    int received = httpd_req_recv(req, buf, total);
    if (received != total) return -1;
    buf[total] = '\0';
    return total;
}

/* ========================================================================== */
/*  Device Service: POST /onvif/device_service                               */
/* ========================================================================== */

static void build_get_device_information(void)
{
    char uuid[64];
    get_device_uuid(uuid, sizeof(uuid));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetDeviceInformationResponse>"
        "<tds:Manufacturer>" CONFIG_ONVIF_MANUFACTURER "</tds:Manufacturer>"
        "<tds:Model>" CONFIG_ONVIF_DEVICE_NAME "</tds:Model>"
        "<tds:FirmwareVersion>1.0.0</tds:FirmwareVersion>"
        "<tds:SerialNumber>%s</tds:SerialNumber>"
        "<tds:HardwareId>ESP32-P4</tds:HardwareId>"
        "</tds:GetDeviceInformationResponse>"
        SOAP_CLOSE,
        uuid);
}

static void build_get_capabilities(void)
{
    char ip[32];
    net_get_local_ip(ip, sizeof(ip));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetCapabilitiesResponse>"
        "<tds:Capabilities>"
        "<tt:Device>"
        "<tt:XAddr>http://%s:%d/onvif/device_service</tt:XAddr>"
        "</tt:Device>"
        "<tt:Media>"
        "<tt:XAddr>http://%s:%d/onvif/media_service</tt:XAddr>"
        "<tt:StreamingCapabilities>"
        "<tt:RTPMulticast>false</tt:RTPMulticast>"
        "<tt:RTP_TCP>false</tt:RTP_TCP>"
        "<tt:RTP_RTSP_TCP>true</tt:RTP_RTSP_TCP>"
        "</tt:StreamingCapabilities>"
        "</tt:Media>"
        "</tds:Capabilities>"
        "</tds:GetCapabilitiesResponse>"
        SOAP_CLOSE,
        ip, CONFIG_ONVIF_HTTP_PORT, ip, CONFIG_ONVIF_HTTP_PORT);
}

static void build_get_services(void)
{
    char ip[32];
    net_get_local_ip(ip, sizeof(ip));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetServicesResponse>"
        "<tds:Service>"
        "<tds:Namespace>http://www.onvif.org/ver10/device/wsdl</tds:Namespace>"
        "<tds:XAddr>http://%s:%d/onvif/device_service</tds:XAddr>"
        "<tds:Version><tt:Major>2</tt:Major><tt:Minor>0</tt:Minor></tds:Version>"
        "</tds:Service>"
        "<tds:Service>"
        "<tds:Namespace>http://www.onvif.org/ver10/media/wsdl</tds:Namespace>"
        "<tds:XAddr>http://%s:%d/onvif/media_service</tds:XAddr>"
        "<tds:Version><tt:Major>2</tt:Major><tt:Minor>0</tt:Minor></tds:Version>"
        "</tds:Service>"
        "</tds:GetServicesResponse>"
        SOAP_CLOSE,
        ip, CONFIG_ONVIF_HTTP_PORT, ip, CONFIG_ONVIF_HTTP_PORT);
}

static void build_get_scopes(void)
{
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetScopesResponse>"
        "<tds:Scopes>"
        "<tt:ScopeDef>Fixed</tt:ScopeDef>"
        "<tt:ScopeItem>onvif://www.onvif.org/Profile/Streaming</tt:ScopeItem>"
        "</tds:Scopes>"
        "<tds:Scopes>"
        "<tt:ScopeDef>Fixed</tt:ScopeDef>"
        "<tt:ScopeItem>onvif://www.onvif.org/type/video_encoder</tt:ScopeItem>"
        "</tds:Scopes>"
        "<tds:Scopes>"
        "<tt:ScopeDef>Fixed</tt:ScopeDef>"
        "<tt:ScopeItem>onvif://www.onvif.org/name/" CONFIG_ONVIF_DEVICE_NAME "</tt:ScopeItem>"
        "</tds:Scopes>"
        "</tds:GetScopesResponse>"
        SOAP_CLOSE);
}

static void build_get_system_date_time(void)
{
    time_t now;
    time(&now);
    struct tm tm;
    gmtime_r(&now, &tm);

    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetSystemDateAndTimeResponse>"
        "<tds:SystemDateAndTime>"
        "<tt:DateTimeType>Manual</tt:DateTimeType>"
        "<tt:DaylightSavings>false</tt:DaylightSavings>"
        "<tt:UTCDateTime>"
        "<tt:Time><tt:Hour>%d</tt:Hour><tt:Minute>%d</tt:Minute>"
        "<tt:Second>%d</tt:Second></tt:Time>"
        "<tt:Date><tt:Year>%d</tt:Year><tt:Month>%d</tt:Month>"
        "<tt:Day>%d</tt:Day></tt:Date>"
        "</tt:UTCDateTime>"
        "</tds:SystemDateAndTime>"
        "</tds:GetSystemDateAndTimeResponse>"
        SOAP_CLOSE,
        tm.tm_hour, tm.tm_min, tm.tm_sec,
        tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
}

static void build_get_network_interfaces(void)
{
    char ip[32];
    net_get_local_ip(ip, sizeof(ip));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<tds:GetNetworkInterfacesResponse>"
        "<tds:NetworkInterfaces token=\"eth0\">"
        "<tt:Enabled>true</tt:Enabled>"
        "<tt:IPv4><tt:Enabled>true</tt:Enabled>"
        "<tt:Config>"
        "<tt:Manual><tt:Address>%s</tt:Address>"
        "<tt:PrefixLength>24</tt:PrefixLength></tt:Manual>"
        "<tt:DHCP>false</tt:DHCP>"
        "</tt:Config>"
        "</tt:IPv4>"
        "</tds:NetworkInterfaces>"
        "</tds:GetNetworkInterfacesResponse>"
        SOAP_CLOSE,
        ip);
}

static void build_soap_fault(const char *subcode, const char *reason)
{
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<s:Fault>"
        "<s:Code><s:Value>s:Sender</s:Value>"
        "<s:Subcode><s:Value>ter:%s</s:Value></s:Subcode></s:Code>"
        "<s:Reason><s:Text xml:lang=\"en\">%s</s:Text></s:Reason>"
        "</s:Fault>"
        SOAP_CLOSE,
        subcode, reason);
}

static esp_err_t device_service_handler(httpd_req_t *req)
{
    char body[2048];
    if (read_post_body(req, body, sizeof(body)) < 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid request");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/soap+xml; charset=utf-8");

    if (strstr(body, "GetSystemDateAndTime")) {
        build_get_system_date_time();
    } else if (strstr(body, "GetDeviceInformation")) {
        build_get_device_information();
    } else if (strstr(body, "GetCapabilities")) {
        build_get_capabilities();
    } else if (strstr(body, "GetServices")) {
        build_get_services();
    } else if (strstr(body, "GetScopes")) {
        build_get_scopes();
    } else if (strstr(body, "GetNetworkInterfaces")) {
        build_get_network_interfaces();
    } else {
        ESP_LOGW(TAG, "Unknown device service action");
        build_soap_fault("ActionNotSupported", "Action not supported");
    }

    httpd_resp_send(req, s_resp, strlen(s_resp));
    return ESP_OK;
}

/* ========================================================================== */
/*  Media Service: POST /onvif/media_service                                 */
/* ========================================================================== */

static void build_get_profiles(void)
{
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<trt:GetProfilesResponse>"
        "<trt:Profiles token=\"MainProfile\" fixed=\"true\">"
        "<tt:Name>MainProfile</tt:Name>"
        "<tt:VideoSourceConfiguration token=\"VSC_1\">"
        "<tt:Name>VideoSource</tt:Name>"
        "<tt:UseCount>1</tt:UseCount>"
        "<tt:SourceToken>VS_1</tt:SourceToken>"
        "<tt:Bounds x=\"0\" y=\"0\" width=\"1920\" height=\"1080\"/>"
        "</tt:VideoSourceConfiguration>"
        "<tt:VideoEncoderConfiguration token=\"VEC_1\">"
        "<tt:Name>H264Encoder</tt:Name>"
        "<tt:UseCount>1</tt:UseCount>"
        "<tt:Encoding>H264</tt:Encoding>"
        "<tt:Resolution><tt:Width>1920</tt:Width><tt:Height>1080</tt:Height></tt:Resolution>"
        "<tt:Quality>50</tt:Quality>"
        "<tt:RateControl>"
        "<tt:FrameRateLimit>30</tt:FrameRateLimit>"
        "<tt:EncodingInterval>1</tt:EncodingInterval>"
        "<tt:BitrateLimit>4000</tt:BitrateLimit>"
        "</tt:RateControl>"
        "<tt:H264>"
        "<tt:GovLength>10</tt:GovLength>"
        "<tt:H264Profile>Baseline</tt:H264Profile>"
        "</tt:H264>"
        "<tt:Multicast>"
        "<tt:Address><tt:Type>IPv4</tt:Type>"
        "<tt:IPv4Address>0.0.0.0</tt:IPv4Address></tt:Address>"
        "<tt:Port>0</tt:Port><tt:TTL>0</tt:TTL>"
        "<tt:AutoStart>false</tt:AutoStart>"
        "</tt:Multicast>"
        "<tt:SessionTimeout>PT60S</tt:SessionTimeout>"
        "</tt:VideoEncoderConfiguration>"
        "</trt:Profiles>"
        "</trt:GetProfilesResponse>"
        SOAP_CLOSE);
}

static void build_get_stream_uri(void)
{
    char ip[32];
    net_get_local_ip(ip, sizeof(ip));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<trt:GetStreamUriResponse>"
        "<trt:MediaUri>"
        "<tt:Uri>rtsp://%s:%d/stream</tt:Uri>"
        "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect>"
        "<tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
        "<tt:Timeout>PT60S</tt:Timeout>"
        "</trt:MediaUri>"
        "</trt:GetStreamUriResponse>"
        SOAP_CLOSE,
        ip, CONFIG_ETH_RTSP_PORT);
}

static void build_get_snapshot_uri(void)
{
    char ip[32];
    net_get_local_ip(ip, sizeof(ip));
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<trt:GetSnapshotUriResponse>"
        "<trt:MediaUri>"
        "<tt:Uri>http://%s:%d/onvif/snapshot</tt:Uri>"
        "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect>"
        "<tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
        "<tt:Timeout>PT60S</tt:Timeout>"
        "</trt:MediaUri>"
        "</trt:GetSnapshotUriResponse>"
        SOAP_CLOSE,
        ip, CONFIG_ONVIF_HTTP_PORT);
}

static void build_get_video_sources(void)
{
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<trt:GetVideoSourcesResponse>"
        "<trt:VideoSources token=\"VS_1\">"
        "<tt:Framerate>30</tt:Framerate>"
        "<tt:Resolution>"
        "<tt:Width>1920</tt:Width>"
        "<tt:Height>1080</tt:Height>"
        "</tt:Resolution>"
        "</trt:VideoSources>"
        "</trt:GetVideoSourcesResponse>"
        SOAP_CLOSE);
}

static void build_get_video_source_configurations(void)
{
    snprintf(s_resp, RESP_BUF_SIZE,
        SOAP_OPEN
        "<trt:GetVideoSourceConfigurationsResponse>"
        "<trt:Configurations token=\"VSC_1\">"
        "<tt:Name>VideoSource</tt:Name>"
        "<tt:UseCount>1</tt:UseCount>"
        "<tt:SourceToken>VS_1</tt:SourceToken>"
        "<tt:Bounds x=\"0\" y=\"0\" width=\"1920\" height=\"1080\"/>"
        "</trt:Configurations>"
        "</trt:GetVideoSourceConfigurationsResponse>"
        SOAP_CLOSE);
}

static esp_err_t media_service_handler(httpd_req_t *req)
{
    char body[2048];
    if (read_post_body(req, body, sizeof(body)) < 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid request");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/soap+xml; charset=utf-8");

    if (strstr(body, "GetProfiles")) {
        build_get_profiles();
    } else if (strstr(body, "GetStreamUri")) {
        build_get_stream_uri();
    } else if (strstr(body, "GetSnapshotUri")) {
        build_get_snapshot_uri();
    } else if (strstr(body, "GetVideoSourceConfigurations")) {
        build_get_video_source_configurations();
    } else if (strstr(body, "GetVideoSources")) {
        build_get_video_sources();
    } else {
        ESP_LOGW(TAG, "Unknown media service action");
        build_soap_fault("ActionNotSupported", "Action not supported");
    }

    httpd_resp_send(req, s_resp, strlen(s_resp));
    return ESP_OK;
}

/* ========================================================================== */
/*  Snapshot: GET /onvif/snapshot                                            */
/* ========================================================================== */

#if CONFIG_ONVIF_SNAPSHOT_ENABLED
static esp_err_t snapshot_handler(httpd_req_t *req)
{
    if (!s_uvc_ctx) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No camera");
        return ESP_OK;
    }

    /* Serialize snapshot requests */
    if (xSemaphoreTake(s_snapshot_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_send(req, "Snapshot busy", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    /* Cannot take snapshot while UVC is streaming (camera is owned by USB) */
    if (s_uvc_ctx->streaming) {
        xSemaphoreGive(s_snapshot_mutex);
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_send(req, "Camera busy (UVC streaming)", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    /* Pause RTSP self-capture if active (blocks until camera is released) */
    rtsp_server_pause_self_capture();

    camera_ctx_t  *cam = &s_uvc_ctx->camera;
    encoder_ctx_t *enc = &s_uvc_ctx->jpeg_enc;
    esp_err_t ret;

    /* Start camera in UYVY mode (JPEG HW encoder input format) */
    ret = camera_start(cam, CAMERA_CAPTURE_WIDTH, CAMERA_CAPTURE_HEIGHT,
                       V4L2_PIX_FMT_UYVY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Snapshot: camera start failed: %s", esp_err_to_name(ret));
        rtsp_server_resume_self_capture();
        xSemaphoreGive(s_snapshot_mutex);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera error");
        return ESP_OK;
    }

    ret = encoder_start(enc, CAMERA_CAPTURE_WIDTH, CAMERA_CAPTURE_HEIGHT,
                        V4L2_PIX_FMT_UYVY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Snapshot: JPEG encoder start failed: %s", esp_err_to_name(ret));
        camera_stop(cam);
        rtsp_server_resume_self_capture();
        xSemaphoreGive(s_snapshot_mutex);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Encoder error");
        return ESP_OK;
    }

    /* Capture one frame */
    uint32_t buf_idx, bytesused;
    ret = camera_dequeue(cam, &buf_idx, &bytesused);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Snapshot: camera dequeue failed");
        encoder_stop(enc);
        camera_stop(cam);
        rtsp_server_resume_self_capture();
        xSemaphoreGive(s_snapshot_mutex);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Capture error");
        return ESP_OK;
    }

    /* Encode to JPEG */
    uint8_t *jpeg_buf;
    uint32_t jpeg_len;
    ret = encoder_encode(enc, cam->cap_buffer[buf_idx], bytesused,
                         &jpeg_buf, &jpeg_len);

    /* Return camera buffer immediately */
    camera_enqueue(cam, buf_idx);

    if (ret != ESP_OK || jpeg_len == 0) {
        ESP_LOGE(TAG, "Snapshot: JPEG encode failed");
        encoder_stop(enc);
        camera_stop(cam);
        rtsp_server_resume_self_capture();
        xSemaphoreGive(s_snapshot_mutex);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Encode error");
        return ESP_OK;
    }

    /* Send JPEG response (must happen before encoder_stop frees the buffer) */
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_send(req, (const char *)jpeg_buf, jpeg_len);

    ESP_LOGI(TAG, "Snapshot: %lu bytes JPEG", (unsigned long)jpeg_len);

    /* Cleanup */
    encoder_stop(enc);
    camera_stop(cam);
    rtsp_server_resume_self_capture();
    xSemaphoreGive(s_snapshot_mutex);

    return ESP_OK;
}
#endif /* CONFIG_ONVIF_SNAPSHOT_ENABLED */

/* ========================================================================== */
/*  Public API                                                                */
/* ========================================================================== */

esp_err_t onvif_server_start(void *uvc_ctx)
{
    s_uvc_ctx = (uvc_stream_ctx_t *)uvc_ctx;

    /* Start HTTP server */
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = CONFIG_ONVIF_HTTP_PORT;
    config.stack_size = 8192;
    config.max_uri_handlers = 4;
    config.lru_purge_enable = true;

    ESP_RETURN_ON_ERROR(httpd_start(&s_httpd, &config), TAG,
                        "HTTP server start failed");

    /* Register SOAP endpoints */
    const httpd_uri_t device_uri = {
        .uri = "/onvif/device_service",
        .method = HTTP_POST,
        .handler = device_service_handler,
    };
    httpd_register_uri_handler(s_httpd, &device_uri);

    const httpd_uri_t media_uri = {
        .uri = "/onvif/media_service",
        .method = HTTP_POST,
        .handler = media_service_handler,
    };
    httpd_register_uri_handler(s_httpd, &media_uri);

#if CONFIG_ONVIF_SNAPSHOT_ENABLED
    s_snapshot_mutex = xSemaphoreCreateMutex();

    const httpd_uri_t snapshot_uri = {
        .uri = "/onvif/snapshot",
        .method = HTTP_GET,
        .handler = snapshot_handler,
    };
    httpd_register_uri_handler(s_httpd, &snapshot_uri);
    ESP_LOGI(TAG, "ONVIF snapshot endpoint enabled");
#endif

    ESP_LOGI(TAG, "ONVIF HTTP server started on port %d", CONFIG_ONVIF_HTTP_PORT);

    /* Start WS-Discovery responder */
    onvif_discovery_start();

    return ESP_OK;
}
