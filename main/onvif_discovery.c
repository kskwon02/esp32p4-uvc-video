/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * WS-Discovery responder for ONVIF device discovery (RFC / WS-Discovery 1.1).
 * Listens on UDP multicast 239.255.255.250:3702 for Probe messages and
 * responds with ProbeMatch containing the device endpoint and XAddrs.
 */

#include "net_init.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

#include <string.h>
#include <stdio.h>

static const char *TAG = "onvif_disc";

#define WSD_PORT          3702
#define WSD_MCAST_ADDR    "239.255.255.250"
#define WSD_RECV_BUF_SIZE 2048
#define WSD_SEND_BUF_SIZE 2048
#define WSD_STACK_SIZE    6144
#define WSD_TASK_PRIO     5

/*
 * Generate a deterministic device UUID from the Ethernet MAC address.
 * Format: urn:uuid:AABBCCDD-EEFF-1000-8000-AABBCCDDEEFF
 */
static void get_device_uuid(char *buf, size_t buflen)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_ETH);
    snprintf(buf, buflen,
             "%02x%02x%02x%02x-%02x%02x-1000-8000-%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

/*
 * Extract the <a:MessageID> value from a SOAP envelope.
 * Stores result in msg_id buffer, or empty string if not found.
 */
static void extract_message_id(const char *xml, char *msg_id, size_t buflen)
{
    msg_id[0] = '\0';

    /* Try namespaced form first, then bare */
    const char *start = strstr(xml, "<a:MessageID>");
    int prefix_len = 13;
    if (!start) {
        start = strstr(xml, "<MessageID>");
        prefix_len = 11;
    }
    if (!start) return;

    start += prefix_len;
    const char *end = strstr(start, "</");
    if (!end) return;

    size_t len = end - start;
    if (len >= buflen) len = buflen - 1;
    memcpy(msg_id, start, len);
    msg_id[len] = '\0';
}

/*
 * Check if a WS-Discovery Probe message matches our device type.
 * Returns true if we should respond (NetworkVideoTransmitter or wildcard).
 */
static bool probe_matches_us(const char *xml)
{
    /* Must contain Probe action */
    if (!strstr(xml, "Probe")) return false;

    /* If NetworkVideoTransmitter is mentioned, it's explicitly for us */
    if (strstr(xml, "NetworkVideoTransmitter")) return true;

    /* Check for wildcard probe (empty or missing <d:Types>) */
    const char *types = strstr(xml, "<d:Types>");
    if (!types) return true;  /* No Types element = wildcard */

    /* Empty Types element: <d:Types/> or <d:Types></d:Types> */
    const char *types_end = strstr(xml, "</d:Types>");
    if (types_end) {
        /* Check if there's meaningful content between tags */
        const char *content_start = types + 9;  /* strlen("<d:Types>") */
        while (content_start < types_end && (*content_start == ' ' || *content_start == '\n' || *content_start == '\r')) {
            content_start++;
        }
        if (content_start >= types_end) return true;  /* Empty content */
    }

    /* Has specific types but not ours */
    return false;
}

static void ws_discovery_task(void *arg)
{
    char *recv_buf = NULL;
    char *send_buf = NULL;

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Socket create failed: errno %d", errno);
        goto cleanup;
    }

    /* Allow address reuse */
    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    /* Bind to WS-Discovery port */
    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(WSD_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "Bind to port %d failed: errno %d", WSD_PORT, errno);
        goto cleanup;
    }

    /* Join multicast group */
    struct ip_mreq mreq = {
        .imr_multiaddr.s_addr = inet_addr(WSD_MCAST_ADDR),
        .imr_interface.s_addr = htonl(INADDR_ANY),
    };
    if (setsockopt(sock, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
        ESP_LOGE(TAG, "Multicast join failed: errno %d", errno);
        goto cleanup;
    }

    recv_buf = malloc(WSD_RECV_BUF_SIZE);
    send_buf = malloc(WSD_SEND_BUF_SIZE);
    if (!recv_buf || !send_buf) {
        ESP_LOGE(TAG, "Buffer allocation failed");
        goto cleanup;
    }

    ESP_LOGI(TAG, "WS-Discovery listening on %s:%d", WSD_MCAST_ADDR, WSD_PORT);

    while (1) {
        struct sockaddr_in src_addr;
        socklen_t addr_len = sizeof(src_addr);
        int len = recvfrom(sock, recv_buf, WSD_RECV_BUF_SIZE - 1, 0,
                           (struct sockaddr *)&src_addr, &addr_len);
        if (len <= 0) continue;
        recv_buf[len] = '\0';

        /* Filter: only respond to Probes that match our type */
        if (!probe_matches_us(recv_buf)) continue;

        /* Wait until we have a network address */
        if (!net_is_connected()) continue;

        /* Random delay 0-500ms to avoid multicast response storm */
        vTaskDelay(pdMS_TO_TICKS(esp_random() % 500));

        char ip[32];
        net_get_local_ip(ip, sizeof(ip));

        char uuid[64];
        get_device_uuid(uuid, sizeof(uuid));

        char msg_id[128];
        extract_message_id(recv_buf, msg_id, sizeof(msg_id));

        /* Build ProbeMatch response */
        int resp_len = snprintf(send_buf, WSD_SEND_BUF_SIZE,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
            "<s:Envelope"
            " xmlns:s=\"http://www.w3.org/2003/05/soap-envelope\""
            " xmlns:a=\"http://schemas.xmlsoap.org/ws/2004/08/addressing\""
            " xmlns:d=\"http://schemas.xmlsoap.org/ws/2005/04/discovery\""
            " xmlns:dn=\"http://www.onvif.org/ver10/network/wsdl\">"
            "<s:Header>"
            "<a:Action>http://schemas.xmlsoap.org/ws/2005/04/discovery/ProbeMatches</a:Action>"
            "<a:MessageID>urn:uuid:%s-resp</a:MessageID>"
            "<a:RelatesTo>%s</a:RelatesTo>"
            "<a:To>http://schemas.xmlsoap.org/ws/2004/08/addressing/role/anonymous</a:To>"
            "</s:Header>"
            "<s:Body>"
            "<d:ProbeMatches>"
            "<d:ProbeMatch>"
            "<a:EndpointReference><a:Address>urn:uuid:%s</a:Address></a:EndpointReference>"
            "<d:Types>dn:NetworkVideoTransmitter</d:Types>"
            "<d:Scopes>"
            "onvif://www.onvif.org/Profile/Streaming "
            "onvif://www.onvif.org/type/video_encoder "
            "onvif://www.onvif.org/name/" CONFIG_ONVIF_DEVICE_NAME
            "</d:Scopes>"
            "<d:XAddrs>http://%s:%d/onvif/device_service</d:XAddrs>"
            "<d:MetadataVersion>1</d:MetadataVersion>"
            "</d:ProbeMatch>"
            "</d:ProbeMatches>"
            "</s:Body>"
            "</s:Envelope>",
            uuid, msg_id, uuid, ip, CONFIG_ONVIF_HTTP_PORT);

        if (resp_len > 0 && resp_len < WSD_SEND_BUF_SIZE) {
            sendto(sock, send_buf, resp_len, 0,
                   (struct sockaddr *)&src_addr, sizeof(src_addr));
            ESP_LOGI(TAG, "ProbeMatch sent to %s:%d",
                     inet_ntoa(src_addr.sin_addr), ntohs(src_addr.sin_port));
        }
    }

cleanup:
    free(recv_buf);
    free(send_buf);
    if (sock >= 0) close(sock);
    vTaskDelete(NULL);
}

esp_err_t onvif_discovery_start(void)
{
    BaseType_t ret = xTaskCreate(ws_discovery_task, "ws_discovery",
                                  WSD_STACK_SIZE, NULL, WSD_TASK_PRIO, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "WS-Discovery task create failed");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "WS-Discovery responder started (UDP %s:%d)",
             WSD_MCAST_ADDR, WSD_PORT);
    return ESP_OK;
}
