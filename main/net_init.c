/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unified network initialization supporting Ethernet and/or WiFi.
 * Replaces eth_init.c with a Kconfig-driven abstraction layer.
 *
 * CONFIG_NET_ETHERNET: Olimex ESP32-P4-DevKit (IP101GR PHY, internal EMAC)
 * CONFIG_NET_WIFI:     Waveshare ESP32-P4-WIFI6 (ESP32-C6 via SDIO/esp-hosted)
 */

#include "net_init.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_netif.h"
#include "esp_event.h"

#include <string.h>
#include <stdio.h>

#if defined(CONFIG_NET_ETHERNET)
#include "esp_eth.h"
#include "driver/gpio.h"
#endif

#if defined(CONFIG_NET_WIFI)
#include "esp_wifi.h"
#endif

static const char *TAG = "net_init";

/* ---- Connection state tracking ---- */

static volatile bool s_eth_connected;
static volatile bool s_wifi_connected;

#if defined(CONFIG_NET_ETHERNET)
static esp_netif_t *s_eth_netif;
#endif

#if defined(CONFIG_NET_WIFI)
static esp_netif_t *s_wifi_netif;
static int s_wifi_retry_count;
#define WIFI_MAX_RETRY  10
#endif

/* ---- Shared helpers ---- */

static bool parse_ip4(const char *str, esp_ip4_addr_t *addr)
{
    unsigned int a, b, c, d;
    if (sscanf(str, "%u.%u.%u.%u", &a, &b, &c, &d) != 4) {
        return false;
    }
    if (a > 255 || b > 255 || c > 255 || d > 255) {
        return false;
    }
    addr->addr = (d << 24) | (c << 16) | (b << 8) | a;
    return true;
}

/* ========================================================================== */
/*  Ethernet (Olimex ESP32-P4-DevKit: IP101GR PHY via internal EMAC)         */
/* ========================================================================== */

#if defined(CONFIG_NET_ETHERNET)

#define ETH_MDC_GPIO       31
#define ETH_MDIO_GPIO      52
#define ETH_PHY_RST_GPIO   51
#define ETH_PHY_ADDR        1

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Ethernet link up");
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Ethernet link down");
        s_eth_connected = false;
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "Ethernet started");
        break;
    case ETHERNET_EVENT_STOP:
        ESP_LOGI(TAG, "Ethernet stopped");
        s_eth_connected = false;
        break;
    default:
        break;
    }
}

static void eth_got_ip_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(TAG, "Ethernet got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    ESP_LOGI(TAG, "  Netmask: " IPSTR, IP2STR(&event->ip_info.netmask));
    ESP_LOGI(TAG, "  Gateway: " IPSTR, IP2STR(&event->ip_info.gw));
    s_eth_connected = true;
}

static esp_err_t ethernet_init(void)
{
    /* Create default netif for Ethernet */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);

#ifdef CONFIG_ETH_IP_STATIC
    ESP_RETURN_ON_ERROR(esp_netif_dhcpc_stop(s_eth_netif), TAG,
                        "ETH DHCP client stop failed");

    esp_netif_ip_info_t ip_info = { 0 };
    if (!parse_ip4(CONFIG_ETH_STATIC_IP, &ip_info.ip) ||
        !parse_ip4(CONFIG_ETH_STATIC_NETMASK, &ip_info.netmask) ||
        !parse_ip4(CONFIG_ETH_STATIC_GATEWAY, &ip_info.gw)) {
        ESP_LOGE(TAG, "Invalid Ethernet static IP config: ip=%s mask=%s gw=%s",
                 CONFIG_ETH_STATIC_IP, CONFIG_ETH_STATIC_NETMASK,
                 CONFIG_ETH_STATIC_GATEWAY);
        return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(esp_netif_set_ip_info(s_eth_netif, &ip_info), TAG,
                        "Set Ethernet static IP failed");
    ESP_LOGI(TAG, "Ethernet static IP: " IPSTR " mask " IPSTR " gw " IPSTR,
             IP2STR(&ip_info.ip), IP2STR(&ip_info.netmask), IP2STR(&ip_info.gw));
    s_eth_connected = true;  /* Static IP is immediately available */
#else
    ESP_LOGI(TAG, "Ethernet DHCP mode: waiting for IP from server");
#endif

    /* Configure MAC (internal EMAC) */
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_emac_config.smi_gpio.mdc_num = ETH_MDC_GPIO;
    esp32_emac_config.smi_gpio.mdio_num = ETH_MDIO_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);
    ESP_RETURN_ON_FALSE(mac, ESP_FAIL, TAG, "ETH MAC create failed");

    /* Configure PHY (IP101GR) */
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = ETH_PHY_ADDR;
    phy_config.reset_gpio_num = ETH_PHY_RST_GPIO;

    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);
    ESP_RETURN_ON_FALSE(phy, ESP_FAIL, TAG, "ETH PHY create failed");

    /* Install Ethernet driver */
    esp_eth_handle_t eth_handle = NULL;
    esp_eth_config_t config = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_RETURN_ON_ERROR(esp_eth_driver_install(&config, &eth_handle), TAG,
                        "ETH driver install failed");

    /* Attach to TCP/IP stack */
    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(eth_handle);
    ESP_RETURN_ON_ERROR(esp_netif_attach(s_eth_netif, glue), TAG,
                        "ETH netif attach failed");

    /* Register event handlers */
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                   &eth_event_handler, NULL),
        TAG, "ETH event handler register failed");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                   &eth_got_ip_handler, NULL),
        TAG, "ETH IP event handler register failed");

    /* Start Ethernet */
    ESP_RETURN_ON_ERROR(esp_eth_start(eth_handle), TAG, "ETH start failed");

    ESP_LOGI(TAG, "Ethernet initialized (IP101GR PHY) MDC=%d MDIO=%d RST=%d ADDR=%d",
             ETH_MDC_GPIO, ETH_MDIO_GPIO, ETH_PHY_RST_GPIO, ETH_PHY_ADDR);
    return ESP_OK;
}

#endif /* CONFIG_NET_ETHERNET */

/* ========================================================================== */
/*  WiFi STA (Waveshare ESP32-P4-WIFI6: ESP32-C6 via SDIO / esp-hosted)     */
/* ========================================================================== */

#if defined(CONFIG_NET_WIFI)

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi STA started, connecting...");
        esp_wifi_connect();
    } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_connected = false;
        if (s_wifi_retry_count < WIFI_MAX_RETRY) {
            s_wifi_retry_count++;
            ESP_LOGW(TAG, "WiFi disconnected, reconnecting (%d/%d)",
                     s_wifi_retry_count, WIFI_MAX_RETRY);
            esp_wifi_connect();
        } else {
            ESP_LOGE(TAG, "WiFi connection failed after %d retries", WIFI_MAX_RETRY);
        }
    } else if (event_id == WIFI_EVENT_STA_CONNECTED) {
        ESP_LOGI(TAG, "WiFi associated with AP");
        s_wifi_retry_count = 0;
    }
}

static void wifi_got_ip_handler(void *arg, esp_event_base_t event_base,
                                 int32_t event_id, void *event_data)
{
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(TAG, "WiFi got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    ESP_LOGI(TAG, "  Netmask: " IPSTR, IP2STR(&event->ip_info.netmask));
    ESP_LOGI(TAG, "  Gateway: " IPSTR, IP2STR(&event->ip_info.gw));
    s_wifi_connected = true;
}

static esp_err_t wifi_init(void)
{
    /* Create default WiFi STA netif */
    s_wifi_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "WiFi init failed");

    /* Register event handlers */
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                   &wifi_event_handler, NULL),
        TAG, "WiFi event handler register failed");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                   &wifi_got_ip_handler, NULL),
        TAG, "WiFi IP event handler register failed");

    /* Configure STA */
    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strncpy((char *)wifi_config.sta.ssid, CONFIG_WIFI_SSID,
            sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, CONFIG_WIFI_PASSWORD,
            sizeof(wifi_config.sta.password) - 1);

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG,
                        "WiFi set mode failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wifi_config), TAG,
                        "WiFi set config failed");

#ifdef CONFIG_WIFI_IP_STATIC
    ESP_RETURN_ON_ERROR(esp_netif_dhcpc_stop(s_wifi_netif), TAG,
                        "WiFi DHCP client stop failed");

    esp_netif_ip_info_t ip_info = { 0 };
    if (!parse_ip4(CONFIG_WIFI_STATIC_IP, &ip_info.ip) ||
        !parse_ip4(CONFIG_WIFI_STATIC_NETMASK, &ip_info.netmask) ||
        !parse_ip4(CONFIG_WIFI_STATIC_GATEWAY, &ip_info.gw)) {
        ESP_LOGE(TAG, "Invalid WiFi static IP config");
        return ESP_ERR_INVALID_ARG;
    }
    ESP_RETURN_ON_ERROR(esp_netif_set_ip_info(s_wifi_netif, &ip_info), TAG,
                        "Set WiFi static IP failed");
    ESP_LOGI(TAG, "WiFi static IP: " IPSTR, IP2STR(&ip_info.ip));
#else
    ESP_LOGI(TAG, "WiFi DHCP mode");
#endif

    /* Start WiFi (non-blocking — association happens in background) */
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "WiFi start failed");

    ESP_LOGI(TAG, "WiFi initialized (STA mode, SSID: %s)", CONFIG_WIFI_SSID);
    return ESP_OK;
}

#endif /* CONFIG_NET_WIFI */

/* ========================================================================== */
/*  Public API                                                                */
/* ========================================================================== */

esp_err_t net_init(void)
{
    /* Initialize TCP/IP stack and event loop */
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "TCP/IP init failed");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG,
                        "Event loop create failed");

    bool any_ok = false;

#if defined(CONFIG_NET_ETHERNET)
    if (ethernet_init() == ESP_OK) {
        any_ok = true;
    } else {
        ESP_LOGW(TAG, "Ethernet init failed (continuing without Ethernet)");
    }
#endif

#if defined(CONFIG_NET_WIFI)
    if (wifi_init() == ESP_OK) {
        any_ok = true;
    } else {
        ESP_LOGW(TAG, "WiFi init failed (continuing without WiFi)");
    }
#endif

#if !defined(CONFIG_NET_ETHERNET) && !defined(CONFIG_NET_WIFI)
    ESP_LOGW(TAG, "No network interface configured in Kconfig!");
#endif

    if (!any_ok) {
        ESP_LOGE(TAG, "All network interfaces failed to initialize");
        return ESP_FAIL;
    }

    return ESP_OK;
}

void net_get_local_ip(char *buf, size_t buflen)
{
    esp_netif_ip_info_t ip_info;

    /* Check WiFi first (primary on WiFi-capable boards) */
#if defined(CONFIG_NET_WIFI)
    if (s_wifi_connected && s_wifi_netif) {
        if (esp_netif_get_ip_info(s_wifi_netif, &ip_info) == ESP_OK &&
            ip_info.ip.addr != 0) {
            snprintf(buf, buflen, IPSTR, IP2STR(&ip_info.ip));
            return;
        }
    }
#endif

    /* Then Ethernet */
#if defined(CONFIG_NET_ETHERNET)
    if (s_eth_netif) {
        if (esp_netif_get_ip_info(s_eth_netif, &ip_info) == ESP_OK &&
            ip_info.ip.addr != 0) {
            snprintf(buf, buflen, IPSTR, IP2STR(&ip_info.ip));
            return;
        }
    }
#endif

    snprintf(buf, buflen, "0.0.0.0");
}

bool net_is_connected(void)
{
#if defined(CONFIG_NET_WIFI)
    if (s_wifi_connected) return true;
#endif
#if defined(CONFIG_NET_ETHERNET)
    if (s_eth_connected) return true;
#endif
    return false;
}
