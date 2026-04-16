/* vendor_descriptors.h — USB descriptor configuration for bulk MPEG-TS streamer
 *
 * This project uses the esp_tinyusb default descriptor path driven by Kconfig.
 * No C descriptor arrays are needed here — TinyUSB reads the descriptor shape
 * from sdkconfig at build time when all fields in tinyusb_config_t are NULL.
 *
 * Required sdkconfig.defaults entries (already set):
 *   CONFIG_TINYUSB_VENDOR_ENABLED=y
 *   CONFIG_TINYUSB_VENDOR_COUNT=1
 *   CONFIG_TINYUSB_DESC_USE_ESPRESSIF_VID=n   (use BULK_VID below)
 *   CONFIG_TINYUSB_DESC_CUSTOM_VID=0x303A
 *   CONFIG_TINYUSB_DESC_CUSTOM_PID=0x4000
 *   CONFIG_TINYUSB_DESC_MANUFACTURER_STRING="Espressif"
 *   CONFIG_TINYUSB_DESC_PRODUCT_STRING="ESP32-P4 Bulk TS"
 *   CONFIG_TINYUSB_DESC_SERIAL_STRING="000001"
 *
 * Resulting descriptor shape (for reference / host tool documentation):
 *
 *   Device descriptor:
 *     idVendor   = 0x303A
 *     idProduct  = 0x4000
 *     bcdUSB     = 0x0200  (USB 2.0)
 *     bDeviceClass    = 0xFF  (Vendor-specific)
 *     bDeviceSubClass = 0xFF
 *     bDeviceProtocol = 0xFF
 *
 *   Configuration descriptor:
 *     bNumInterfaces = 1
 *     bmAttributes   = 0x80  (bus-powered)
 *     bMaxPower      = 250   (500 mA)
 *
 *   Interface 0 — Vendor class:
 *     bInterfaceClass    = 0xFF
 *     bInterfaceSubClass = 0x00
 *     bInterfaceProtocol = 0x00
 *
 *   Endpoint 0x01 OUT — bulk, wMaxPacketSize=512 (HS)
 *     Commands from host: 'P'=play, 'X'=stop, '?'=stats
 *
 *   Endpoint 0x81 IN  — bulk, wMaxPacketSize=512 (HS)
 *     MPEG-TS stream (188-byte packets, 65024-byte DMA transfers)
 *
 * Host-side identification:
 *   lsusb: "303a:4000 Espressif ESP32-P4 Bulk TS"
 *   udev rule example:
 *     SUBSYSTEM=="usb", ATTR{idVendor}=="303a", ATTR{idProduct}=="4000", MODE="0666"
 */

#pragma once

/* USB VID:PID — must match CONFIG_TINYUSB_DESC_CUSTOM_VID/PID in sdkconfig */
#define BULK_VID  0x303A
#define BULK_PID  0x4000

/* Endpoint addresses */
#define BULK_EP_OUT  0x01   /* OUT: host->device commands */
#define BULK_EP_IN   0x81   /* IN:  device->host MPEG-TS data */
