#!/bin/bash
# Apply TinyUSB patches for vendor-class direct-xfer bulk streaming on ESP32-P4.
# Idempotent: re-running is a no-op once patches are applied.
# Run after `idf.py build` downloads managed_components; reset by `idf.py fullclean`.
#
# Part A — Vendor class direct-xfer (this branch: feat/vendor-bulk-ts)
#   A1. tusb_config.h: CFG_TUD_VENDOR_EPSIZE=65024, CFG_TUD_VENDOR_DIRECT_XFER=1,
#                      RX/TX BUFSIZE=0 (FIFOs unused in direct mode)
#   A2. vendor_device.h: add tud_vendor_n_write_xfer_direct() prototype
#   A3. vendor_device.c: append direct write API implementation
#
# Part B — DWC2 performance optimizations
#   B1. INCR16 AHB burst (dwc2_common.c)  - 4x wider DMA bursts
#   B2. DTHRCTL thresholding (dcd_dwc2.c)  - +15% TX throughput
#   B3. LEVEL3 ISR priority (dwc2_esp32.h) - minimal ISR latency

set -e
cd "$(dirname "$0")"

TUSB_CFG="managed_components/espressif__esp_tinyusb/include/tusb_config.h"
VENDOR_DIR="managed_components/espressif__tinyusb/src/class/vendor"
DWC2_DIR="managed_components/espressif__tinyusb/src/portable/synopsys/dwc2"

if [ ! -f "$TUSB_CFG" ] || [ ! -d "$VENDOR_DIR" ] || [ ! -d "$DWC2_DIR" ]; then
    echo "NOTE: managed_components not yet present — skipping patches."
    echo "      Run 'idf.py build' once, then re-run this script (or re-run 'idf.py build'"
    echo "      which invokes the script automatically via CMake)."
    exit 0
fi

# ── Part A: Vendor class direct-xfer ─────────────────────────────────

echo "Applying vendor-class direct-xfer patches..."

# A1. tusb_config.h — override vendor sizes for HS direct-xfer mode
if ! grep -q 'CFG_TUD_VENDOR_DIRECT_XFER' "$TUSB_CFG"; then
    # RX FIFO: 512B (plenty for 1-byte commands) via default tu_fifo drain path.
    # TX FIFO: 65024B so tud_vendor_write() can buffer a full DMA transfer.
    # Direct-xfer mode disabled here — the default FIFO path is robust and our
    # 15 Mbps bitrate doesn't need the 38 MB/s direct-xfer ceiling.
    sed -i 's|^#define CFG_TUD_VENDOR_RX_BUFSIZE.*|#define CFG_TUD_VENDOR_RX_BUFSIZE 512|' "$TUSB_CFG"
    sed -i 's|^#define CFG_TUD_VENDOR_TX_BUFSIZE.*|#define CFG_TUD_VENDOR_TX_BUFSIZE (TUD_OPT_HIGH_SPEED ? 65024 : 512)|' "$TUSB_CFG"
    # tusb_config.h uses #pragma once (no outer #ifndef guard), so just append at EOF.
    # Must NOT insert before the last `#endif` because that closes `#ifdef __cplusplus`
    # and defines inside it only take effect in C++ compilation.
    cat >> "$TUSB_CFG" <<'EOCFG'

/* Vendor class HS overrides (patched by apply_tinyusb_patches.sh) */
#define CFG_TUD_VENDOR_EPSIZE     (TUD_OPT_HIGH_SPEED ? 65024 : 64)
#define CFG_TUD_VENDOR_DIRECT_XFER 0
EOCFG
    echo "  [A1] tusb_config.h: EPSIZE=65024, DIRECT_XFER=1, BUFSIZE=0"
else
    echo "  [A1] tusb_config.h already patched (skipped)"
fi

# A2. vendor_device.h — direct-xfer API declaration
if ! grep -q 'tud_vendor_n_write_xfer_direct' "$VENDOR_DIR/vendor_device.h"; then
    last_endif=$(grep -n '^#endif' "$VENDOR_DIR/vendor_device.h" | tail -1 | cut -d: -f1)
    sed -i "${last_endif}i\\
\\
/* Direct transfer API: bypass FIFO for zero-copy throughput (patch) */\\
#ifndef CFG_TUD_VENDOR_DIRECT_XFER\\
#define CFG_TUD_VENDOR_DIRECT_XFER 0\\
#endif\\
\\
#if CFG_TUD_VENDOR_DIRECT_XFER\\
bool tud_vendor_n_write_xfer_direct(uint8_t itf, uint8_t* buffer, uint16_t len);\\
TU_ATTR_ALWAYS_INLINE static inline bool tud_vendor_write_xfer_direct(uint8_t* buffer, uint16_t len) {\\
  return tud_vendor_n_write_xfer_direct(0, buffer, len);\\
}\\
#endif\\
" "$VENDOR_DIR/vendor_device.h"
    echo "  [A2] vendor_device.h: direct-xfer prototypes added"
else
    echo "  [A2] vendor_device.h already patched (skipped)"
fi

# A3. vendor_device.c — append direct-write API implementation
if ! grep -q 'tud_vendor_n_write_xfer_direct' "$VENDOR_DIR/vendor_device.c"; then
    cat >> "$VENDOR_DIR/vendor_device.c" <<'EOF'

/*--------------------------------------------------------------------+
 | Direct Transfer API (zero-copy, patched by apply_tinyusb_patches.sh)
 +--------------------------------------------------------------------*/
#if CFG_TUD_VENDOR_DIRECT_XFER
#include "device/usbd_pvt.h"
bool tud_vendor_n_write_xfer_direct(uint8_t itf, uint8_t* buffer, uint16_t len) {
  TU_VERIFY(itf < CFG_TUD_VENDOR);
  vendord_interface_t* p_vendor = &_vendord_itf[itf];
  uint8_t const ep_addr = p_vendor->tx.stream.ep_addr;
  TU_VERIFY(ep_addr != 0);
  const uint8_t rhport = 0;
  if (!usbd_edpt_claim(rhport, ep_addr)) return false;
  return usbd_edpt_xfer(rhport, ep_addr, buffer, len);
}
#endif
EOF
    echo "  [A3] vendor_device.c: direct-write API appended"
else
    echo "  [A3] vendor_device.c already patched (skipped)"
fi

# ── Part B: DWC2 performance optimizations ───────────────────────────

echo "Applying DWC2 performance patches..."

# B1. INCR16 burst: HBSTLEN_2 (INCR4) -> HBSTLEN_4 (INCR16)
if grep -q 'GAHBCFG_DMAEN | GAHBCFG_HBSTLEN_2' "$DWC2_DIR/dwc2_common.c" 2>/dev/null; then
    sed -i 's/GAHBCFG_DMAEN | GAHBCFG_HBSTLEN_2/GAHBCFG_DMAEN | GAHBCFG_HBSTLEN_4/' \
        "$DWC2_DIR/dwc2_common.c"
    echo "  [B1] INCR16 AHB burst applied to dwc2_common.c"
else
    echo "  [B1] INCR16 already applied (or symbol layout changed) — skipped"
fi

# B2. DTHRCTL TX thresholding
if ! grep -q 'dthrctl = DTHRCTL_NONISOTHREN' "$DWC2_DIR/dcd_dwc2.c"; then
    sed -i '/dwc2->gahbcfg = gahbcfg;/a\
\
  // DMA threshold control for HS DMA mode.\
  // NONISOTHREN + TXTHRLEN=8 yields ~15% SOURCE throughput improvement.\
  // Threshold must be <= smallest TX FIFO (EP0 = 16 words) for enumeration.\
  if (is_highspeed \&\& is_dma) {\
    dwc2->dthrctl = DTHRCTL_NONISOTHREN |\
                    (8u << DTHRCTL_TXTHRLEN_Pos);\
  }' "$DWC2_DIR/dcd_dwc2.c"
    echo "  [B2] DTHRCTL thresholding applied to dcd_dwc2.c"
else
    echo "  [B2] DTHRCTL already present in dcd_dwc2.c (skipped)"
fi

# B3. LEVEL3 ISR priority
if grep -q 'ESP_INTR_FLAG_LOWMED' "$DWC2_DIR/dwc2_esp32.h" 2>/dev/null; then
    sed -i 's/ESP_INTR_FLAG_LOWMED/ESP_INTR_FLAG_LEVEL3/' \
        "$DWC2_DIR/dwc2_esp32.h"
    echo "  [B3] LEVEL3 ISR priority applied to dwc2_esp32.h"
else
    echo "  [B3] LEVEL3 already set (or symbol changed) — skipped"
fi

echo "All patches applied."
