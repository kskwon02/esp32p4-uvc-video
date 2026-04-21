/* bulk_streamer.h — USB vendor-class bulk MPEG-TS streamer public API
 *
 * Commands on EP 0x01 OUT:
 *   'P'                              — attach encoder, start TS stream on EP 0x81 IN
 *   'X'                              — stop streaming, detach
 *   '?'                              — one-line ASCII stats back on EP 0x81 IN
 *   'C' + bulk_config_t (packed LE)  — runtime reconfigure (encoder + ISP)
 *
 * The 'C' command structure uses sentinel values to mean "leave this knob alone":
 *   integer 0     for natural-0-means-default (bitrate, i_period, ccm[9],
 *                 gamma_y[16], h/m_coeff_x100, grad_ratio_x100, wb_*_x1000)
 *   integer 0xFF  for fields where 0 is a valid value (min_qp, max_qp,
 *                 sharpen thresholds, bf_level, enable flags)
 *   int8 -128     for isp_profile (so valid -1..5 remain usable)
 *
 * All multi-byte fields are little-endian (ESP32-P4 and x86 both native LE,
 * no byte-swapping needed on the wire).
 */
#pragma once
#include "esp_err.h"
#include <stdint.h>

/* Applied verbatim into the ISP control descriptors — see camera_pipeline.c */
typedef struct __attribute__((packed)) {
    /* ---- encoder (mild reconfigure: live VIDIOC_S_EXT_CTRLS if possible) ---- */
    uint32_t bitrate_bps;       /* 0 = keep */
    uint16_t i_period;          /* 0 = keep */
    uint8_t  min_qp;            /* 0xFF = keep (valid 0..51) */
    uint8_t  max_qp;            /* 0xFF = keep */

    /* ---- ISP preset selector (applies all-at-once when != -128) ---- */
    int8_t   isp_profile;       /* -128 = keep, -1 = NEUTRAL, 0..5 = calibrated */

    /* ---- ISP individual knobs — override applied AFTER preset ----
     * Each block has an enable byte (0xFF = keep block entirely; 0 = disable;
     * 1 = enable with the values that follow). When enable==1 and a value
     * field is a sentinel, that single value is kept from the prior state. */

    /* WB gains — units of 0.001 (1.234 → 1234) */
    uint8_t  wb_enable;             /* 0xFF = keep, 0 = off, 1 = on */
    uint16_t wb_red_gain_x1000;     /* 0 = keep (else gain = val/1000.0) */
    uint16_t wb_blue_gain_x1000;    /* 0 = keep */

    /* Color Correction Matrix — row-major 3×3, signed int16 × 0.001 */
    uint8_t  ccm_enable;            /* 0xFF = keep */
    int16_t  ccm_x1000[9];          /* all zero = keep */

    /* Gamma — 16 y-values (x fixed at {16,32,...,240,255}) */
    uint8_t  gamma_enable;          /* 0xFF = keep */
    uint8_t  gamma_y[16];           /* all zero = keep */

    /* Sharpen */
    uint8_t  sharpen_enable;        /* 0xFF = keep */
    uint8_t  sharpen_h_thresh;      /* 0xFF = keep */
    uint8_t  sharpen_l_thresh;      /* 0xFF = keep */
    uint16_t sharpen_h_coeff_x100;  /* 0 = keep (else val/100.0) */
    uint16_t sharpen_m_coeff_x100;  /* 0 = keep */

    /* BF (Bayer Filter) denoise */
    uint8_t  bf_enable;             /* 0xFF = keep */
    uint8_t  bf_level;              /* 0xFF = keep (valid 2..20) */

    /* Demosaic */
    uint8_t  demosaic_enable;           /* 0xFF = keep */
    uint16_t demosaic_grad_ratio_x100;  /* 0 = keep */

    /* Pipeline runtime knobs (previously reserved bytes) */
    uint8_t  target_fps;      /* 0 = keep, 1..30 = target fps (Bresenham frame-skip in pipeline task). Native sensor fps is 30. */
    uint8_t  crop_mode;       /* 0 = keep, 1=1920x1080 native, 2=1280x720, 3=960x540, 4=640x480 — software center-crop YUV420 + encoder bounce */
    uint8_t  reserved[1];     /* keeps struct at 65 bytes */
} bulk_config_t;

_Static_assert(sizeof(bulk_config_t) == 65, "bulk_config_t must be exactly 65 bytes");

esp_err_t bulk_streamer_init(void);
