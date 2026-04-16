/* mpegts_mux.h — MPEG-TS muxer for H.264 Annex-B access units
 *
 * Hardware-agnostic. No dynamic allocation. No ESP-IDF dependencies.
 * Caller supplies all buffers and timing (microseconds from any monotonic source).
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef struct {
    uint16_t pmt_pid;          /* 0x1000 */
    uint16_t video_pid;        /* 0x0100 */
    uint8_t  cc_pat;           /* continuity counter, 4-bit (wraps mod 16) */
    uint8_t  cc_pmt;
    uint8_t  cc_video;
    int64_t  last_psi_us;      /* -1 on init forces first emission */
    int64_t  last_pcr_us;
    int64_t  stream_start_us;  /* set on first frame; PTS/PCR are relative */
} mpegts_mux_t;

void mpegts_mux_init(mpegts_mux_t *m);

/*
 * Mux one H.264 access unit into TS packets.
 *
 * Writes into `out` (capacity `out_cap`), returns bytes written (0 on overflow).
 * Caller guarantees out_cap >= (au_len / 184 + 8) * 188 bytes.
 *
 * is_keyframe : AU starts with IDR NAL (type 5) — caller detects.
 * now_us      : monotonic microsecond timestamp at encode time.
 *
 * Scheduling:
 *   PSI (PAT+PMT) emitted when (now_us - last_psi_us) >= 100 ms OR keyframe.
 *   PCR emitted in AF when (now_us - last_pcr_us) >= 40 ms, or on first
 *   TS packet of any keyframe PES.
 */
size_t mpegts_mux_frame(mpegts_mux_t *m,
                        const uint8_t *h264_au, size_t au_len,
                        bool is_keyframe,
                        int64_t now_us,
                        uint8_t *out, size_t out_cap);
