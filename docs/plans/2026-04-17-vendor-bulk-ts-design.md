# Vendor-Class USB Bulk H.264 over MPEG-TS — Design

Date: 2026-04-17 · Branch: `feat/vendor-bulk-ts`

## Goal

Stream MIPI CSI video through the H.264 hardware encoder and out the ESP32-P4
USB HS port at maximum bulk throughput, wrapped in MPEG-TS so standard tools
(`ffplay`, `vlc`, `mpv`) can consume the stream directly. UVC is **replaced**
(not augmented) on this branch.

## Reference

Based on `esp32p4-usb-hs-experiments/usb-hs-bulk-speed-test` — the same
project proved 38.3 MB/s SOURCE and 38.4 MB/s SINK through TinyUSB vendor
class with direct-xfer mode + DWC2 tweaks.

## Topology

```
  OV5647 (MIPI CSI, 1920x1080 RAW10 30fps, Kconfig-pinned)
        ↓
   ISP (YUV420)
        ↓
   encoder_pipeline task (CPU0, prio 23)
        ↓
   H.264 Annex-B bytes
        ├── frame_consumer_t: rtsp (Ethernet, RTP)
        └── frame_consumer_t: bulk_streamer
                                 ↓
                            mpegts_mux_t
                                 ↓
                            65024-byte ping-pong (internal RAM)
                                 ↓
                            tud_vendor_write_xfer_direct → EP 0x81 IN
```

## Interfaces

- **USB**: one TinyUSB vendor class interface (class `0xFF`), two bulk
  endpoints. EP 0x01 OUT receives 1-byte commands; EP 0x81 IN pushes MPEG-TS.
- **Commands** (1 byte each, matches reference style):
  - `P` play — encoder_pipeline attach, start TS streaming
  - `X` stop — detach, stop streaming
  - `?` stats — firmware responds with one line on IN
- **Wire format**: MPEG-TS, 188-byte packets. PAT (PID 0x0000), PMT (PID 0x1000),
  video H.264 (PID 0x0100, stream_type 0x1B, stream_id 0xE0).
  PAT/PMT emitted every 100ms or on every keyframe; PCR every 40ms.

## New files

- `main/vendor_descriptors.h` — TinyUSB vendor descriptor (bulk IN+OUT, HS 512B packets)
- `main/bulk_streamer.c/.h` — command RX, ping-pong TX, integrates mpegts_mux
- `main/mpegts_mux.c/.h` — PAT/PMT/PES/TS packetizer
- `main/encoder_pipeline.c/.h` — free-running camera→H.264 task, consumer refcount
- `tools/bulk_ts_host.py` — pyusb host tool (play/save/info/stop)

## Modified files

- `main/app_main.c` — new init sequence (drop UVC phase)
- `main/rtsp_server.c/.h` — register as `frame_consumer_t` with encoder_pipeline
- `main/CMakeLists.txt`, `main/idf_component.yml` — drop UVC component,
  drop UVC source files, add new source files
- `sdkconfig.defaults` — drop `CONFIG_TINYUSB_VIDEO_STREAMING_IFS`, add
  `CONFIG_TINYUSB_VENDOR_ENABLED=y`, `CONFIG_TINYUSB_VENDOR_COUNT=1`
- `main/Kconfig.projbuild` — drop `UVC_*` sections; add `BULK_H264_*`
  (bitrate 15 Mbps default, GOP 30, QP 18-40)
- `apply_tinyusb_patches.sh` — extended to patch vendor class (direct xfer,
  EPSIZE=65024) alongside existing DWC2 perf patches

## Removed files (delete from worktree)

- `main/uvc_descriptors.h`
- `main/uvc_streaming.c/.h`
- `main/uvc_controls.c/.h`
- `main/uvc_frame_config.h` (if present as separate file)
- `components/usb_device_uvc/` (if present)

## Critical Constraints

1. **Cache coherency**: no app-level `esp_cache_msync` on H.264 encoder output
   (driver handles it). Ping-pong TX buffers live in *internal RAM* to avoid
   PSRAM cache sync on every bulk submit.
2. **ISR safety**: `tud_vendor_rx_cb` runs in ISR context — command handling
   stays IRAM_ATTR, no `ESP_LOGI`/`snprintf`, no heap alloc.
3. **IN DMA from ISR is broken on DWC2/ESP32-P4**: per reference findings,
   TX completion interrupts never fire when DMA was kicked from ISR. Keep TX
   chaining in task context (`tud_vendor_tx_cb`).
4. **Encoder params**: call `encoder_*` fields (h264_i_period, h264_bitrate,
   h264_min_qp, h264_max_qp) *before* `encoder_start()`. The RTSP module
   already does this; bulk_streamer/encoder_pipeline follow the same pattern.
5. **OV5647 is Kconfig-pinned at 1920×1080 RAW10 30fps** — no crop path
   needed on bulk; encoder feeds sensor-native resolution directly.

## Host-side usage

```bash
./tools/bulk_ts_host.py play | ffplay -fflags nobuffer -flags low_delay -f mpegts -i -
./tools/bulk_ts_host.py save capture.ts
./tools/bulk_ts_host.py info
./tools/bulk_ts_host.py stop
```

## Build flow

```bash
cd /home/rax/exp/esp32/p4/esp-video-uvc-bulk
source ~/esp/v5.5.1/esp-idf/export.sh
idf.py set-target esp32p4
idf.py build        # downloads managed_components; post-build applies patches
idf.py build        # rebuilds with patches applied
idf.py -p /dev/ttyACM0 flash monitor
```

The `apply_tinyusb_patches.sh` script is idempotent (grep-based markers).
CMake invokes it automatically at configure time whenever managed_components
is present.

## Out of scope

- Multi-client vendor interface (single reader only — matches reference)
- Audio track in TS (no audio source on this board)
- UVC controls (PU brightness, contrast, etc.) — removed with UVC
- MJPEG / UYVY formats — H.264 only on bulk path
- Runtime bitrate changes (Kconfig at build time only)
