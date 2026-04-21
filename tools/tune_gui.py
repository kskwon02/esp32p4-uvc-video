#!/usr/bin/env python3
"""
tune_gui.py — PyQt6 perceptual-quality tuning UI for the ESP32-P4 bulk
MPEG-TS H.264 streamer.

Owns USB interface 0 (claim is exclusive), does three things at once:
  1. Streams MPEG-TS from EP 0x81 IN on a worker thread and pipes to an
     external ffplay subprocess (child stdin = PIPE).
  2. Sends 'C' + packed bulk_config_t on EP 0x01 OUT when controls change
     (200 ms debounce so sliders don't flood the bus).
  3. Reports live RX rate + drop/stall counters via a status bar.

Cannot run simultaneously with tools/bulk_ts_client — the interface claim
is exclusive. Close other consumers before starting this GUI.

Deps: PyQt6, pyusb (libusb-1.0).  Install:  pip install PyQt6 pyusb

Wire format: see main/bulk_streamer.h — struct bulk_config_t, 65 bytes,
little-endian, sentinel values for "keep current".
"""

import argparse
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

try:
    import usb.core
    import usb.util
except ImportError:
    print("ERROR: pyusb not installed. Run: pip install pyusb", file=sys.stderr)
    sys.exit(1)

try:
    from PyQt6.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize, QMutex
    from PyQt6.QtGui import QAction, QFont, QPalette, QColor, QDoubleValidator, QTextCursor, QPixmap
    from PyQt6.QtWidgets import (
        QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
        QGridLayout, QFormLayout, QLabel, QSlider, QSpinBox, QDoubleSpinBox,
        QCheckBox, QComboBox, QGroupBox, QPushButton, QTabWidget, QStatusBar,
        QLineEdit, QMessageBox, QSizePolicy, QPlainTextEdit, QDockWidget, QToolButton,
        QButtonGroup,
    )
except ImportError:
    print("ERROR: PyQt6 not installed. Run: pip install PyQt6", file=sys.stderr)
    sys.exit(1)

try:
    import serial   # for /dev/ttyACM log tail
except ImportError:
    serial = None   # log view will be disabled


# ---------------------------------------------------------------------------
# Protocol — must match main/bulk_streamer.h bulk_config_t (65 bytes, LE)
# ---------------------------------------------------------------------------

VID, PID   = 0x303A, 0x4020
EP_OUT     = 0x01
EP_IN      = 0x81
READ_CHUNK = 65024

BULK_CONFIG_FMT = (
    "<"        # little-endian, no alignment
    "I"        # bitrate_bps           u32
    "H"        # i_period              u16
    "BB"       # min_qp, max_qp        u8 u8
    "b"        # isp_profile           i8
    "B"        # wb_enable             u8
    "HH"       # wb_red_gain_x1000, wb_blue_gain_x1000   u16 u16
    "B"        # ccm_enable            u8
    "9h"       # ccm_x1000[9]          i16[9]
    "B"        # gamma_enable          u8
    "16B"      # gamma_y[16]           u8[16]
    "B"        # sharpen_enable        u8
    "BB"       # sharpen_h_thresh, sharpen_l_thresh      u8 u8
    "HH"       # sharpen_h_coeff_x100, sharpen_m_coeff_x100  u16 u16
    "B"        # bf_enable             u8
    "B"        # bf_level              u8
    "B"        # demosaic_enable       u8
    "H"        # demosaic_grad_ratio_x100  u16
    "3B"       # reserved[3]           u8[3]
)
BULK_CONFIG_SIZE = struct.calcsize(BULK_CONFIG_FMT)
assert BULK_CONFIG_SIZE == 65, f"struct size {BULK_CONFIG_SIZE}, expected 65"

# Sentinels — match the #defines in bulk_streamer.h comments
KEEP_U8   = 0xFF
KEEP_I8   = -128
KEEP_U16  = 0
KEEP_U32  = 0

ISP_PROFILES = [
    ("Neutral (driver defaults)",  -1),
    ("Tungsten  (2873K)",           0),
    ("Indoor-Warm (3725K)",         1),
    ("Fluorescent (5095K)",         2),
    ("Daylight  (6015K)",           3),
    ("Cloudy    (6865K)",           4),
    ("Shade     (7600K)",           5),
]

# Resolution modes mirror the OV5647 sensor register tables and the
# s_resolutions[] table in main/encoder_pipeline.c. Each entry is a distinct
# sensor mode with its own native fps and pixel depth — selected at runtime
# via VIDIOC_S_FMT. Kconfig flags in sdkconfig.defaults must compile each
# entry in. If a mode is rejected by the ISP/CSI driver, firmware falls
# back to 1920x1080 automatically (watch UART log for "fallback to native").
#
# (display_name, wire_mode_id, native_fps)
RESOLUTION_MODES = [
    ("1920x1080 @ 30fps (RAW10)",           1, 30),
    ("1280x960  @ 45fps (RAW10 binning)",   2, 45),
    ("800x800   @ 50fps (RAW8 square)",     3, 50),
    ("800x640   @ 50fps (RAW8)",            4, 50),
    ("800x1280  @ 50fps (RAW8 portrait)",   5, 50),
]

# Default sRGB-ish gamma curve — matches the firmware preset for comparison
SRGB_Y = [72, 99, 119, 136, 151, 164, 175, 186,
          197, 206, 215, 224, 232, 240, 248, 255]


# ---------------------------------------------------------------------------
# Config data class — holds the "next to send" config; each knob stores
# either a real value or a KEEP_* sentinel so partial updates work.
# ---------------------------------------------------------------------------

@dataclass
class Config:
    # encoder
    bitrate_bps:  int = KEEP_U32
    i_period:     int = KEEP_U16
    min_qp:       int = KEEP_U8
    max_qp:       int = KEEP_U8

    # ISP preset
    isp_profile:  int = KEEP_I8

    # WB
    wb_enable:    int = KEEP_U8
    wb_red_x1000:  int = KEEP_U16
    wb_blue_x1000: int = KEEP_U16

    # CCM
    ccm_enable:   int = KEEP_U8
    ccm_x1000:    list = field(default_factory=lambda: [0] * 9)

    # Gamma
    gamma_enable: int = KEEP_U8
    gamma_y:      list = field(default_factory=lambda: [0] * 16)

    # Sharpen
    sharpen_enable:   int = KEEP_U8
    sharpen_h_thresh: int = KEEP_U8
    sharpen_l_thresh: int = KEEP_U8
    sharpen_h_coeff_x100: int = KEEP_U16
    sharpen_m_coeff_x100: int = KEEP_U16

    # BF
    bf_enable: int = KEEP_U8
    bf_level:  int = KEEP_U8

    # Demosaic
    demosaic_enable: int = KEEP_U8
    demosaic_grad_x100: int = KEEP_U16

    # Tier B: pipeline runtime (repurposed reserved bytes, same 65-byte struct)
    target_fps: int = 0   # 0 = keep, 1..30 = target fps
    crop_mode:  int = 0   # 0 = keep, 1=1920x1080, 2=1280x720, 3=960x540, 4=640x480

    def pack(self) -> bytes:
        return struct.pack(
            BULK_CONFIG_FMT,
            self.bitrate_bps, self.i_period, self.min_qp, self.max_qp,
            self.isp_profile,
            self.wb_enable, self.wb_red_x1000, self.wb_blue_x1000,
            self.ccm_enable, *self.ccm_x1000,
            self.gamma_enable, *self.gamma_y,
            self.sharpen_enable, self.sharpen_h_thresh, self.sharpen_l_thresh,
            self.sharpen_h_coeff_x100, self.sharpen_m_coeff_x100,
            self.bf_enable, self.bf_level,
            self.demosaic_enable, self.demosaic_grad_x100,
            self.target_fps, self.crop_mode, 0,   # target_fps, crop_mode, reserved[1]
        )

    def clear(self):
        """Reset all fields to 'keep' sentinels after a successful send
        so the next send only carries what the user just changed."""
        self.__init__()


# ---------------------------------------------------------------------------
# USB owner — pyusb handle + serialized TX/RX (TX from GUI, RX from thread)
# ---------------------------------------------------------------------------

class UsbLink:
    def __init__(self):
        self.dev = None
        self.kernel_was_attached = False
        self.tx_lock = threading.Lock()   # serialize writes to EP_OUT

    def open(self):
        self.dev = usb.core.find(idVendor=VID, idProduct=PID)
        if self.dev is None:
            raise RuntimeError(f"device {VID:04x}:{PID:04x} not found")
        try:
            self.dev.set_configuration()
        except usb.core.USBError:
            pass
        if self.dev.is_kernel_driver_active(0):
            self.dev.detach_kernel_driver(0)
            self.kernel_was_attached = True
        usb.util.claim_interface(self.dev, 0)

    def close(self):
        if self.dev is None:
            return
        try:
            usb.util.release_interface(self.dev, 0)
        except Exception:
            pass
        if self.kernel_was_attached:
            try: self.dev.attach_kernel_driver(0)
            except Exception: pass
        usb.util.dispose_resources(self.dev)
        self.dev = None

    def send_cmd(self, cmd: bytes):
        with self.tx_lock:
            self.dev.write(EP_OUT, cmd, timeout=2000)

    def read_stream(self, n: int = READ_CHUNK, timeout: int = 200) -> bytes:
        # Reads don't need the lock (endpoint-level serialization is libusb's job)
        return bytes(self.dev.read(EP_IN, n, timeout=timeout))


# ---------------------------------------------------------------------------
# Streaming worker — pulls EP_IN bytes, pipes to ffplay, counts bytes
# ---------------------------------------------------------------------------

def count_frames_in_ts(data: bytes) -> int:
    """Count new-frame markers in an MPEG-TS chunk.

    Scans each 188-byte TS packet: sync byte 0x47 at offset 0, then byte 1
    carries the `payload_unit_start_indicator` (bit 6) and the top 5 bits
    of the 13-bit PID. Byte 2 is the low 8 bits of PID. When PUSI=1 on our
    video PID (0x0100) the packet starts a new PES — and we emit one PES
    per H.264 access unit, so that's one frame.

    Tolerates byte-stream misalignment: if we don't see 0x47 at the
    expected offset, advance one byte and retry (happens rarely but TS
    is designed to resync).
    """
    n = len(data)
    cnt = 0
    i = 0
    while i + 2 < n:
        if data[i] != 0x47:
            i += 1
            continue
        pusi = (data[i + 1] >> 6) & 1
        pid  = ((data[i + 1] & 0x1F) << 8) | data[i + 2]
        if pusi and pid == 0x0100:
            cnt += 1
        i += 188
    return cnt


TS_PKT_SIZE   = 188
UDP_PKTS_PER_DATAGRAM = 7            # 7 × 188 = 1316 B, fits in a 1500 MTU
UDP_DATAGRAM_SIZE = UDP_PKTS_PER_DATAGRAM * TS_PKT_SIZE


class StreamWorker(QThread):
    """Reads EP_IN and forwards MPEG-TS to a UDP endpoint.

    Playback: `ffplay -fflags nobuffer -f mpegts udp://HOST:PORT`

    The firmware's ring buffer is not TS-packet-aligned (4 MB mod 188 ≠ 0),
    so each USB read may start mid-packet. We sync onto the first 0x47
    sync byte once, then emit 1316-byte UDP datagrams (7 aligned TS packets
    each) — the standard for MPEG-TS-over-UDP.
    """
    rx_rate  = pyqtSignal(float)       # Mbps, emitted ~1 Hz
    fps      = pyqtSignal(float)       # delivered fps, emitted ~1 Hz
    total_rx = pyqtSignal(int, int)    # (total_bytes, total_frames) cumulative
    log_line = pyqtSignal(str)         # status messages for the activity console

    def __init__(self, link: UsbLink, udp_host: str, udp_port: int):
        super().__init__()
        self.link = link
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.running = False
        self.total_bytes  = 0
        self.total_frames = 0
        # Rolling TS buffer for snapshots — last ~4s at 8 Mbps = 4 MB.
        # Written by the worker thread, read by the GUI thread under snap_lock.
        self.snap_lock = threading.Lock()
        self.snapshot_buf = bytearray()
        self.snapshot_max = 4 * 1024 * 1024

    def save_snapshot(self, out_jpg_path: str) -> bool:
        """Dump current rolling buffer and spawn ffmpeg to extract one JPEG.

        Non-blocking: returns True as soon as ffmpeg is launched (the JPEG
        appears on disk ~1s later). Returns False if the buffer is empty.
        """
        with self.snap_lock:
            if not self.snapshot_buf:
                return False
            data = bytes(self.snapshot_buf)
        tmp_ts = f"/tmp/_snap_{os.getpid()}_{int(time.time()*1000)}.ts"
        try:
            with open(tmp_ts, "wb") as f:
                f.write(data)
        except OSError:
            return False
        # ffmpeg picks the first decodable frame (IDR-gated); -vframes 1 stops after one.
        subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error",
             "-probesize", "10000000", "-analyzeduration", "1000000",
             "-i", tmp_ts, "-vframes", "1", "-vcodec", "mjpeg",
             "-f", "image2", out_jpg_path],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        # Clean up the temp .ts after ffmpeg has had time to finish.
        def _cleanup():
            time.sleep(5)
            try: os.unlink(tmp_ts)
            except OSError: pass
        threading.Thread(target=_cleanup, daemon=True).start()
        return True

    def _find_sync(self, buf: bytearray) -> int:
        """Return offset of first 0x47 byte that has another 0x47 at +188.
        Returns -1 if not enough data to decide."""
        if len(buf) < 2 * TS_PKT_SIZE:
            return -1
        # Only search within one TS packet's range — if no sync in 188
        # consecutive bytes, keep buffering.
        for off in range(min(TS_PKT_SIZE, len(buf) - TS_PKT_SIZE)):
            if buf[off] == 0x47 and buf[off + TS_PKT_SIZE] == 0x47:
                return off
        return -1

    def run(self):
        self.running = True
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        target = (self.udp_host, self.udp_port)

        try:
            self.link.send_cmd(b'P')
            self.log_line.emit(f"→ Sent 'P' — streaming MPEG-TS to udp://{self.udp_host}:{self.udp_port}")
        except Exception as e:
            self.log_line.emit(f"✗ send 'P' failed: {e}")
            return

        buf = bytearray()
        synced = False
        last_t, last_bytes, last_frames = time.time(), 0, 0

        while self.running:
            try:
                data = self.link.read_stream()
            except usb.core.USBError as e:
                if e.errno == 110:   # timeout — normal idle
                    continue
                if e.errno == 19:    # ENODEV
                    self.log_line.emit("✗ USB device removed")
                    break
                continue

            if data:
                self.total_bytes  += len(data)
                self.total_frames += count_frames_in_ts(data)
                buf.extend(data)
                # Maintain rolling snapshot buffer (keep last snapshot_max bytes).
                with self.snap_lock:
                    self.snapshot_buf.extend(data)
                    if len(self.snapshot_buf) > self.snapshot_max:
                        del self.snapshot_buf[:-self.snapshot_max]

                if not synced:
                    off = self._find_sync(buf)
                    if off >= 0:
                        if off > 0:
                            del buf[:off]
                        synced = True
                        self.log_line.emit(f"  ✓ TS sync found (dropped {off} pre-sync bytes)")

                if synced:
                    while len(buf) >= UDP_DATAGRAM_SIZE:
                        try:
                            sock.sendto(bytes(buf[:UDP_DATAGRAM_SIZE]), target)
                        except OSError as e:
                            self.log_line.emit(f"✗ UDP send failed: {e}")
                            self.running = False
                            break
                        del buf[:UDP_DATAGRAM_SIZE]

            now = time.time()
            dt = now - last_t
            if dt >= 1.0:
                mbps = (self.total_bytes  - last_bytes)  * 8 / dt / 1e6
                fps  = (self.total_frames - last_frames) / dt
                self.rx_rate.emit(mbps)
                self.fps.emit(fps)
                self.total_rx.emit(self.total_bytes, self.total_frames)
                last_t, last_bytes, last_frames = now, self.total_bytes, self.total_frames

        try:
            self.link.send_cmd(b'X')
            self.log_line.emit("→ Sent 'X' — device streaming stopped")
        except Exception:
            pass
        sock.close()

    def stop(self):
        self.running = False


class LogWorker(QThread):
    """Tails the ESP32 UART log (/dev/ttyACM*) and emits one signal per line.

    This is a *separate* USB device (JTAG/serial, 303a:1001) from the bulk
    streamer (303a:4020), so it runs alongside the main USB link without
    any endpoint-claim conflict. If pyserial isn't installed or the port
    can't be opened (wrong path / permission), the worker emits one error
    line and exits; the GUI keeps running.
    """
    line = pyqtSignal(str)

    def __init__(self, port: str = "/dev/ttyACM2", baud: int = 115200):
        super().__init__()
        self.port = port
        self.baud = baud
        self.running = False

    def run(self):
        if serial is None:
            self.line.emit("[log] pyserial not installed; console log disabled.")
            return
        try:
            s = serial.Serial(self.port, self.baud, timeout=0.2)
        except Exception as e:
            self.line.emit(f"[log] cannot open {self.port}: {e}")
            return
        self.running = True
        buf = b""
        while self.running:
            try:
                d = s.read(4096)
            except serial.SerialException as e:
                self.line.emit(f"[log] read error: {e}")
                break
            if not d:
                continue
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                try:
                    self.line.emit(ln.decode("ascii", errors="replace").rstrip("\r"))
                except Exception:
                    pass
        try: s.close()
        except Exception: pass

    def stop(self):
        self.running = False


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class MainWindow(QMainWindow):
    DEBOUNCE_MS = 80

    def __init__(self, link: UsbLink, uart_port: str = "/dev/ttyACM2",
                 udp_host: str = "127.0.0.1", udp_port: int = 5004):
        super().__init__()
        self.link = link
        self.uart_port = uart_port
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.pending = Config()
        self.stream: Optional[StreamWorker] = None
        self.logger: Optional[LogWorker] = None

        # "Current effective" values that live on the device — we mirror what
        # we last sent so the stats panel can show the target bitrate / QP /
        # GOP even though no wire-level readback exists.
        self.eff = {
            "bitrate_bps": 15_000_000,
            "i_period":    30,
            "min_qp":      18,
            "max_qp":      40,
            "isp_profile": -1,
        }

        self.setWindowTitle("ESP32-P4 Bulk H.264 — Perceptual Tuner")
        self.resize(QSize(820, 960))

        self.debounce = QTimer(self)
        self.debounce.setSingleShot(True)
        self.debounce.timeout.connect(self._flush_pending)

        self._build_ui()
        self._build_statusbar()
        self._build_log_dock()
        self._refresh_effective_stats()
        self._start_logger()

    # ---- UI construction ---------------------------------------------------

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)

        # Top: ffplay launcher + preset + apply
        top = QHBoxLayout()
        self.btn_ffplay = QPushButton("▶  Start streaming")
        self.btn_ffplay.clicked.connect(self._toggle_stream)
        top.addWidget(self.btn_ffplay, 2)

        top.addWidget(QLabel("ISP preset:"))
        self.cmb_profile = QComboBox()
        for name, idx in ISP_PROFILES:
            self.cmb_profile.addItem(name, idx)
        self.cmb_profile.setCurrentIndex(0)     # Neutral
        self.cmb_profile.currentIndexChanged.connect(self._on_profile_changed)
        top.addWidget(self.cmb_profile, 2)

        self.btn_apply_now = QPushButton("Apply")
        self.btn_apply_now.clicked.connect(self._flush_pending)
        top.addWidget(self.btn_apply_now, 0)
        outer.addLayout(top)

        # Live stats panel — always visible above the tabs.
        stats_grp = QGroupBox("Live Stream Stats")
        sg = QGridLayout(stats_grp)
        sg.setHorizontalSpacing(18)

        def _stat(initial: str = "—") -> QLabel:
            l = QLabel(initial)
            f = l.font(); f.setPointSize(f.pointSize() + 2); f.setBold(True); l.setFont(f)
            l.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            return l

        self.lbl_stat_state   = _stat("IDLE")
        self.lbl_stat_rx      = _stat("0.00 Mbps")
        self.lbl_stat_fps     = _stat("0.0 fps")
        self.lbl_stat_frames  = _stat("0 frames")
        self.lbl_stat_bytes   = _stat("0 B")
        self.lbl_stat_target  = _stat("15.0 Mbps @ GOP 30")
        self.lbl_stat_qp      = _stat("QP [18–40]")
        self.lbl_stat_isp     = _stat("Neutral")

        # Two rows × four columns: label above each value
        items = [
            ("State",          self.lbl_stat_state),
            ("RX rate",        self.lbl_stat_rx),
            ("Delivered fps",  self.lbl_stat_fps),
            ("Frames",         self.lbl_stat_frames),
            ("Bytes",          self.lbl_stat_bytes),
            ("Target bitrate", self.lbl_stat_target),
            ("QP range",       self.lbl_stat_qp),
            ("ISP",            self.lbl_stat_isp),
        ]
        for i, (name, w) in enumerate(items):
            col, row = i % 4, (i // 4) * 2
            cap = QLabel(name); cap.setStyleSheet("color: gray; font-size: 10px;")
            sg.addWidget(cap, row,     col)
            sg.addWidget(w,   row + 1, col)
        outer.addWidget(stats_grp)

        # Config activity console
        act_grp = QGroupBox("Config Activity Log")
        act_lay = QVBoxLayout(act_grp)
        self.act_view = QPlainTextEdit()
        self.act_view.setReadOnly(True)
        self.act_view.setMaximumBlockCount(500)
        self.act_view.setFixedHeight(110)
        mono = QFont("Monospace"); mono.setStyleHint(QFont.StyleHint.TypeWriter); mono.setPointSize(9)
        self.act_view.setFont(mono)
        self.act_view.setStyleSheet("background:#0a0a0a; color:#ccffcc;")
        act_lay.addWidget(self.act_view)
        outer.addWidget(act_grp)

        # Tabs
        tabs = QTabWidget()
        tabs.addTab(self._build_encoder_tab(),   "Encoder")
        tabs.addTab(self._build_color_tab(),     "Color (WB / CCM / Gamma)")
        tabs.addTab(self._build_filters_tab(),   "Filters (Sharpen / BF / Demosaic)")
        tabs.addTab(self._build_snapshots_tab(), "Snapshots (F1-F5)")
        outer.addWidget(tabs, 1)

    def _build_encoder_tab(self) -> QWidget:
        w = QWidget()
        lay = QFormLayout(w)

        self.sl_bitrate, self.lbl_bitrate = self._slider_int(500_000, 25_000_000, 3_000_000, "Mbps", scale=1e-6, decimals=1)
        self.sl_bitrate.valueChanged.connect(lambda v: self._set_field("bitrate_bps", int(v)))
        lay.addRow("Bitrate:",          self._pair(self.sl_bitrate, self.lbl_bitrate))

        # Resolution — ISP-native negotiation (VIDIOC_S_FMT); changes bounce encoder.
        # Default is 800x800 RAW8 50fps (mode 3), matching firmware cold-boot state.
        self.cmb_resolution = QComboBox()
        for name, mode, _fps in RESOLUTION_MODES:
            self.cmb_resolution.addItem(name, mode)
        self.cmb_resolution.setCurrentIndex(2)   # 800x800 default
        self.cmb_resolution.currentIndexChanged.connect(self._on_resolution_changed)
        lay.addRow("Resolution:",       self.cmb_resolution)

        # Target FPS range spans all modes (max is 50 on RAW8 modes). The
        # spinbox max is clamped to the selected resolution's native fps by
        # _on_resolution_changed so the user can't ask for an impossible rate.
        self.sp_fps = QSpinBox(); self.sp_fps.setRange(1, 50); self.sp_fps.setValue(25); self.sp_fps.setMaximum(50)
        self.sp_fps.setSuffix(" fps")
        self.sp_fps.valueChanged.connect(lambda v: self._set_field("target_fps", v))
        lay.addRow("Target FPS:",       self.sp_fps)

        self.sp_gop = QSpinBox(); self.sp_gop.setRange(1, 120); self.sp_gop.setValue(30)
        self.sp_gop.valueChanged.connect(lambda v: self._set_field("i_period", v))
        lay.addRow("GOP (I-period):",   self.sp_gop)

        self.sl_min_qp, self.lbl_min_qp = self._slider_int(1, 51, 18, "")
        self.sl_min_qp.valueChanged.connect(self._on_min_qp_changed)
        lay.addRow("Min QP:",           self._pair(self.sl_min_qp, self.lbl_min_qp))

        self.sl_max_qp, self.lbl_max_qp = self._slider_int(1, 51, 40, "")
        self.sl_max_qp.valueChanged.connect(self._on_max_qp_changed)
        lay.addRow("Max QP:",           self._pair(self.sl_max_qp, self.lbl_max_qp))

        return w

    def _build_color_tab(self) -> QWidget:
        w = QWidget()
        outer = QVBoxLayout(w)

        # WB
        wb_grp = QGroupBox("White Balance")
        wb_lay = QFormLayout(wb_grp)
        self.cb_wb = QCheckBox("Enable"); self.cb_wb.setChecked(True)
        self.cb_wb.toggled.connect(lambda on: self._set_field("wb_enable", 1 if on else 0))
        wb_lay.addRow(self.cb_wb)
        self.sp_wb_r = QDoubleSpinBox(); self.sp_wb_r.setRange(0.100, 8.000); self.sp_wb_r.setSingleStep(0.01); self.sp_wb_r.setDecimals(3); self.sp_wb_r.setValue(1.000)
        self.sp_wb_r.valueChanged.connect(lambda v: self._set_field("wb_red_x1000", int(v * 1000)))
        wb_lay.addRow("Red gain:",  self.sp_wb_r)
        self.sp_wb_b = QDoubleSpinBox(); self.sp_wb_b.setRange(0.100, 8.000); self.sp_wb_b.setSingleStep(0.01); self.sp_wb_b.setDecimals(3); self.sp_wb_b.setValue(1.000)
        self.sp_wb_b.valueChanged.connect(lambda v: self._set_field("wb_blue_x1000", int(v * 1000)))
        wb_lay.addRow("Blue gain:", self.sp_wb_b)
        outer.addWidget(wb_grp)

        # CCM 3x3
        ccm_grp = QGroupBox("Color Correction Matrix (3×3, row-major)")
        ccm_lay = QGridLayout(ccm_grp)
        self.cb_ccm = QCheckBox("Enable"); self.cb_ccm.setChecked(True)
        self.cb_ccm.toggled.connect(lambda on: self._set_field("ccm_enable", 1 if on else 0))
        ccm_lay.addWidget(self.cb_ccm, 0, 0, 1, 3)
        self.ccm_cells: list[QDoubleSpinBox] = []
        for i in range(3):
            for j in range(3):
                sp = QDoubleSpinBox()
                sp.setRange(-4.000, 4.000); sp.setSingleStep(0.01); sp.setDecimals(3)
                sp.setValue(1.0 if i == j else 0.0)     # identity
                idx = i * 3 + j
                sp.valueChanged.connect(lambda v, k=idx: self._set_ccm_cell(k, v))
                ccm_lay.addWidget(sp, 1 + i, j)
                self.ccm_cells.append(sp)
        btn_identity = QPushButton("Load identity"); btn_identity.clicked.connect(self._ccm_identity)
        ccm_lay.addWidget(btn_identity, 4, 0, 1, 3)
        outer.addWidget(ccm_grp)

        # Gamma
        g_grp = QGroupBox("Gamma (16-point curve, x = 16,32,...,240,255)")
        g_lay = QFormLayout(g_grp)
        self.cb_gamma = QCheckBox("Enable"); self.cb_gamma.setChecked(False)
        self.cb_gamma.toggled.connect(lambda on: self._set_field("gamma_enable", 1 if on else 0))
        g_lay.addRow(self.cb_gamma)
        self.cmb_gamma_preset = QComboBox()
        self.cmb_gamma_preset.addItem("Linear (identity)",       "linear")
        self.cmb_gamma_preset.addItem("sRGB-ish (~2.2)",          "srgb")
        self.cmb_gamma_preset.addItem("Custom y values…",        "custom")
        self.cmb_gamma_preset.currentIndexChanged.connect(self._on_gamma_preset)
        g_lay.addRow("Preset:", self.cmb_gamma_preset)
        self.ed_gamma_y = QLineEdit()
        self.ed_gamma_y.setPlaceholderText("16 comma-separated y values (0-255)")
        self.ed_gamma_y.setText(",".join(str(v) for v in SRGB_Y))
        self.ed_gamma_y.editingFinished.connect(self._on_gamma_text)
        g_lay.addRow("Custom y:", self.ed_gamma_y)
        outer.addWidget(g_grp)

        outer.addStretch(1)
        return w

    def _build_filters_tab(self) -> QWidget:
        w = QWidget()
        outer = QVBoxLayout(w)

        # Sharpen
        sh_grp = QGroupBox("Sharpening")
        sh_lay = QFormLayout(sh_grp)
        self.cb_sharpen = QCheckBox("Enable"); self.cb_sharpen.setChecked(True)
        self.cb_sharpen.toggled.connect(lambda on: self._set_field("sharpen_enable", 1 if on else 0))
        sh_lay.addRow(self.cb_sharpen)
        self.sl_sh_hth, self.lbl_sh_hth = self._slider_int(0, 255, 40, "")
        self.sl_sh_hth.valueChanged.connect(lambda v: self._set_field("sharpen_h_thresh", v))
        sh_lay.addRow("High threshold:", self._pair(self.sl_sh_hth, self.lbl_sh_hth))
        self.sl_sh_lth, self.lbl_sh_lth = self._slider_int(0, 255, 10, "")
        self.sl_sh_lth.valueChanged.connect(lambda v: self._set_field("sharpen_l_thresh", v))
        sh_lay.addRow("Low threshold:",  self._pair(self.sl_sh_lth, self.lbl_sh_lth))
        self.sp_sh_hc = QDoubleSpinBox(); self.sp_sh_hc.setRange(0, 4); self.sp_sh_hc.setSingleStep(0.05); self.sp_sh_hc.setDecimals(2); self.sp_sh_hc.setValue(1.5)
        self.sp_sh_hc.valueChanged.connect(lambda v: self._set_field("sharpen_h_coeff_x100", int(v * 100)))
        sh_lay.addRow("High coefficient:", self.sp_sh_hc)
        self.sp_sh_mc = QDoubleSpinBox(); self.sp_sh_mc.setRange(0, 4); self.sp_sh_mc.setSingleStep(0.05); self.sp_sh_mc.setDecimals(2); self.sp_sh_mc.setValue(0.5)
        self.sp_sh_mc.valueChanged.connect(lambda v: self._set_field("sharpen_m_coeff_x100", int(v * 100)))
        sh_lay.addRow("Mid coefficient:",  self.sp_sh_mc)
        outer.addWidget(sh_grp)

        # BF denoise
        bf_grp = QGroupBox("Bayer Filter Denoise")
        bf_lay = QFormLayout(bf_grp)
        self.cb_bf = QCheckBox("Enable"); self.cb_bf.setChecked(True)
        self.cb_bf.toggled.connect(lambda on: self._set_field("bf_enable", 1 if on else 0))
        bf_lay.addRow(self.cb_bf)
        self.sl_bf_lvl, self.lbl_bf_lvl = self._slider_int(2, 20, 8, "")
        self.sl_bf_lvl.valueChanged.connect(lambda v: self._set_field("bf_level", v))
        bf_lay.addRow("Level (2-20):", self._pair(self.sl_bf_lvl, self.lbl_bf_lvl))
        outer.addWidget(bf_grp)

        # Demosaic
        dm_grp = QGroupBox("Demosaic")
        dm_lay = QFormLayout(dm_grp)
        self.cb_dm = QCheckBox("Enable"); self.cb_dm.setChecked(True)
        self.cb_dm.toggled.connect(lambda on: self._set_field("demosaic_enable", 1 if on else 0))
        dm_lay.addRow(self.cb_dm)
        self.sp_dm_gr = QDoubleSpinBox(); self.sp_dm_gr.setRange(0, 4); self.sp_dm_gr.setSingleStep(0.05); self.sp_dm_gr.setDecimals(2); self.sp_dm_gr.setValue(1.0)
        self.sp_dm_gr.valueChanged.connect(lambda v: self._set_field("demosaic_grad_x100", int(v * 100)))
        dm_lay.addRow("Gradient ratio:", self.sp_dm_gr)
        outer.addWidget(dm_grp)

        outer.addStretch(1)
        return w

    def _build_snapshots_tab(self) -> QWidget:
        """Snapshots tab: Save F1-F5 + Show F1-F5 toggles + display area.

        Save: dumps StreamWorker's rolling TS buffer through ffmpeg to a JPEG
        in /tmp/F{n}.jpg. Show: loads that JPEG into a QLabel. Show toggles
        are mutually exclusive — pressing F2 while F1 is on, turns F1 off.
        """
        w = QWidget()
        outer = QVBoxLayout(w)

        save_row = QHBoxLayout()
        save_row.addWidget(QLabel("Save current frame:"))
        self.btn_save_f = {}
        for i in range(1, 6):
            b = QPushButton(f"Save F{i}")
            b.setMinimumWidth(80)
            b.clicked.connect(lambda _, n=i: self._save_frame(n))
            save_row.addWidget(b)
            self.btn_save_f[i] = b
        save_row.addStretch(1)
        outer.addLayout(save_row)

        show_row = QHBoxLayout()
        show_row.addWidget(QLabel("Show saved frame:"))
        self.btn_show_f = {}
        for i in range(1, 6):
            b = QPushButton(f"Show F{i}")
            b.setCheckable(True)
            b.setMinimumWidth(80)
            b.toggled.connect(lambda checked, n=i: self._toggle_show_frame(n, checked))
            show_row.addWidget(b)
            self.btn_show_f[i] = b
        show_row.addStretch(1)
        outer.addLayout(show_row)

        self.lbl_snapshot = QLabel("(no snapshot selected — click a 'Show Fx' button "
                                    "to display; live stream continues in your external ffplay)")
        self.lbl_snapshot.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_snapshot.setMinimumHeight(420)
        self.lbl_snapshot.setStyleSheet("background:#0a0a0a; color:#888; "
                                         "border:1px solid #333;")
        outer.addWidget(self.lbl_snapshot, 1)
        return w

    def _save_frame(self, n: int):
        out_path = f"/tmp/F{n}.jpg"
        if self.stream is None:
            self._activity_log(f"✗ Save F{n}: no active stream (click ▶ Start first)")
            return
        if self.stream.save_snapshot(out_path):
            self._activity_log(f"→ Save F{n}: writing {out_path} (ffmpeg decoding ~1s)…")
            # If this slot is currently being shown, auto-refresh after a short delay
            if self.btn_show_f[n].isChecked():
                QTimer.singleShot(1500, lambda: self._load_snapshot_into_label(n))
        else:
            self._activity_log(f"✗ Save F{n}: rolling buffer empty (stream just started?)")

    def _toggle_show_frame(self, n: int, checked: bool):
        if not checked:
            # If no other Show Fx is now active, clear the display
            if not any(b.isChecked() for b in self.btn_show_f.values()):
                self.lbl_snapshot.clear()
                self.lbl_snapshot.setText("(no snapshot selected)")
            return
        # Mutual exclusion: un-check all other Show Fx toggles
        for j, btn in self.btn_show_f.items():
            if j != n and btn.isChecked():
                btn.blockSignals(True)
                btn.setChecked(False)
                btn.blockSignals(False)
        self._load_snapshot_into_label(n)

    def _load_snapshot_into_label(self, n: int):
        path = f"/tmp/F{n}.jpg"
        if not os.path.exists(path) or os.path.getsize(path) == 0:
            self.lbl_snapshot.clear()
            self.lbl_snapshot.setText(f"(F{n} not saved yet — click 'Save F{n}' first)")
            return
        pix = QPixmap(path)
        if pix.isNull():
            self.lbl_snapshot.setText(f"(F{n}: failed to load {path})")
            return
        self.lbl_snapshot.setPixmap(pix.scaled(
            self.lbl_snapshot.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation))

    def _build_statusbar(self):
        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.lbl_conn = QLabel(f"USB {VID:04x}:{PID:04x}  connected")
        self.status.addPermanentWidget(self.lbl_conn)

    def _build_log_dock(self):
        """Bottom dock: tails /dev/ttyACM2 UART log in a scrolling text view."""
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(4000)
        mono = QFont("Monospace"); mono.setStyleHint(QFont.StyleHint.TypeWriter); mono.setPointSize(9)
        self.log_view.setFont(mono)
        self.log_view.setStyleSheet("background:#111; color:#ddd;")

        # Toolbar inside the dock: port selector + clear + autoscroll toggle
        bar = QHBoxLayout()
        self.ed_log_port = QLineEdit(self.uart_port)
        self.ed_log_port.setMaximumWidth(140)
        btn_reopen = QPushButton("Reopen"); btn_reopen.clicked.connect(self._restart_logger)
        btn_clear  = QPushButton("Clear");  btn_clear.clicked.connect(self.log_view.clear)
        self.cb_autoscroll = QCheckBox("Auto-scroll"); self.cb_autoscroll.setChecked(True)
        bar.addWidget(QLabel("UART port:")); bar.addWidget(self.ed_log_port)
        bar.addWidget(btn_reopen); bar.addWidget(btn_clear); bar.addStretch(1)
        bar.addWidget(self.cb_autoscroll)

        holder = QWidget()
        lh = QVBoxLayout(holder); lh.setContentsMargins(4, 4, 4, 4); lh.setSpacing(4)
        lh.addLayout(bar)
        lh.addWidget(self.log_view, 1)

        dock = QDockWidget("Firmware log (UART)", self)
        dock.setAllowedAreas(Qt.DockWidgetArea.BottomDockWidgetArea
                             | Qt.DockWidgetArea.TopDockWidgetArea)
        dock.setWidget(holder)
        dock.setMinimumHeight(220)
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, dock)

    def _start_logger(self):
        self.logger = LogWorker(self.ed_log_port.text().strip() or self.uart_port)
        self.logger.line.connect(self._append_log)
        self.logger.start()

    def _restart_logger(self):
        if self.logger is not None:
            self.logger.stop()
            self.logger.wait(1500)
        self._start_logger()

    def _append_log(self, text: str):
        # Color-code by ESP-IDF log prefix  I(nfo) W(arn) E(rror)
        color = None
        stripped = text.lstrip()
        if stripped.startswith("E ") or "E (" in text[:8]:
            color = "#ff7070"
        elif stripped.startswith("W ") or "W (" in text[:8]:
            color = "#ffcc55"
        if color:
            esc = text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
            self.log_view.appendHtml(f'<span style="color:{color}">{esc}</span>')
        else:
            self.log_view.appendPlainText(text)

        if self.cb_autoscroll.isChecked():
            sb = self.log_view.verticalScrollBar()
            sb.setValue(sb.maximum())

    # ---- UI helpers --------------------------------------------------------

    def _slider_int(self, mn, mx, init, suffix="", scale=1.0, decimals=0):
        s = QSlider(Qt.Orientation.Horizontal)
        s.setMinimum(mn); s.setMaximum(mx); s.setValue(init)
        s.setTickInterval(max(1, (mx - mn) // 20))
        s.setTickPosition(QSlider.TickPosition.NoTicks)
        s.setTracking(True)
        lbl = QLabel(); lbl.setMinimumWidth(90); lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        def fmt(v):
            sv = v * scale
            return f"{sv:.{decimals}f} {suffix}".strip() if decimals else f"{int(sv)} {suffix}".strip()
        s.valueChanged.connect(lambda v: lbl.setText(fmt(v)))
        lbl.setText(fmt(init))
        return s, lbl

    def _pair(self, s: QSlider, lbl: QLabel) -> QWidget:
        box = QWidget(); h = QHBoxLayout(box); h.setContentsMargins(0, 0, 0, 0)
        s.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        h.addWidget(s, 1); h.addWidget(lbl, 0)
        return box

    # ---- field -> pending -> debounce -> USB -------------------------------

    def _set_field(self, name: str, value):
        setattr(self.pending, name, value)
        self.debounce.start(self.DEBOUNCE_MS)

    def _set_ccm_cell(self, idx: int, v: float):
        self.pending.ccm_x1000[idx] = int(round(v * 1000))
        self.debounce.start(self.DEBOUNCE_MS)

    def _ccm_identity(self):
        for k, cell in enumerate(self.ccm_cells):
            cell.setValue(1.0 if (k // 3) == (k % 3) else 0.0)

    def _on_profile_changed(self, idx: int):
        prof = self.cmb_profile.itemData(idx)
        self._set_field("isp_profile", prof)

    def _on_resolution_changed(self, idx: int):
        mode = self.cmb_resolution.itemData(idx)
        # Adjust FPS spinbox range to the new mode's native fps.
        entry = next((e for e in RESOLUTION_MODES if e[1] == mode), None)
        if entry is not None:
            native_fps = entry[2]
            self.sp_fps.setMaximum(native_fps)
            if self.sp_fps.value() > native_fps:
                self.sp_fps.setValue(native_fps)
        self._set_field("crop_mode", mode)

    def _on_min_qp_changed(self, v: int):
        # Keep max_qp >= min_qp; if violated, push max_qp up (blockSignals
        # prevents a recursive valueChanged cascade).
        if v > self.sl_max_qp.value():
            self.sl_max_qp.blockSignals(True)
            self.sl_max_qp.setValue(v)
            self.sl_max_qp.blockSignals(False)
            self.lbl_max_qp.setText(str(v))
            self.pending.max_qp = v
        self._set_field("min_qp", v)

    def _on_max_qp_changed(self, v: int):
        if v < self.sl_min_qp.value():
            self.sl_min_qp.blockSignals(True)
            self.sl_min_qp.setValue(v)
            self.sl_min_qp.blockSignals(False)
            self.lbl_min_qp.setText(str(v))
            self.pending.min_qp = v
        self._set_field("max_qp", v)

    def _on_gamma_preset(self):
        sel = self.cmb_gamma_preset.currentData()
        if sel == "linear":
            y = [16, 32, 48, 64, 80, 96, 112, 128, 144, 160, 176, 192, 208, 224, 240, 255]
            self.ed_gamma_y.setText(",".join(str(v) for v in y))
            self.pending.gamma_y = list(y)
        elif sel == "srgb":
            self.ed_gamma_y.setText(",".join(str(v) for v in SRGB_Y))
            self.pending.gamma_y = list(SRGB_Y)
        # custom: leave text as-is, user edits
        self.debounce.start(self.DEBOUNCE_MS)

    def _on_gamma_text(self):
        parts = [p.strip() for p in self.ed_gamma_y.text().split(",")]
        if len(parts) != 16:
            QMessageBox.warning(self, "Gamma", f"Expected 16 values, got {len(parts)}")
            return
        try:
            y = [max(0, min(255, int(p))) for p in parts]
        except ValueError:
            QMessageBox.warning(self, "Gamma", "Values must be integers 0-255")
            return
        self.pending.gamma_y = y
        self.debounce.start(self.DEBOUNCE_MS)

    def _flush_pending(self):
        """Called after debounce expires — sends the current pending config."""
        changes = []
        if self.pending.bitrate_bps != KEEP_U32:
            self.eff["bitrate_bps"] = self.pending.bitrate_bps
            changes.append(f"bitrate={self.pending.bitrate_bps/1e6:.1f}Mbps")
        if self.pending.i_period != KEEP_U16:
            self.eff["i_period"] = self.pending.i_period
            changes.append(f"gop={self.pending.i_period}")
        if self.pending.min_qp != KEEP_U8:
            self.eff["min_qp"] = self.pending.min_qp
            changes.append(f"min_qp={self.pending.min_qp}")
        if self.pending.max_qp != KEEP_U8:
            self.eff["max_qp"] = self.pending.max_qp
            changes.append(f"max_qp={self.pending.max_qp}")
        if self.pending.isp_profile != KEEP_I8:
            self.eff["isp_profile"] = self.pending.isp_profile
            name = next((n for n, i in ISP_PROFILES if i == self.pending.isp_profile), "?")
            changes.append(f"isp_profile={name.split()[0]}")
        if self.pending.wb_enable != KEEP_U8:
            changes.append(f"wb_enable={self.pending.wb_enable} "
                           f"r={self.pending.wb_red_x1000/1000:.3f} "
                           f"b={self.pending.wb_blue_x1000/1000:.3f}")
        if self.pending.ccm_enable != KEEP_U8:
            changes.append(f"ccm_enable={self.pending.ccm_enable}")
        if self.pending.gamma_enable != KEEP_U8:
            changes.append(f"gamma_enable={self.pending.gamma_enable}")
        if self.pending.sharpen_enable != KEEP_U8:
            changes.append(f"sharpen_enable={self.pending.sharpen_enable} "
                           f"ht={self.pending.sharpen_h_thresh} lt={self.pending.sharpen_l_thresh}")
        if self.pending.bf_enable != KEEP_U8:
            changes.append(f"bf_enable={self.pending.bf_enable} level={self.pending.bf_level}")
        if self.pending.demosaic_enable != KEEP_U8:
            changes.append(f"demosaic_enable={self.pending.demosaic_enable} "
                           f"grad={self.pending.demosaic_grad_x100/100:.2f}")
        if self.pending.target_fps != 0:
            changes.append(f"target_fps={self.pending.target_fps}")
        if self.pending.crop_mode != 0:
            name = next((n for n, m, _f in RESOLUTION_MODES if m == self.pending.crop_mode), "?")
            changes.append(f"crop_mode={self.pending.crop_mode} ({name.split()[0]})")

        if not changes:
            return  # nothing actually changed

        payload = b'C' + self.pending.pack()
        self._activity_log(f"→ Config ({len(payload)}B): {', '.join(changes)}")
        try:
            self.link.send_cmd(payload)
            self._activity_log(f"  ✓ Sent OK")
            self.status.showMessage(f"Config sent: {', '.join(changes)}", 2000)
            self.pending.clear()
            self._refresh_effective_stats()
        except usb.core.USBError as e:
            self._activity_log(f"  ✗ USB send FAILED: {e}")
            self.status.showMessage(f"USB send failed: {e}", 4000)

    def _activity_log(self, text: str):
        """Append a line to the config activity console with timestamp."""
        ts = time.strftime("%H:%M:%S")
        self.act_view.appendPlainText(f"[{ts}] {text}")
        sb = self.act_view.verticalScrollBar()
        sb.setValue(sb.maximum())

    # ---- stream lifecycle --------------------------------------------------

    def _toggle_stream(self):
        if self.stream is None:
            self.stream = StreamWorker(self.link, self.udp_host, self.udp_port)
            self.stream.rx_rate.connect(self._on_rx_rate)
            self.stream.fps.connect(self._on_fps)
            self.stream.total_rx.connect(self._on_totals)
            self.stream.log_line.connect(self._activity_log)
            self.stream.start()
            self.btn_ffplay.setText("■  Stop streaming")
            self.lbl_stat_state.setText("STREAMING")
            self.lbl_stat_state.setStyleSheet("color:#55dd55;")
            self._activity_log(f"━━━ Stream → udp://{self.udp_host}:{self.udp_port} "
                               "(1316 B datagrams, 7 TS pkts each) ━━━")
            self._activity_log(f"  Playback:  ffplay -fflags nobuffer -flags low_delay "
                               f"-framedrop -f mpegts udp://{self.udp_host}:{self.udp_port}")
            self._no_data_timer = QTimer(self)
            self._no_data_timer.setSingleShot(True)
            self._no_data_timer.timeout.connect(self._check_data_received)
            self._no_data_timer.start(5000)
        else:
            if hasattr(self, "_no_data_timer"):
                self._no_data_timer.stop()
            try:
                self.link.send_cmd(b'X')
            except Exception:
                pass
            self.stream.stop()
            self.stream.wait(2000)
            self.stream = None
            self.btn_ffplay.setText("▶  Start streaming")
            self.lbl_stat_state.setText("IDLE"); self.lbl_stat_state.setStyleSheet("")
            self.lbl_stat_rx.setText("0.00 Mbps")
            self.lbl_stat_fps.setText("0.0 fps")
            self._activity_log("━━━ Stream stopped ━━━")

    def _check_data_received(self):
        if self.stream is not None and self.stream.total_bytes == 0:
            self.lbl_stat_state.setText("NO DATA")
            self.lbl_stat_state.setStyleSheet("color:#ff7070;")
            self.status.showMessage(
                "No data received — check device is running feat/vendor-bulk-ts firmware", 8000)

    def _on_rx_rate(self, mbps: float):
        self.lbl_stat_rx.setText(f"{mbps:.2f} Mbps")

    def _on_fps(self, fps: float):
        self.lbl_stat_fps.setText(f"{fps:.1f} fps")

    def _on_totals(self, bytes_total: int, frames_total: int):
        mb = bytes_total / (1024 * 1024)
        self.lbl_stat_bytes.setText(f"{mb:.2f} MB" if mb >= 1 else f"{bytes_total} B")
        self.lbl_stat_frames.setText(f"{frames_total} frames")

    def _refresh_effective_stats(self):
        """Called after each config flush — mirrors what we just sent."""
        br_mbps = self.eff["bitrate_bps"] / 1e6
        self.lbl_stat_target.setText(f"{br_mbps:.1f} Mbps @ GOP {self.eff['i_period']}")
        self.lbl_stat_qp.setText(f"QP [{self.eff['min_qp']}–{self.eff['max_qp']}]")
        isp_names = dict(ISP_PROFILES)
        # Reverse lookup: index → name
        name = next((n for n, i in ISP_PROFILES if i == self.eff["isp_profile"]), "?")
        self.lbl_stat_isp.setText(name.split(" ")[0])

    def closeEvent(self, event):
        if self.stream is not None:
            try: self.link.send_cmd(b'X')
            except Exception: pass
            self.stream.stop()
            self.stream.wait(2000)
        if self.logger is not None:
            self.logger.stop()
            self.logger.wait(1000)
        event.accept()


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="ESP32-P4 bulk H.264 perceptual tuner. Config GUI + MPEG-TS "
                    "relay to a UDP endpoint. Play externally with "
                    "`ffplay -fflags nobuffer -f mpegts udp://HOST:PORT`.")
    parser.add_argument("--uart-port", "-u", default="/dev/ttyACM2",
                        help="Serial port for firmware UART log (default: /dev/ttyACM2). "
                             "Common alternatives: /dev/ttyACM0, /dev/ttyACM1")
    parser.add_argument("--udp-host", default="127.0.0.1",
                        help="UDP destination host for MPEG-TS (default: 127.0.0.1)")
    parser.add_argument("--udp-port", type=int, default=5004,
                        help="UDP destination port for MPEG-TS (default: 5004)")
    # Strip our args so PyQt's QApplication doesn't choke on them.
    args, qt_argv = parser.parse_known_args()

    link = UsbLink()
    try:
        link.open()
    except Exception as e:
        print(f"ERROR: {e}", file=sys.stderr)
        print("Hints:", file=sys.stderr)
        print("  - Device must be plugged into USB HS port with feat/vendor-bulk-ts firmware", file=sys.stderr)
        print("  - Stop any other tools/bulk_ts_client or tools/bulk_ts_host.py first", file=sys.stderr)
        print("  - On Linux you may need a udev rule granting access to 303a:4020", file=sys.stderr)
        sys.exit(1)

    app = QApplication([sys.argv[0]] + qt_argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    win = MainWindow(link, uart_port=args.uart_port,
                     udp_host=args.udp_host, udp_port=args.udp_port)
    win.show()
    try:
        rc = app.exec()
    finally:
        link.close()
    sys.exit(rc)


if __name__ == "__main__":
    main()
