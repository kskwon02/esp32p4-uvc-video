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

import signal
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
    from PyQt6.QtGui import QAction, QFont, QPalette, QColor, QDoubleValidator, QTextCursor
    from PyQt6.QtWidgets import (
        QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
        QGridLayout, QFormLayout, QLabel, QSlider, QSpinBox, QDoubleSpinBox,
        QCheckBox, QComboBox, QGroupBox, QPushButton, QTabWidget, QStatusBar,
        QLineEdit, QMessageBox, QSizePolicy, QPlainTextEdit, QDockWidget, QToolButton,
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
            0, 0, 0,   # reserved[3]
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

    def read_stream(self, n: int = READ_CHUNK, timeout: int = 1000) -> bytes:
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


class StreamWorker(QThread):
    rx_rate = pyqtSignal(float)   # Mbps, emitted ~1 Hz
    fps     = pyqtSignal(float)   # delivered fps, emitted ~1 Hz
    total_rx = pyqtSignal(int, int)  # (total_bytes, total_frames) cumulative

    def __init__(self, link: UsbLink):
        super().__init__()
        self.link = link
        self.ffplay: Optional[subprocess.Popen] = None
        self.running = False
        self.total_bytes  = 0
        self.total_frames = 0

    def start_ffplay(self):
        """Spawn ffplay with aggressive low-latency + fast-probe flags.

        -probesize 32 / -analyzeduration 0 cut ffprobe's startup delay
        from the default ~5 s to ~200 ms by letting it start decoding as
        soon as it's seen PAT+PMT+SPS+PPS+IDR (one GOP header at most).
        """
        self.ffplay = subprocess.Popen(
            ["ffplay",
             "-loglevel", "warning",
             "-probesize", "32",
             "-analyzeduration", "0",
             "-fflags", "nobuffer+fastseek+flush_packets",
             "-flags", "low_delay",
             "-framedrop",
             "-sync", "ext",
             "-an",                       # no audio
             "-window_title", "ESP32-P4 bulk H.264 stream",
             "-f", "mpegts", "-i", "-"],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    def stop_ffplay(self):
        if self.ffplay:
            try: self.ffplay.stdin.close()
            except Exception: pass
            try: self.ffplay.terminate()
            except Exception: pass
            self.ffplay = None

    def run(self):
        self.running = True
        try:
            self.link.send_cmd(b'P')
        except Exception as e:
            print(f"send 'P' failed: {e}", file=sys.stderr)

        last_t, last_bytes, last_frames = time.time(), 0, 0
        while self.running:
            try:
                data = self.link.read_stream()
            except usb.core.USBError as e:
                if e.errno == 110:   # timeout — normal idle
                    continue
                if e.errno == 19:    # ENODEV
                    break
                continue

            if data:
                self.total_bytes  += len(data)
                self.total_frames += count_frames_in_ts(data)
                if self.ffplay and self.ffplay.stdin:
                    try:
                        self.ffplay.stdin.write(data)
                    except (BrokenPipeError, ValueError):
                        break

            now = time.time()
            dt = now - last_t
            if dt >= 1.0:
                mbps = (self.total_bytes  - last_bytes)  * 8 / dt / 1e6
                fps  = (self.total_frames - last_frames) / dt
                self.rx_rate.emit(mbps)
                self.fps.emit(fps)
                self.total_rx.emit(self.total_bytes, self.total_frames)
                last_t, last_bytes, last_frames = now, self.total_bytes, self.total_frames

        try: self.link.send_cmd(b'X')
        except Exception: pass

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
    DEBOUNCE_MS = 200

    def __init__(self, link: UsbLink):
        super().__init__()
        self.link = link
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
        self.btn_ffplay = QPushButton("▶  Start streaming + ffplay")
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

        # Tabs
        tabs = QTabWidget()
        tabs.addTab(self._build_encoder_tab(),  "Encoder")
        tabs.addTab(self._build_color_tab(),    "Color (WB / CCM / Gamma)")
        tabs.addTab(self._build_filters_tab(),  "Filters (Sharpen / BF / Demosaic)")
        outer.addWidget(tabs, 1)

    def _build_encoder_tab(self) -> QWidget:
        w = QWidget()
        lay = QFormLayout(w)

        self.sl_bitrate, self.lbl_bitrate = self._slider_int(500_000, 25_000_000, 3_000_000, "Mbps", scale=1e-6, decimals=1)
        self.sl_bitrate.valueChanged.connect(lambda v: self._set_field("bitrate_bps", int(v)))
        lay.addRow("Bitrate:",          self._pair(self.sl_bitrate, self.lbl_bitrate))

        self.sp_gop = QSpinBox(); self.sp_gop.setRange(1, 120); self.sp_gop.setValue(30)
        self.sp_gop.valueChanged.connect(lambda v: self._set_field("i_period", v))
        lay.addRow("GOP (I-period):",   self.sp_gop)

        self.sl_min_qp, self.lbl_min_qp = self._slider_int(0, 51, 18, "")
        self.sl_min_qp.valueChanged.connect(lambda v: self._set_field("min_qp", v))
        lay.addRow("Min QP:",           self._pair(self.sl_min_qp, self.lbl_min_qp))

        self.sl_max_qp, self.lbl_max_qp = self._slider_int(0, 51, 40, "")
        self.sl_max_qp.valueChanged.connect(lambda v: self._set_field("max_qp", v))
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
        self.ed_log_port = QLineEdit("/dev/ttyACM2")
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
        self.logger = LogWorker(self.ed_log_port.text().strip() or "/dev/ttyACM2")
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
        # Snapshot what's being applied so the stats panel can show it.
        if self.pending.bitrate_bps != KEEP_U32: self.eff["bitrate_bps"] = self.pending.bitrate_bps
        if self.pending.i_period    != KEEP_U16: self.eff["i_period"]    = self.pending.i_period
        if self.pending.min_qp      != KEEP_U8:  self.eff["min_qp"]      = self.pending.min_qp
        if self.pending.max_qp      != KEEP_U8:  self.eff["max_qp"]      = self.pending.max_qp
        if self.pending.isp_profile != KEEP_I8:  self.eff["isp_profile"] = self.pending.isp_profile

        payload = b'C' + self.pending.pack()
        try:
            self.link.send_cmd(payload)
            self.status.showMessage(f"Sent {len(payload)} B config", 1500)
            self.pending.clear()
            self._refresh_effective_stats()
        except usb.core.USBError as e:
            self.status.showMessage(f"USB send failed: {e}", 4000)

    # ---- stream lifecycle --------------------------------------------------

    def _toggle_stream(self):
        if self.stream is None:
            self.stream = StreamWorker(self.link)
            self.stream.rx_rate.connect(self._on_rx_rate)
            self.stream.fps.connect(self._on_fps)
            self.stream.total_rx.connect(self._on_totals)
            self.stream.start_ffplay()
            self.stream.start()
            self.btn_ffplay.setText("■  Stop streaming")
            self.lbl_stat_state.setText("STREAMING")
            self.lbl_stat_state.setStyleSheet("color:#55dd55;")
        else:
            self.stream.stop()
            self.stream.stop_ffplay()
            self.stream.wait(3000)
            self.stream = None
            self.btn_ffplay.setText("▶  Start streaming + ffplay")
            self.lbl_stat_state.setText("IDLE"); self.lbl_stat_state.setStyleSheet("")
            self.lbl_stat_rx.setText("0.00 Mbps")
            self.lbl_stat_fps.setText("0.0 fps")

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
            self.stream.stop()
            self.stream.stop_ffplay()
            self.stream.wait(2000)
        if self.logger is not None:
            self.logger.stop()
            self.logger.wait(1000)
        event.accept()


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def main():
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

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    win = MainWindow(link)
    win.show()
    try:
        rc = app.exec()
    finally:
        link.close()
    sys.exit(rc)


if __name__ == "__main__":
    main()
