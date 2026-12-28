"""
dashboard_ui.py
===============

The ground control station main window: every widget, every plot, every layout.

THREADING MODEL
---------------
Everything in this module lives on the **GUI thread**.  It never opens a serial
port and never writes a file directly.  It owns the two worker threads and talks
to them only through their documented interfaces:

    SerialWorker.packet_received  --(queued Qt signal)-->  Dashboard.on_packet
    SerialWorker.bad_frame        --(queued Qt signal)-->  Dashboard.on_bad_frame
    Dashboard                     --(thread-safe queue)-->  CsvLoggerThread

RENDER DECOUPLING — the reason the UI never freezes
---------------------------------------------------
``on_packet`` is deliberately cheap: it appends numbers to Python lists and
returns.  It does **not** repaint anything.  All repainting happens on a
``QTimer`` at :data:`RENDER_HZ`, so whether the radio delivers 5 packets/s or
dumps a 500-packet burst after a dropout, the number of repaints per second is
constant.  This is what lets the dashboard tolerate the "up to 20 Hz plus
bursts" requirement without the event loop falling behind.
"""

from __future__ import annotations

import bisect
import math
import os
import time
from collections import deque
from datetime import datetime
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QFontMetrics, QPainter, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QStackedWidget,
    QTabWidget,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from attitude_widget import ATTITUDE_RENDER_HZ, AttitudeWidget
from altitude_callout import VoiceCallout, TTS_AVAILABLE
from csv_logger import CsvLoggerThread
from kml_export import build_kml, kml_filename
from map_window import MapWindow
from track_store import TrackStore
from csv_table_window import CsvTableWindow
from diagnostics_window import DiagnosticsWindow, RawPacketStrip
from packet_merger import PacketMerger
from serial_worker import RawCsvClock, SerialWorker, list_serial_ports
from session_summary_widget import SessionSummaryWidget
from telemetry_packet import (
    FSM_COLORS,
    build_frame,
    FSM_STATES,
    PAYLOAD_CANSAT,
    PAYLOAD_GENERIC,
    PAYLOAD_ROCKET,
    RECOVERY_STAGE_COLORS,
    RECOVERY_STAGES,
    TelemetryPacket,
)

# ---------------------------------------------------------------------------
# Tunables
# ---------------------------------------------------------------------------

RENDER_HZ = 15                 # plot / readout repaint rate
STATUS_HZ = 5                  # link-status (staleness, rate) refresh rate
STALE_AFTER_S = 2.0            # telemetry considered stale after this gap
RATE_WINDOW_S = 3.0            # averaging window for packets/sec
MAX_PLOT_POINTS = 40000        # hard cap per series (~33 min at 20 Hz)
#: Most points the ground-track plot draws; the history is thinned to this.
GROUND_TRACK_MAX_DRAWN = 2000

#: Headroom above MAX_PLOT_POINTS so the window is compacted once every
#: _COMPACT_SLACK samples rather than shifting the whole array on every
#: packet. Amortised, the move costs O(1) per sample.
_COMPACT_SLACK = 4000
DEFAULT_WINDOW_S = 60          # visible strip-chart width in seconds
DEFAULT_VOLTAGE_WARN = 7.0     # battery warning threshold, volts
#: A mission time this much lower than the previous sample is treated as a
#: time-base restart (flight-computer reboot, restarted transmitter, or a
#: different vehicle on the link) rather than jitter.
TIME_RESET_TOLERANCE_S = 0.5
#: Gap inserted in the plot clock across a detected restart.
PLOT_TIME_GAP_S = 0.01
EVENT_LOG_LINES = 400
#: Minimum interval between Y-axis range recomputations, seconds. Bounds the
#: cost of autoscaling under rapid or noisy input: the scan is O(visible
#: points) per series, so an unthrottled recompute on every redraw is what
#: turns a burst of wild values into visible UI lag.
AUTOSCALE_MIN_INTERVAL_S = 0.25
#: A press/release pair counts as a click to enlarge only if the pointer
#: barely moved and the button was not held. Anything else is left to
#: pyqtgraph, so drag-to-pan and wheel-zoom on the small chart still work.
CLICK_SLOP_PX = 5
CLICK_MAX_S = 0.4
#: Show the reaction-wheel RPM tile and strip chart in the CanSat payload page.
#: Display only: reaction_wheel_rpm is still parsed, logged to CSV and listed
#: in diagnostics either way. When False the two widgets are never built and
#: the air-quality chart takes their height.
SHOW_WHEEL_RPM = False

BAUD_RATES = ["9600", "19200", "38400", "57600", "115200", "230400", "921600"]

#: Uplink command payload for the payload-ejection request. Deliberately shares
#: the $...*XX shape of telemetry so it is checksummed the same way, but its
#: "$CMD" sentence type can never be mistaken for a telemetry frame: the parser
#: keys on TEAM_ID in field 0 and would reject this outright.
EJECT_COMMAND_BODY = "CMD,EJECT"
#: Single-byte payloads for rocket telemetry control. The firmware treats these
#: as absolute states, so repeating either command is always harmless.
TX_START_COMMAND = b"A"   # rocket: start transmitting
TX_STOP_COMMAND  = b"B"   # rocket: stop transmitting

#: The two ground radios. The flight transmitter alternates destinations per
#: packet, so NEITHER of these receives the whole stream on its own -- each sees
#: roughly every other packet, and the merge layer puts them back together.
RADIO_IDS = ("RX1", "RX2")

#: How often the merge buffer is drained into the display, in Hz. Faster than
#: the render rate so ordering never becomes the bottleneck; the buffer's own
#: hold window is what actually governs latency.
MERGE_DRAIN_HZ = 30

# --- expected gaps in the merged stream ------------------------------------
# The flight computer routes by ``packetId % 3``: 1 -> RX1, 2 -> RX2, 0 -> the
# LoRa link. LoRa is not ingested here, so every third packet_count is missing
# from the merged stream permanently and by design.
#
# At 20 Hz that is ~6.7 gaps a second. Logging each one individually drowned
# the event log -- in a 15 s bench run, 99 of 109 log lines were routine gap
# notices, which is exactly the condition under which a real dropout goes
# unnoticed. So the routine case is counted and summarised periodically, and
# anything that is NOT the routine case is still logged the instant it happens.
#
# A routine gap is defined narrowly: EXACTLY ONE packet_count, and that count a
# multiple of the modulus. Under this routing that is the only shape an
# expected gap can take -- two adjacent missing counts already mean something
# else went wrong -- so anything wider stays loud even if it contains
# multiples. Set LORA_ROUTING_MODULUS to 0 to treat every gap as unexpected.
LORA_ROUTING_MODULUS = 3

#: Seconds between routine-gap summary lines.
GAP_SUMMARY_INTERVAL_S = 10.0

#: An unexpected gap is always logged in full the moment it happens -- but a
#: radio that stays down keeps producing them (with one of two radios gone,
#: every third gap is a 2-packet run), and 58 identical lines bury the first
#: one just as effectively as the routine chatter did. So the leading edge is
#: immediate and the repeats within this window are collapsed into one line.
GAP_ANOMALY_QUIET_S = 10.0

#: ...or this many routine gaps, whichever comes first, so a fast link does not
#: wait the full interval before saying anything.
GAP_SUMMARY_MAX_PENDING = 200

# --- spoken altitude ---------------------------------------------------------
#: Seconds between altitude callouts while telemetry is running. Spoken in
#: EVERY flight state -- on the pad, in BOOT and TEST_MODE, and after IMPACT
#: -- not only in flight. That also means it works on links that carry no
#: flight state at all (the raw-CSV firmware). The trade is continuous
#: "Altitude 0 meters" through a long pad wait; VOICE MUTED is one click.
CALLOUT_INTERVAL_S = 3.0

#: Team ID stamped onto packets in RAW CSV mode, where the wire format carries
#: none. Only used by that compatibility path; normal frames carry their own.
TEAM_ID_FALLBACK = "TEST001"

#: Convenience entry so the dashboard can talk to ``packet_sim.py`` over TCP
#: without any virtual-COM-port driver installed (pyserial URL handler).
SIM_PORT_URL = "socket://127.0.0.1:5555"

#: Header logos live here, resolved relative to this file so the app can be
#: launched from any working directory.
ASSETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
#: Header logo height. Chosen to sit inside the existing connection bar
#: without increasing its height, so the no-scroll layout is unaffected.
LOGO_HEIGHT_PX = 40

# ---------------------------------------------------------------------------
# Daylight theme
# ---------------------------------------------------------------------------
#
# Calibrated for reading OUTDOORS IN DIRECT SUN, not for a darkened room.
#
# Why light-on-dark fails outdoors: a dark panel reflects ambient light like a
# mirror, so in sun the screen's own black is *brighter* than the light text it
# is meant to contrast against, and the image washes out. A light base emits
# near its maximum over most of the panel, so it stays above the reflected
# ambient and dark text keeps its contrast.
#
# Two rules follow, and every colour below obeys them:
#   1. Text and traces are DARK on a light ground -- never pale-on-white.
#   2. Semantic colours are chosen for a light background specifically. The old
#      amber #e9c135 read well on near-black and is nearly invisible on light
#      grey; it becomes a dark ochre here. Saturated-but-dark, not bright.
#
# Contrast ratios against COL_PANEL (#f2f5f9) are noted where they matter; the
# WCAG floor for body text is 4.5:1 and everything here clears 7:1.

COL_BG = "#d7dee8"        # window ground: light blue-grey, gives panels edges
COL_PANEL = "#f2f5f9"     # panel face
COL_PANEL_HI = "#ffffff"  # raised: tiles, buttons, inputs
COL_BORDER = "#7a8ba4"    # strong enough to survive glare; not a hairline grey
COL_TEXT = "#0d1520"      # near-black                       ~17:1
COL_TEXT_DIM = "#41506a"  # dark slate, still fully readable  ~8:1
COL_ACCENT = "#0a4fa8"    # deep aerospace blue               ~7.4:1
COL_OK = "#0d7a3d"        # deep green                        ~5.6:1
COL_WARN = "#a05000"      # dark ochre -- the recalibrated amber ~5.9:1
COL_ALERT = "#c0182b"     # strong red                        ~6.3:1

# Per-quantity trace colours, reused between the plots and the readout tiles.
# All are dark enough to read as lines on a light chart, and separated in hue
# *and* lightness so they stay distinguishable when glare flattens saturation.
COL_ALT = "#0a4fa8"    # blue
COL_PRESS = "#a05000"  # ochre
COL_TEMP = "#c0182b"   # red
COL_VOLT = "#0d7a3d"   # green
# X/Y/Z keeps the aerospace red/green/blue axis convention, but the three are
# ALSO separated by lightness -- green lightest, red middle, blue darkest, each
# step >=1.4:1. Hue alone is not enough: sun glare flattens saturation, and
# red/green deficiency collapses two of these three to the same hue. Solved
# numerically against the plot ground rather than picked by eye.
COL_XYZ = ("#cf1f2e", "#1b9732", "#0d49a3")  # X, Y, Z

# Vehicle-specific payload colours.
# Four PM lines share one chart, so they get the same treatment as X/Y/Z:
# separated by hue AND stepped in lightness, so they stay distinguishable when
# sun glare flattens saturation. Solved numerically against the plot ground --
# see tools/pm_colours.py for the check that every pair clears 1.35:1.
COL_PM1 = "#0894a2"    # SPS30 PM1.0  - teal      (lightest)
COL_PM25 = "#138128"   # SPS30 PM2.5  - green
COL_PM4 = "#944200"    # SPS30 PM4.0  - ochre
COL_PM10 = "#8d0e19"   # SPS30 PM10   - dark red  (darkest)
COL_WHEEL = "#6a3fbe"  # reaction wheel RPM - violet

# Chart interior. Deliberately NOT pure white: a white plot under sun becomes a
# glare sheet, and thin pale gridlines disappear into it. A faint blue-grey
# tint keeps the plot area distinct from the panel and lets the gridlines read.
COL_PLOT_BG = "#e9edf3"
COL_GRID = "#5b6a80"      # gridlines and axes: mid-dark, clearly visible

#: Gridline opacity. 0.22 suited pale lines on black; a dark grid on a light
#: plot needs to be firmer to stay legible once glare lifts the black point.
GRID_ALPHA = 0.42
#: Trace width. A hairline is the first thing to disappear in sunlight.
TRACE_WIDTH_PX = 2.2

DAYLIGHT_QSS = f"""
QWidget {{
    background-color: {COL_BG};
    color: {COL_TEXT};
    font-family: 'Segoe UI', 'DejaVu Sans', sans-serif;
    font-size: 11pt;
}}
QMainWindow, QScrollArea, QSplitter {{ background-color: {COL_BG}; }}
QGroupBox {{
    background-color: {COL_PANEL};
    border: 1px solid {COL_BORDER};
    border-radius: 6px;
    margin-top: 14px;
    padding: 10px 8px 8px 8px;
    font-weight: 600;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 10px;
    padding: 0 6px;
    color: {COL_ACCENT};
    letter-spacing: 1px;
}}
QLabel {{ background: transparent; }}
QPushButton {{
    background-color: {COL_PANEL_HI};
    border: 1px solid {COL_BORDER};
    border-radius: 5px;
    padding: 7px 16px;
    font-weight: 600;
    color: {COL_TEXT};
}}
QPushButton:hover  {{ background-color: #e2e9f3; border-color: {COL_ACCENT}; }}
QPushButton:pressed{{ background-color: #c9d4e3; }}
QPushButton:disabled {{ color: #8b98ab; border-color: #c2ccda; }}
/* Connection-bar controls are packed two rows deep now that there are two
   radios, so they trade vertical padding -- and only padding -- for the height
   the strip charts need. Text size is unchanged. */
QGroupBox#connectionBox {{ padding: 4px 8px 4px 8px; }}
QGroupBox#connectionBox QPushButton {{ padding: 3px 14px; }}
QGroupBox#connectionBox QComboBox {{ padding: 2px 8px; }}
QGroupBox#connectionBox QLabel {{ padding: 0; }}
QPushButton#connectBtn[connected="true"] {{
    background-color: {COL_ALERT}; border-color: {COL_ALERT}; color: #ffffff;
}}
QPushButton#connectBtn[connected="false"] {{
    background-color: #0d7a3d; border-color: #0a5c2e; color: #ffffff;
}}
/* Telemetry ingest control. Green to start (the go action, matching CONNECT),
   amber once running because pressing it again stops ingesting. */
QPushButton#telemetryBtn[running="false"] {{
    background-color: {COL_OK}; border-color: #0a5c2e; color: #ffffff;
    font-weight: 700;
}}
QPushButton#telemetryBtn[running="true"] {{
    background-color: {COL_WARN}; border-color: #7a3d00; color: #ffffff;
    font-weight: 700;
}}
/* Uplink control. The only button here that transmits, so it is the only one
   that is red at rest rather than red once armed. */
QPushButton#ejectBtn {{
    background-color: {COL_ALERT}; border-color: #8c1220; color: #ffffff;
    font-weight: 800; letter-spacing: 1px;
}}
QPushButton#ejectBtn:hover {{ background-color: #d8283c; border-color: #8c1220; }}
QPushButton#ejectBtn:pressed {{ background-color: #8c1220; }}
QPushButton#txStartBtn {{
    background-color: {COL_OK}; border-color: #0a5c2e; color: #ffffff;
    font-weight: 700; letter-spacing: 1px;
}}
QPushButton#txStartBtn:hover {{ background-color: #138f4d; }}
QPushButton#txStopBtn {{
    background-color: {COL_WARN}; border-color: #7a3d00; color: #ffffff;
    font-weight: 700; letter-spacing: 1px;
}}
QPushButton#txStopBtn:hover {{ background-color: #b85c00; }}
/* Voice callout toggle. Quiet when speaking is enabled (it is the normal
   state); amber when muted, because a muted callout during a flight is the
   thing an operator would want to notice. */
QPushButton#voiceBtn[muted="false"] {{
    background-color: {COL_PANEL_HI}; border-color: {COL_OK}; color: {COL_OK};
    font-weight: 700;
}}
QPushButton#voiceBtn[muted="true"] {{
    background-color: {COL_WARN}; border-color: #7a3d00; color: #ffffff;
    font-weight: 700;
}}
QPushButton#logBtn[logging="true"] {{
    background-color: #a05000; border-color: #7a3d00; color: #ffffff;
}}
QComboBox, QSpinBox, QDoubleSpinBox {{
    background-color: {COL_PANEL_HI};
    border: 1px solid {COL_BORDER};
    border-radius: 5px;
    padding: 5px 8px;
    selection-background-color: {COL_ACCENT};
}}
QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover {{ border-color: {COL_ACCENT}; }}
QComboBox QAbstractItemView {{
    background-color: {COL_PANEL_HI};
    border: 1px solid {COL_BORDER};
    selection-background-color: {COL_ACCENT};
    selection-color: #ffffff;
}}
QPlainTextEdit {{
    background-color: #ffffff;
    border: 1px solid {COL_BORDER};
    border-radius: 5px;
    font-family: 'Consolas', 'DejaVu Sans Mono', monospace;
    font-size: 9pt;
    color: {COL_TEXT};
}}
QCheckBox {{ spacing: 8px; }}
QScrollBar:vertical {{
    background: {COL_BG}; width: 12px; margin: 0;
}}
QScrollBar::handle:vertical {{
    background: {COL_BORDER}; border-radius: 6px; min-height: 30px;
}}
QScrollBar::handle:vertical:hover {{ background: #5b6a80; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QSplitter::handle {{ background: {COL_BORDER}; width: 3px; }}
QTabWidget::pane {{
    background: {COL_PANEL};
    border: 1px solid {COL_BORDER};
    border-radius: 6px;
    top: -1px;
}}
QTabBar::tab {{
    background: {COL_BG};
    color: {COL_TEXT_DIM};
    border: 1px solid {COL_BORDER};
    border-bottom: none;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    padding: 5px 14px;
    margin-right: 2px;
    font-weight: 600;
}}
QTabBar::tab:selected {{ background: {COL_PANEL}; color: {COL_ACCENT}; }}
QTabBar::tab:hover {{ color: {COL_TEXT}; }}
"""


# ---------------------------------------------------------------------------
# Small reusable widgets
# ---------------------------------------------------------------------------

def _fit(button, widest: str = "", letter_spaced: bool = False) -> None:
    """Fix a button's width to the widest label it will ever show.

    Measured from the *polished* widget, so the stylesheet's font weight and
    padding are included. Computing this from fontMetrics() before polish gives
    a width narrower than the text, which is what clipped these labels when two
    controls were added to the connection bar.

    *widest* is the longest label the button ever displays, so a toggle does not
    resize itself -- and shift its neighbours -- when it flips.
    """
    original = button.text()
    if widest:
        button.setText(widest)
    button.ensurePolished()
    width = button.sizeHint().width()
    if widest:
        button.setText(original)
    # sizeHint() ignores the stylesheet's letter-spacing, so the one button
    # that uses it needs a pixel per character on top. The rest do not, and
    # handing every button that slack is what overflowed the bar.
    # The letter-spaced button is also font-weight 800, heavier than the 600
    # sizeHint() measured, so it needs two pixels a character, not one.
    slack = 6 + (2 * len(widest or original) if letter_spaced else 0)
    button.setFixedWidth(width + slack)


class ReadoutTile(QFrame):
    """A single labelled numeric readout ("ALTITUDE  1234.5 m").

    ``set_level`` recolours the value for normal / warning / alert conditions —
    used for battery voltage, satellite count and link staleness.
    """

    LEVEL_COLORS = {"normal": COL_TEXT, "ok": COL_OK, "warn": COL_WARN, "alert": COL_ALERT}

    def __init__(self, caption: str, unit: str = "", value_color: str = COL_TEXT,
                 value_pt: int = 17, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFrameShape(QFrame.NoFrame)
        self.setStyleSheet(
            "QFrame { background-color: %s; border: 1px solid %s; border-radius: 5px; }"
            % (COL_PANEL_HI, COL_BORDER)
        )
        self._base_color = value_color
        self._unit = unit

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 3, 8, 3)
        layout.setSpacing(0)

        # The caption is stored in full and re-elided on every resize. A QLabel
        # with an Ignored size policy is free to be narrower than its text, and
        # silently cuts it mid-glyph -- which is how several tiles ended up
        # reading "CORRUPT/RE" and "NAV ALTITU". Eliding degrades to a visible
        # ellipsis instead, and the full text stays in the tooltip.
        self._caption_full = caption.upper()
        self.caption = QLabel(self._caption_full)
        caption_font = QFont()
        caption_font.setPointSize(8)
        caption_font.setBold(True)
        self.caption.setFont(caption_font)
        self._caption_pt = None
        self._apply_caption_style(self.CAPTION_PT[0])
        self.caption.setToolTip(self._caption_full)

        self.value = QLabel("--")
        value_font = QFont("Consolas")
        value_font.setPointSize(value_pt)
        value_font.setBold(True)
        self.value.setFont(value_font)
        self.value.setStyleSheet("color: %s;" % value_color)

        # Ignored horizontal policy: a QLabel otherwise reports its full
        # text width as a hard minimum, and eight of them side by side pin the
        # sidebar to a width no 1366 px laptop can satisfy.
        for label in (self.caption, self.value):
            label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout.addWidget(self.caption)
        layout.addWidget(self.value)

    def set_value(self, text: str) -> None:
        self.value.setText("%s %s" % (text, self._unit) if self._unit else text)

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt naming
        """Re-elide the caption to whatever width the tile now has."""
        super().resizeEvent(event)
        self._elide_caption()

    #: Caption point sizes to try, largest first, before falling back to
    #: eliding. One step is enough to rescue a caption that overruns by a few
    #: pixels; anything longer than that genuinely needs a shorter name.
    CAPTION_PT = (8, 7)

    def _elide_caption(self) -> None:
        avail = max(self.caption.width() - 2, 10)
        for size in self.CAPTION_PT:
            probe = QFont(self.caption.font())
            probe.setPointSize(size)
            probe.setBold(True)
            # Metrics come from a QFont built to match, because
            # QWidget.fontMetrics() reports the old font until Qt processes the
            # change -- checking it here would always test the previous size.
            if QFontMetrics(probe).horizontalAdvance(self._caption_full) <= avail:
                self._apply_caption_style(size)
                self.caption.setText(self._caption_full)
                return
        smallest = self.CAPTION_PT[-1]
        self._apply_caption_style(smallest)
        probe = QFont(self.caption.font())
        probe.setPointSize(smallest)
        probe.setBold(True)
        self.caption.setText(
            QFontMetrics(probe).elidedText(
                self._caption_full, Qt.ElideRight, avail)
        )

    def _apply_caption_style(self, point_size: int) -> None:
        """Set the caption's size via its stylesheet.

        The application stylesheet sets a font-size on QWidget, which beats
        anything passed to setFont(). Writing font-size into this widget's own
        stylesheet is the level that actually takes effect.
        """
        if getattr(self, "_caption_pt", None) == point_size:
            return
        self._caption_pt = point_size
        self.caption.setStyleSheet(
            "color: %s; font-size: %dpt; font-weight: 700;"
            % (COL_TEXT_DIM, point_size)
        )

    def set_level(self, level: str) -> None:
        color = self.LEVEL_COLORS.get(level, self._base_color)
        if level == "normal":
            color = self._base_color
        self.value.setStyleSheet("color: %s;" % color)


class StatusLight(QFrame):
    """A labelled indicator lamp for a latching event (pyro fired / safe).

    Deliberately shows three visual states rather than two: a lamp that is dark
    because no telemetry has arrived must not look the same as a lamp that is
    dark because the charge has not fired.
    """

    def __init__(self, caption: str, fired_text: str = "FIRED",
                 safe_text: str = "SAFE", parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFrameShape(QFrame.NoFrame)
        self.setStyleSheet(
            "QFrame { background-color: %s; border: 1px solid %s; border-radius: 5px; }"
            % (COL_PANEL_HI, COL_BORDER)
        )
        self._fired_text = fired_text
        self._safe_text = safe_text

        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 6, 9, 7)
        layout.setSpacing(3)

        caption_label = QLabel(caption.upper())
        caption_font = QFont()
        caption_font.setPointSize(8)
        caption_font.setBold(True)
        caption_label.setFont(caption_font)
        caption_label.setStyleSheet("color: %s;" % COL_TEXT_DIM)
        layout.addWidget(caption_label)

        self.lamp = QLabel("NO DATA")
        lamp_font = QFont()
        lamp_font.setPointSize(11)
        lamp_font.setBold(True)
        self.lamp.setFont(lamp_font)
        self.lamp.setAlignment(Qt.AlignCenter)
        self.lamp.setMinimumHeight(30)
        for label in (caption_label, self.lamp):
            label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout.addWidget(self.lamp)

        self.set_state(None)

    def set_state(self, fired: Optional[bool]) -> None:
        if fired is None:
            text, bg, fg = "NO DATA", "#dbe2ec", COL_TEXT_DIM
        elif fired:
            text, bg, fg = self._fired_text, COL_ALERT, "#ffffff"
        else:
            text, bg, fg = self._safe_text, COL_OK, "#ffffff"
        self.lamp.setText(text)
        self.lamp.setStyleSheet(
            "background-color: %s; color: %s; border-radius: 4px;" % (bg, fg)
        )


class ChartOverlay(QWidget):
    """Full-window dimmed overlay holding one enlarged chart.

    The chart is **reparented**, not copied. The very same StripChart object is
    lifted out of the grid and dropped into the overlay, so it keeps receiving
    add_point()/redraw() from the render loop with no extra plumbing and no risk
    of the enlarged view drifting out of sync with the small one. On close it
    goes back into the exact grid cell it came from.
    """

    def __init__(self, parent: QWidget) -> None:
        super().__init__(parent)
        self._chart: Optional["StripChart"] = None
        self._home = None          # (grid_layout, row, column)
        self.setObjectName("chartOverlay")
        # Needed so the dim is painted rather than inherited from the parent.
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setFocusPolicy(Qt.StrongFocus)
        self.hide()

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        # The frame is what "inside" means: a click landing outside it closes.
        self.frame = QFrame()
        self.frame.setObjectName("chartOverlayFrame")
        self.frame.setStyleSheet(
            "QFrame#chartOverlayFrame { background-color: %s;"
            " border: 1px solid %s; border-radius: 8px; }"
            % (COL_PANEL, COL_ACCENT)
        )
        inner = QVBoxLayout(self.frame)
        inner.setContentsMargins(10, 8, 10, 10)
        inner.setSpacing(6)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        self.hint = QLabel("Click outside this panel, or press Esc, to close")
        self.hint.setStyleSheet("color: %s;" % COL_TEXT_DIM)
        bar.addWidget(self.hint, 1)
        self.close_btn = QPushButton("CLOSE")
        self.close_btn.setFixedWidth(90)
        self.close_btn.clicked.connect(self.close_overlay)
        bar.addWidget(self.close_btn)
        inner.addLayout(bar)

        self.slot = QVBoxLayout()
        self.slot.setContentsMargins(0, 0, 0, 0)
        inner.addLayout(self.slot, 1)

        outer.addWidget(self.frame)

    # -- open / close ------------------------------------------------------

    def open_with(self, chart: "StripChart", grid, row: int, column: int) -> None:
        """Take *chart* out of *grid* and show it enlarged."""
        if self._chart is not None:
            return
        self._chart = chart
        self._home = (grid, row, column)
        grid.removeWidget(chart)
        self.slot.addWidget(chart)
        chart.show()
        chart.set_enlarged(True)
        self._relayout()
        self.show()
        self.raise_()
        self.setFocus(Qt.OtherFocusReason)

    def close_overlay(self) -> None:
        """Return the chart to its grid cell and hide."""
        if self._chart is None:
            self.hide()
            return
        chart, (grid, row, column) = self._chart, self._home
        self._chart = None
        self._home = None
        self.slot.removeWidget(chart)
        chart.set_enlarged(False)
        grid.addWidget(chart, row, column)
        chart.show()
        self.hide()

    @property
    def is_open(self) -> bool:
        return self._chart is not None

    # -- geometry / painting ----------------------------------------------

    def _relayout(self) -> None:
        parent = self.parentWidget()
        if parent is None:
            return
        self.setGeometry(parent.rect())
        w, h = parent.width(), parent.height()
        margin_x, margin_y = int(w * 0.06), int(h * 0.07)
        self.layout().setContentsMargins(margin_x, margin_y, margin_x, margin_y)

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt naming
        super().resizeEvent(event)
        self._relayout()

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt naming
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(6, 9, 13, 205))
        painter.end()

    # -- dismissal ---------------------------------------------------------

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt naming
        # Only a press on the dimmed area counts; presses inside the frame are
        # delivered to the chart itself and never reach here.
        if not self.frame.geometry().contains(event.pos()):
            self.close_overlay()
        else:
            super().mousePressEvent(event)

    def keyPressEvent(self, event) -> None:  # noqa: N802 - Qt naming
        if event.key() == Qt.Key_Escape:
            self.close_overlay()
        else:
            super().keyPressEvent(event)


class StripChart(pg.PlotWidget):
    """Scrolling time-series plot holding its own data buffers.

    Emits :attr:`clicked` on a clean left click so the dashboard can enlarge it.

    Data is appended by :meth:`add_point` (cheap, called per packet) and drawn by
    :meth:`redraw` (called by the render timer).  The two are separate so packet
    arrival rate and repaint rate are independent.

    X axis is *mission time* in seconds taken from the packet TIMESTAMP field,
    falling back to ground-station elapsed time when the flight computer sends a
    timestamp that cannot be interpreted.
    """

    #: Emitted with ``self`` on a clean left click (no drag, no hold).
    clicked = pyqtSignal(object)

    def __init__(self, title: str, y_label: str,
                 series: Sequence[Tuple[str, str]],
                 parent: Optional[QWidget] = None,
                 legend: bool = True,
                 min_y_span: float = 1.0) -> None:
        super().__init__(parent)
        self._press_pos = None
        self._press_t = 0.0
        self._base_title = title
        self._base_grid_alpha = 0.22
        self.setTitle(title, color=COL_TEXT, size="10pt")
        self.setLabel("left", y_label, color=COL_TEXT_DIM)
        self.setLabel("bottom", "mission time", units="s", color=COL_TEXT_DIM)
        self.showGrid(x=True, y=True, alpha=GRID_ALPHA)
        self.setMenuEnabled(False)
        self.setMouseEnabled(x=True, y=True)
        self.setMinimumHeight(118)
        # A plot inside the scrollable left column must not take focus: Qt
        # responds by calling ensureWidgetVisible on the QScrollArea, which
        # silently scrolls the payload readouts out of view.
        self.setFocusPolicy(Qt.NoFocus)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.getPlotItem().setContentsMargins(4, 4, 10, 4)

        #: Narrowest Y range the autoscale may zoom to, in this chart's units.
        #: Stops the view collapsing onto sensor noise when the vehicle is
        #: stationary -- see _autoscale_y().
        self.min_y_span = float(min_y_span)
        self._last_y_autoscale = 0.0
        # Columns, not lists. See _append_sample: redraw hands pyqtgraph a
        # numpy VIEW of these, which allocates nothing, where slicing a
        # Python list allocated a fresh 40,000-element list per series per
        # frame.
        self._n = 0
        self._cap = 4096
        self._x = np.empty(self._cap, dtype=np.float64)
        #: Count of samples whose x had to be clamped to keep the series
        #: non-decreasing. Non-zero means a caller passed an unordered clock.
        self.bad_x = 0
        self._series_names: List[str] = [name for name, _ in series]
        self._y: Dict[str, Any] = {name: np.empty(self._cap, dtype=np.float64)
                                   for name, _ in series}
        self._curves: Dict[str, pg.PlotDataItem] = {}

        if len(series) > 1 and legend:
            # Anchored top-left (clear of the Y tick labels): the right-hand
            # corner is where the newest samples arrive and would be covered.
            self.addLegend(
                offset=(58, 10), labelTextColor=COL_TEXT,
                verSpacing=-3,
                brush=pg.mkBrush(255, 255, 255, 215),
                pen=pg.mkPen(COL_BORDER, width=1),
            )

        for name, color in series:
            curve = self.plot(
                [], [],
                pen=pg.mkPen(color, width=TRACE_WIDTH_PX),
                name=name if (len(series) > 1 and legend) else None,
                autoDownsample=True,
                clipToView=True,
            )
            self._curves[name] = curve

    # -- data ---------------------------------------------------------------

    def add_point(self, x: float, values: Dict[str, float]) -> None:
        """Append one sample.  Non-finite values are stored as NaN (gap in line).

        The x series is kept non-decreasing. Callers are expected to pass the
        dashboard's shared monotonic plot clock, but a chart must not be able to
        render garbage if one ever does not: a single backward x makes the
        polyline double back across the plot and breaks both the bisect window
        search here and pyqtgraph's clipToView, which is exactly the "scattered
        and disordered" failure this guard exists to prevent.
        """
        if not math.isfinite(x):
            self.bad_x += 1
            x = self._x[self._n - 1] if self._n else 0.0
        elif self._n and x < self._x[self._n - 1]:
            self.bad_x += 1
            x = self._x[self._n - 1]

        # Compact on the DISPLAY cap, not on capacity: the arrays are
        # deliberately larger than the window so compaction is amortised,
        # but the series itself must still hold at most MAX_PLOT_POINTS.
        if self._n >= self._cap or self._n > MAX_PLOT_POINTS + _COMPACT_SLACK:
            self._make_room()
        i = self._n
        self._x[i] = x
        for name in self._series_names:
            value = values.get(name, float("nan"))
            if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
                value = float("nan")
            self._y[name][i] = float(value)
        self._n = i + 1

    def _make_room(self) -> None:
        """Grow, or compact the window down to MAX_PLOT_POINTS.

        Compaction moves the newest MAX_PLOT_POINTS to the front in one
        memmove rather than dropping one sample per append, which would be
        O(n) on every packet once the cap is reached.
        """
        if self._n <= MAX_PLOT_POINTS and self._cap < MAX_PLOT_POINTS + _COMPACT_SLACK:
            self._cap = min(MAX_PLOT_POINTS + _COMPACT_SLACK,
                            max(4096, self._cap * 2))
            grown = np.empty(self._cap, dtype=np.float64)
            grown[:self._n] = self._x[:self._n]
            self._x = grown
            for name in self._series_names:
                grown = np.empty(self._cap, dtype=np.float64)
                grown[:self._n] = self._y[name][:self._n]
                self._y[name] = grown
            return
        keep = MAX_PLOT_POINTS
        start = self._n - keep
        self._x[:keep] = self._x[start:self._n]
        for name in self._series_names:
            self._y[name][:keep] = self._y[name][start:self._n]
        self._n = keep

    def clear_data(self) -> None:
        self._n = 0
        self.bad_x = 0
        self._last_y_autoscale = 0.0
        # _n = 0 is the clear: the arrays are reused, so clearing costs
        # nothing and the next session does not reallocate them.
        for name in self._series_names:
            self._curves[name].setData([], [])

    # -- click to enlarge ---------------------------------------------------

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt naming
        if event.button() == Qt.LeftButton:
            self._press_pos = event.pos()
            self._press_t = time.monotonic()
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802 - Qt naming
        # pyqtgraph handles the event first, so a drag still pans normally; the
        # click is only recognised when nothing was dragged.
        super().mouseReleaseEvent(event)
        press, self._press_pos = self._press_pos, None
        if press is None or event.button() != Qt.LeftButton:
            return
        moved = (event.pos() - press).manhattanLength()
        held = time.monotonic() - self._press_t
        if moved <= CLICK_SLOP_PX and held <= CLICK_MAX_S:
            self.clicked.emit(self)

    def set_enlarged(self, enlarged: bool) -> None:
        """Adjust presentation for the enlarged view.

        Only cosmetic: denser gridlines and more tick detail, which are wasted
        pixels at thumbnail size but the whole point when reading values off a
        full-window chart.
        """
        # Wrapped: this is presentation only, and pyqtgraph's axis style keys
        # have moved between releases. A cosmetic call must never be able to
        # abort the reparenting that actually opens or closes the overlay.
        try:
            alpha = 0.34 if enlarged else self._base_grid_alpha
            self.showGrid(x=True, y=True, alpha=alpha)
            plot = self.getPlotItem()
            for axis in ("left", "bottom"):
                plot.getAxis(axis).setStyle(
                    tickTextOffset=6 if enlarged else 3,
                    tickLength=-9 if enlarged else -5,
                )
            if self._base_title:
                self.setTitle(self._base_title, color=COL_TEXT,
                              size="13pt" if enlarged else "10pt")
        except Exception:
            pass

    # -- rendering ----------------------------------------------------------

    def redraw(self, window_s: float, autoscale_y: bool = True) -> None:
        """Redraw the trailing *window_s* seconds of data."""
        if not self._n:
            return
        latest = float(self._x[self._n - 1])
        # Before the buffer holds a full window, show everything from the first
        # sample rather than padding the view with empty pre-launch time.
        cutoff = max(latest - float(window_s), float(self._x[0]))
        # bisect is valid because add_point guarantees _x is non-decreasing.
        # Without that guarantee this search returns a meaningless index and
        # pyqtgraph's clipToView (which also assumes sorted x) mis-slices the
        # series, scattering the trace.
        start = int(np.searchsorted(self._x[:self._n], cutoff, side="left"))
        if start >= self._n:
            start = max(0, self._n - 1)

        # Views, not copies: numpy slicing allocates nothing, so a redraw
        # costs no memory however long the series is.
        xs = self._x[start:self._n]
        for name in self._series_names:
            self._curves[name].setData(xs, self._y[name][start:self._n])

        self.setXRange(cutoff, max(latest, cutoff + 1e-3), padding=0.01)
        if autoscale_y:
            # Rate-limited: the Y range is recomputed at most every
            # AUTOSCALE_MIN_INTERVAL_S, so noisy input cannot make the UI thrash.
            now = time.monotonic()
            if (now - self._last_y_autoscale) >= AUTOSCALE_MIN_INTERVAL_S:
                self._last_y_autoscale = now
                self._autoscale_y(start)
        else:
            self.disableAutoRange(axis="y")

    def _autoscale_y(self, start: int) -> None:
        """Fit Y to the visible data, but never below :attr:`min_y_span`.

        pyqtgraph's own autorange has no lower bound, which is a problem for a
        vehicle sitting still.  A stationary barometer produces a flat reading
        plus a few tenths of a metre of noise; once any real variation (a
        power-on settling transient, a hop, a pressure step) scrolls out of the
        trailing window, unbounded autorange zooms into that noise until it
        fills the full height of the plot.  The trace is unchanged and still
        perfectly ordered, but it *looks* like a scattered, disordered mess --
        and because the window is 60 s, it happens abruptly at the 60 s mark.

        Clamping the span to a physically meaningful minimum keeps sensor noise
        rendering as a small wiggle about the centre, which is what it is.
        """
        lo = None
        hi = None
        for name in self._series_names:
            window = self._y[name][start:self._n]
            if window.size == 0:
                continue
            finite = window[np.isfinite(window)]
            if finite.size == 0:
                continue
            low, high = float(finite.min()), float(finite.max())
            lo = low if lo is None else min(lo, low)
            hi = high if hi is None else max(hi, high)

        if lo is None:                      # nothing finite in view
            self.enableAutoRange(axis="y")
            return

        span = hi - lo
        if span < self.min_y_span:
            centre = (hi + lo) / 2.0
            half = self.min_y_span / 2.0
            lo, hi = centre - half, centre + half
        else:
            pad = span * 0.08
            lo, hi = lo - pad, hi + pad
        self.setYRange(lo, hi, padding=0)


class GpsTrackPlot(pg.PlotWidget):
    """Lat/Lon ground track: a faint path plus a bright marker at the last fix."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setTitle("Ground track", color=COL_TEXT, size="10pt")
        self.setLabel("left", "latitude", units="°", color=COL_TEXT_DIM)
        self.setLabel("bottom", "longitude", units="°", color=COL_TEXT_DIM)
        self.showGrid(x=True, y=True, alpha=GRID_ALPHA)
        # A stationary vehicle spans ~1e-6 degrees, so pyqtgraph labels every
        # tick to 8 significant figures. A smaller tick font buys back some
        # room; the exact position is on the LATITUDE / LONGITUDE tiles above,
        # so this axis only has to convey the shape and scale of the track.
        # (setTickDensity was tried here and made the latitude axis denser
        # rather than sparser, so it is deliberately not used.)
        tick_font = QFont()
        tick_font.setPointSize(7)
        for axis_name in ("bottom", "left"):
            self.getAxis(axis_name).setStyle(
                tickFont=tick_font, tickTextOffset=3, autoExpandTextSpace=True)
        self.setMenuEnabled(False)
        self.setMinimumHeight(118)
        self.setFocusPolicy(Qt.NoFocus)   # see StripChart: keeps the column put

        self._lats: List[float] = []
        self._lons: List[float] = []

        self._track = self.plot(
            [], [], pen=pg.mkPen(COL_ACCENT, width=2.0),
            symbol="o", symbolSize=3.5,
            symbolBrush=pg.mkBrush(COL_ACCENT), symbolPen=None,
        )
        self._current = self.plot(
            [], [], pen=None, symbol="+", symbolSize=16,
            symbolPen=pg.mkPen(COL_ALERT, width=2.5),
        )
        self._dirty = False

    def add_fix(self, lat: float, lon: float) -> None:
        self._lats.append(lat)
        self._lons.append(lon)
        if len(self._lats) > MAX_PLOT_POINTS:
            del self._lats[:len(self._lats) - MAX_PLOT_POINTS]
            del self._lons[:len(self._lons) - MAX_PLOT_POINTS]
        self._dirty = True

    def clear_data(self) -> None:
        self._lats.clear()
        self._lons.clear()
        self._track.setData([], [])
        self._current.setData([], [])
        self._dirty = False

    def redraw(self) -> None:
        if not self._dirty or not self._lats:
            return
        self._dirty = False
        # Draw at most GROUND_TRACK_MAX_DRAWN points of the history (every
        # step-th fix, plus the newest). Handing pyqtgraph the whole history
        # -- up to MAX_PLOT_POINTS, a line and a dot per fix, on every render
        # -- grew to 57 ms per redraw at 40,000 fixes, 15 times a second:
        # the GUI thread saturated about half an hour into a 20 Hz session.
        # The panel is ~300 px wide, so 2,000 points draw the same shape.
        n = len(self._lats)
        step = max(1, -(-n // GROUND_TRACK_MAX_DRAWN))
        lons = self._lons[::step]
        lats = self._lats[::step]
        if (n - 1) % step:
            lons.append(self._lons[-1])
            lats.append(self._lats[-1])
        self._track.setData(np.asarray(lons), np.asarray(lats))
        self._current.setData([self._lons[-1]], [self._lats[-1]])


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class Dashboard(QMainWindow):
    """The GCS main window.  Owns the serial thread and the CSV logger thread."""

    def __init__(self, log_dir: str = "logs") -> None:
        super().__init__()
        self.setWindowTitle("Ground Control Station — CanSat / Rocketry Telemetry")
        self.resize(1680, 980)
        self.setMinimumSize(1180, 720)

        # --- live state (GUI thread only) ----------------------------------
        self.latest: Optional[TelemetryPacket] = None
        self.first_mission_time: Optional[float] = None
        # Shared monotonic plot clock -- see _plot_time().
        self._last_mission_time: Optional[float] = None
        self._last_plot_time: float = 0.0
        self._plot_time_offset: float = 0.0
        self._time_resets: int = 0
        self.session_start = time.time()
        self.last_packet_epoch: Optional[float] = None
        self.recv_times: deque = deque(maxlen=1000)   # for packets/sec
        self.session_packets = 0
        self.total_frames = 0
        self.valid_packets = 0
        self.corrupt_packets = 0
        self.resyncs = 0
        #: Frames that passed the checksum but failed the physical bounds check.
        self.rejected_packets = 0
        #: XBee API frames whose own checksum failed -- a separate layer from
        #: the telemetry checksum and from the bounds check.
        self.api_frame_errors = 0
        self.logging_enabled = False
        self.is_connected = False
        self._readouts_dirty = False
        #: True once the operator has pressed START TELEMETRY. Deliberately
        #: False at launch: connecting the port and ingesting telemetry are
        #: separate decisions, so a link can be opened and checked before the
        #: dashboard starts consuming what comes over it.
        self.telemetry_active = False
        self._was_stale = False
        self._last_fsm: Optional[int] = None
        #: True after TX STOP until the next valid packet; suppresses stale alarm.
        self._tx_cmd_stopped = False
        self._tx_start_time: Optional[float] = None
        self._tx_stop_time:  Optional[float] = None
        #: PAYLOAD_TYPE seen in the stream; drives the auto-detected panel.
        self._detected_payload: str = ""

        # --- worker threads --------------------------------------------------
        # One worker per radio. They are independent threads with independent
        # ports: either can be connected, dropped or reconnected without
        # touching the other, which is what the alternating-destination setup
        # requires.
        # They share one raw-CSV clock, because they hear the same vehicle.
        raw_csv_clock = RawCsvClock()
        self.serial_workers = {
            rid: SerialWorker(self, raw_csv_clock) for rid in RADIO_IDS}
        #: RX1 keeps the old attribute name -- it is the one the --port CLI
        #: flag and existing call sites address.
        self.serial_worker = self.serial_workers["RX1"]

        #: Reassembles the two partial streams into one ordered sequence. All
        #: charts, tiles, the attitude widget and the CSV are fed from its
        #: output, never from a worker directly, so there is exactly one
        #: chronological view of the flight.
        self.merger = PacketMerger(on_warning=self._on_merge_warning,
                                   on_gap=self._on_merge_gap)
        # Routine (LoRa-routed) gaps waiting to be summarised: count, the
        # packet_count range they span, and when this batch started.
        self._routine_gaps = 0
        self._routine_gap_first: Optional[int] = None
        self._routine_gap_last: Optional[int] = None
        self._routine_gap_since = time.time()
        # Repeats of an ongoing anomaly, collapsed the same way. The first one
        # after a quiet period is never banked -- it goes straight out.
        self._anomaly_last_logged = 0.0
        self._anomaly_repeats = 0
        self._anomaly_first: Optional[int] = None
        self._anomaly_last: Optional[int] = None
        self._anomaly_packets = 0

        #: Per-radio connection state and arrival times, for the row status.
        self.radio_state = {
            rid: {"connected": False, "last_epoch": None, "recv": deque(),
                  "stats": (0, 0, 0, 0, 0, 0)}
            for rid in RADIO_IDS
        }
        self.csv_logger = CsvLoggerThread(log_dir=log_dir, parent=self)

        # Spoken altitude. Its own thread, because an utterance blocks for
        # two to three seconds and the GUI thread cannot be away that long.
        self.callout = VoiceCallout(parent=self)
        #: Operator's mute switch. Unmuted by default, so the flight it was
        #: built for is never silent because someone forgot a button; the
        #: cost is that a long pad wait hears the altitude every 3 s until
        #: VOICE MUTED is pressed.
        self.callouts_muted = False
        #: Whether the callout gate was open on the previous tick, so the
        #: transitions (and only the transitions) reach the event log.
        self._callout_armed = False

        self._build_ui()

        # Non-modal diagnostics window, created hidden. Parented to the main
        # window so it closes with it.
        self.diagnostics = DiagnosticsWindow(self)
        # Live tabular view of the session CSV. Fed from the logger's
        # row_written signal, never by re-reading the file.
        self.csv_table = CsvTableWindow(self)
        # Every position fix of this session, filled from on_packet whether
        # or not the map window is open -- so opening it mid-flight shows the
        # whole track, and the KML export has the full path to write.
        self.track_store = TrackStore()
        self.map_window = MapWindow(self.track_store, base_dir=os.getcwd(),
                                    parent=self)
        self.map_window.log_message.connect(self.append_event)

        self._wire_signals()

        # Logger runs for the whole session: the errors log is always active,
        # while CSV rows are only queued when the user enables logging.
        self.csv_logger.start()
        self.callout.start()
        for worker in self.serial_workers.values():
            worker.start()

        # --- timers ----------------------------------------------------------
        self.render_timer = QTimer(self)
        self.render_timer.timeout.connect(self._render)
        self.render_timer.start(int(1000 / RENDER_HZ))

        # Altitude callout cadence. Always running; the tick decides whether
        # there is anything to say, which keeps the flight-state gating in
        # one place rather than spread over start/stop transitions.
        self.callout_timer = QTimer(self)
        # Qt's default coarse timer may fire up to 5 % early or late, which
        # at 3 s is +/-150 ms: enough to make the cadence audibly uneven.
        self.callout_timer.setTimerType(Qt.PreciseTimer)
        self.callout_timer.timeout.connect(self._tick_altitude_callout)
        self.callout_timer.start(int(CALLOUT_INTERVAL_S * 1000))

        self.status_timer = QTimer(self)
        # Drains the merge buffer into the display. Separate from the render
        # timer because ordering and painting are different concerns: this one
        # decides what is ready, the render timer decides when to draw it.
        self.merge_timer = QTimer(self)
        self.merge_timer.timeout.connect(self._drain_merger)
        self.merge_timer.start(int(1000 / MERGE_DRAIN_HZ))

        self.status_timer.timeout.connect(self._update_link_status)
        self.status_timer.start(int(1000 / STATUS_HZ))

        # The attitude model runs on its own timer: it wants a higher, smoother
        # frame rate than the strip charts, and it is cheap (one 4x4 transform).
        self.attitude_timer = QTimer(self)
        self.attitude_timer.timeout.connect(self._render_attitude)
        self.attitude_timer.start(int(1000 / ATTITUDE_RENDER_HZ))

        # Resolve the initial vehicle choice so the panel titles and the 3D
        # model agree before any telemetry arrives.
        self._apply_payload_panel()

        # Once the first layout pass has run, park the left column at the top.
        QTimer.singleShot(0, lambda: self._left_scroll.verticalScrollBar().setValue(0))

        self.refresh_ports()
        self.append_event("Ground station ready. Select a port and press CONNECT.")
        self.append_event(
            "No radio? Run  python packet_sim.py  and connect to %s" % SIM_PORT_URL
        )

    # ==================================================================
    # UI construction
    # ==================================================================

    def _build_ui(self) -> None:
        pg.setConfigOptions(antialias=True, background=COL_PLOT_BG, foreground=COL_GRID)
        self.setStyleSheet(DAYLIGHT_QSS)

        root = QWidget()
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(8, 8, 8, 8)
        root_layout.setSpacing(8)

        root_layout.addWidget(self._build_connection_bar())

        # Right-hand side is itself split vertically: strip charts on top,
        # attitude + session summary below.  A splitter rather than a tab widget
        # so a reviewer can see the flight profile and the summary at the same
        # time, and still drag either to full height when they want detail.
        right = QSplitter(Qt.Vertical)
        right.addWidget(self._build_plot_grid())
        right.addWidget(self._build_analysis_row())
        right.setStretchFactor(0, 3)
        right.setStretchFactor(1, 1)
        right.setSizes([620, 300])

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_left_column())
        splitter.addWidget(right)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([616, 1064])
        root_layout.addWidget(splitter, 1)

        # Single-line raw frame readout, pinned to the bottom of the window and
        # above the status bar. Shows what actually arrived on the wire, valid
        # or not, which is the first thing you want during bring-up.
        self.raw_strip = RawPacketStrip()
        root_layout.addWidget(self.raw_strip)

        # Chart enlarge overlay: a child of the central widget so it can dim
        # and cover the whole dashboard without being a separate window.
        self.chart_overlay = ChartOverlay(root)
        self.chart_overlay.hide()

        self.statusBar().setStyleSheet(
            "QStatusBar { background: %s; color: %s; border-top: 1px solid %s; }"
            % (COL_PANEL, COL_TEXT_DIM, COL_BORDER)
        )
        self.statusBar().showMessage("Disconnected")

    # -- top bar ---------------------------------------------------------

    def _build_logo(self, filename: str, tooltip: str) -> Optional[QLabel]:
        """Load a header logo, scaled to :data:`LOGO_HEIGHT_PX` by height.

        Returns ``None`` if the asset is missing, so a checkout without the
        image files still starts normally rather than crashing on the header.

        The path is resolved relative to this file, not the working directory,
        because ``main.py`` can be launched from anywhere.
        """
        path = os.path.join(ASSETS_DIR, filename)
        if not os.path.isfile(path):
            return None
        pixmap = QPixmap(path)
        if pixmap.isNull():
            return None
        # scaledToHeight preserves the aspect ratio; the logos are never stretched.
        pixmap = pixmap.scaledToHeight(LOGO_HEIGHT_PX, Qt.SmoothTransformation)

        label = QLabel()
        label.setPixmap(pixmap)
        label.setToolTip(tooltip)
        # DAYLIGHT THEME NOTE. The college seal is a white medallion with dark
        # rim text -- artwork drawn for white paper. Against the old near-black
        # header its white disc was what separated it from the background; on a
        # light header that disc merges into the bar, the seal loses its edge
        # and the rim lettering floats. The logo pixels are NOT altered (that
        # would be recolouring someone's mark); instead it sits on an explicit
        # white plate, which is the background the artwork was drawn for. The
        # plate is the label's own background, so nothing moves: the extra 3 px
        # of padding is absorbed by the bar's existing margins.
        label.setFixedSize(pixmap.width() + 6, pixmap.height() + 4)
        label.setAlignment(Qt.AlignCenter)
        label.setStyleSheet(
            "background: #ffffff; border: 1px solid %s; border-radius: 4px;"
            % COL_BORDER
        )
        return label

    def _build_radio_row(self, radio_id: str) -> QWidget:
        """One radio's controls: port, baud, connect, and its own live status.

        Both radios get an identical row. They are genuinely independent -- one
        can be connected, dropped and reconnected while the other keeps
        delivering -- so nothing here is shared between them except the port
        list they are populated from.
        """
        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        tag = QLabel(radio_id)
        tag.setStyleSheet(
            "color: #ffffff; background: %s; border-radius: 3px;"
            " padding: 2px 7px; font-weight: 800;" % COL_ACCENT
        )
        layout.addWidget(tag)

        combo = QComboBox()
        combo.setEditable(True)
        # Sized to show a COM name or a socket:// URL in full; the dropdown and
        # the tooltip carry the longer device descriptions.
        combo.setMinimumWidth(200)
        combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLength)
        combo.setMinimumContentsLength(12)
        combo.setToolTip(
            "Serial device (COM7, /dev/ttyUSB0) or a pyserial URL such as\n"
            "socket://127.0.0.1:5555 for the synthetic packet generator.\n\n"
            "This radio receives only PART of the stream: the flight\n"
            "transmitter alternates between the two ground radios, so both\n"
            "must be connected to see every packet."
        )
        layout.addWidget(combo)

        rescan = QPushButton("RESCAN")
        _fit(rescan)
        rescan.setToolTip("Rescan available serial ports")
        layout.addWidget(rescan)

        layout.addWidget(QLabel("Baud:"))
        baud = QComboBox()
        baud.setEditable(True)
        baud.addItems(BAUD_RATES)
        baud.setCurrentText("9600")
        baud.setFixedWidth(92)
        layout.addWidget(baud)

        connect = QPushButton("CONNECT")
        connect.setObjectName("connectBtn")
        connect.setProperty("connected", "false")
        _fit(connect, "DISCONNECT")
        layout.addWidget(connect)

        # Per-radio status. This is a diagnostic, not decoration: losing one
        # radio now costs half the telemetry rather than a redundant copy, and
        # the shape of the loss (only odd counts arriving) is the clearest
        # signal of which one went down.
        status = QLabel("offline")
        status.setMinimumWidth(150)
        status.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        status.setStyleSheet("color: %s; font-size: 9pt;" % COL_TEXT_DIM)
        status.setToolTip(
            "This radio's own link: connection state, packet rate, and how\n"
            "long since it last delivered.\n\n"
            "A rate near zero on one radio while the other keeps running\n"
            "means half the stream is being lost -- the charts will show\n"
            "gaps where that radio's packets should have been."
        )
        layout.addWidget(status, 1)

        self.radio_widgets[radio_id] = {
            "row": row, "port": combo, "baud": baud,
            "connect": connect, "rescan": rescan, "status": status,
        }
        return row

    def _build_connection_bar(self) -> QWidget:
        box = QGroupBox("CONNECTION")
        box.setObjectName("connectionBox")

        # Logos flank the two control rows rather than sitting inside one of
        # them. A logo is 40 px and a control row is 28 px, so in the row the
        # logos were what set its height; beside the rows they are free, since
        # two rows plus spacing already come to 59 px.
        frame = QHBoxLayout(box)
        frame.setContentsMargins(10, 2, 10, 3)
        frame.setSpacing(10)

        self.team_logo = self._build_logo(
            "team_logo.png", "CU Jammu Astro — team logo")
        if self.team_logo is not None:
            frame.addWidget(self.team_logo, 0, Qt.AlignVCenter)

        outer = QVBoxLayout()
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(3)
        frame.addLayout(outer, 1)

        # Both radios on ONE row, in equal-width halves. Stacking them cost
        # 80 px of vertical space that came out of the charts below; there is
        # ample width at full screen, so width is the cheaper axis to spend.
        self.radio_widgets = {}
        radios = QHBoxLayout()
        radios.setContentsMargins(0, 0, 0, 0)
        radios.setSpacing(10)
        for index, radio_id in enumerate(RADIO_IDS):
            if index:
                # A rule between the halves, so it is unambiguous which
                # controls belong to which radio.
                divider = QFrame()
                divider.setFrameShape(QFrame.VLine)
                divider.setFixedWidth(1)
                divider.setStyleSheet("background: %s; border: none;" % COL_BORDER)
                radios.addWidget(divider)
            radios.addWidget(self._build_radio_row(radio_id), 1)
        outer.addLayout(radios)

        layout = QHBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        outer.addLayout(layout)

        # Kept as aliases so the rest of the dashboard, the --port CLI flag and
        # the existing tests keep addressing RX1 by its old names.
        self.port_combo = self.radio_widgets["RX1"]["port"]
        self.baud_combo = self.radio_widgets["RX1"]["baud"]
        self.connect_btn = self.radio_widgets["RX1"]["connect"]
        self.refresh_btn = self.radio_widgets["RX1"]["rescan"]

        # No leading spacer: this row now starts flush with the radio row above
        # it, since the team logo moved out into its own column.
        self.raw_csv_check = QCheckBox("RAW CSV")
        self.raw_csv_check.setToolTip(
            "Bench-test mode for flight firmware that sends bare CSV with no "
            "$TEAM_ID prefix and no *XX checksum.\n\n"
            "WARNING: that format carries no checksum, so packets corrupted on "
            "the air link cannot be detected and will be shown as valid.\n"
            "Leave this OFF for flight."
        )
        layout.addWidget(self.raw_csv_check)

        layout.addSpacing(10)
        self.log_btn = QPushButton("START LOGGING")
        self.log_btn.setObjectName("logBtn")
        self.log_btn.setProperty("logging", "false")
        _fit(self.log_btn, "START LOGGING")
        layout.addWidget(self.log_btn)

        self.diag_btn = QPushButton("DIAGNOSTICS")
        _fit(self.diag_btn)
        self.diag_btn.setToolTip(
            "Open the raw telemetry diagnostics table in a separate window. "
            "Shows every field of the most recent packet plus link statistics."
        )
        layout.addWidget(self.diag_btn)

        self.csv_table_btn = QPushButton("CSV TABLE")
        _fit(self.csv_table_btn)
        self.csv_table_btn.setToolTip(
            "Open the current logging session's CSV as a live table, one row "
            "per logged packet, with a filter box."
        )
        layout.addWidget(self.csv_table_btn)

        self.map_btn = QPushButton("MAP")
        _fit(self.map_btn)
        self.map_btn.setToolTip(
            "Open the live map: every GNSS fix of this session, per vehicle, "
            "over offline tiles from assets/maps/ (or an online source).\n\n"
            "Fixes are recorded whether or not this window is open."
        )
        layout.addWidget(self.map_btn)

        self.kml_btn = QPushButton("EXPORT KML")
        _fit(self.kml_btn)
        self.kml_btn.setToolTip(
            "Write this session's tracks to a KML file for Google Earth, "
            "with a time slider, launch/apogee/last-known markers and GNSS "
            "altitude.\n\nWorks while logging is running."
        )
        layout.addWidget(self.kml_btn)

        self.log_path_label = QLabel("CSV: not started")
        self.log_path_label.setSizePolicy(QSizePolicy.Ignored,
                                          QSizePolicy.Preferred)
        self.log_path_label.setStyleSheet("color: %s;" % COL_TEXT_DIM)
        self.log_path_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.log_path_label.setMinimumWidth(0)
        layout.addWidget(self.log_path_label, 1)

        self.conn_state_label = QLabel("● DISCONNECTED")
        self.conn_state_label.setStyleSheet("color: %s; font-weight: 700;" % COL_ALERT)
        layout.addWidget(self.conn_state_label)

        self.college_logo = self._build_logo(
            "college_logo.png", "Central University of Jammu")
        if self.college_logo is not None:
            frame.addWidget(self.college_logo, 0, Qt.AlignVCenter)

        return box

    # -- left column -----------------------------------------------------

    def _build_left_column(self) -> QWidget:
        """Left sidebar, laid out as TWO sub-columns so nothing needs scrolling.

        A single vertical stack of every panel came to roughly 1460 px, against
        about 680 px of usable height on a 1366x768 laptop — a 2:1 overshoot
        that no amount of padding trimming can close.  Splitting the sidebar
        into two side-by-side sub-columns halves the required height, and the
        two lowest-priority panels (display settings, event log) move out to the
        bottom-right tab strip entirely:

            sub-column A            sub-column B
            ------------            ------------
            Flight state            GNSS / NavIC + ground track
            Live telemetry          Link status
            Payload

        Both sub-columns fit inside one screenful at 768 px, which is what the
        operator needs: flight state, telemetry, GNSS, ground track and link
        status all visible at once, with no scrolling.
        """
        panel = QWidget()
        panel.setMinimumWidth(548)
        row = QHBoxLayout(panel)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(7)

        col_a = QWidget()
        left = QVBoxLayout(col_a)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(4)
        left.addWidget(self._build_fsm_banner())
        left.addWidget(self._build_readouts())
        left.addWidget(self._build_payload_panel())
        left.addStretch(1)

        col_b = QWidget()
        right = QVBoxLayout(col_b)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(6)
        right.addWidget(self._build_gps_panel())
        right.addWidget(self._build_link_panel())
        right.addWidget(self._build_voice_row())
        right.addStretch(1)

        col_a.setMinimumWidth(286)
        col_b.setMinimumWidth(254)
        row.addWidget(col_a, 6)
        row.addWidget(col_b, 5)

        # Safety net only: at heights below ~730 px the sidebar scrolls rather
        # than clipping.  At 768 and above no scrollbar appears at all.
        scroll = QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(560)
        self._left_scroll = scroll

        # START/STOP TELEMETRY and EJECT PAYLOAD are pinned BELOW the scroll
        # area, not inside it. A CanSat payload page pushes the scrolled
        # content past 800 px, which put these below the fold at every window
        # size that was tested -- and a control that stops ingesting telemetry
        # is not something an operator should have to scroll to find.
        wrapper = QWidget()
        outer = QVBoxLayout(wrapper)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(4)
        outer.addWidget(scroll, 1)
        outer.addWidget(self._build_command_panel(), 0)
        wrapper.setMinimumWidth(560)
        return wrapper

    def _build_fsm_banner(self) -> QWidget:
        box = QGroupBox("FLIGHT STATE")
        layout = QVBoxLayout(box)
        layout.setContentsMargins(8, 6, 8, 8)

        self.fsm_label = QLabel("NO DATA")
        fsm_font = QFont()
        fsm_font.setPointSize(21)
        fsm_font.setBold(True)
        self.fsm_label.setFont(fsm_font)
        self.fsm_label.setAlignment(Qt.AlignCenter)
        self.fsm_label.setMinimumHeight(44)
        self._style_fsm(None)
        layout.addWidget(self.fsm_label)
        return box

    def _build_readouts(self) -> QWidget:
        box = QGroupBox("LIVE TELEMETRY")
        grid = QGridLayout(box)
        grid.setContentsMargins(8, 8, 8, 8)
        grid.setSpacing(6)

        self.tile_team = ReadoutTile("Team ID", value_pt=15)
        self.tile_count = ReadoutTile("Packet count", value_pt=15)
        self.tile_mission = ReadoutTile("Mission time", value_pt=15)
        self.tile_alt = ReadoutTile("Altitude", "m", COL_ALT)
        self.tile_press = ReadoutTile("Pressure", "hPa", COL_PRESS)
        self.tile_temp = ReadoutTile("Temperature", "°C", COL_TEMP)
        self.tile_volt = ReadoutTile("Battery", "V", COL_VOLT)
        self.tile_sats = ReadoutTile("Satellites", "", COL_TEXT)

        for index, tile in enumerate(
            (
                self.tile_team, self.tile_count, self.tile_mission,
                self.tile_alt, self.tile_press, self.tile_temp,
                self.tile_volt, self.tile_sats,
            )
        ):
            grid.addWidget(tile, index // 2, index % 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        return box

    # -- vehicle-specific payload panels ---------------------------------

    def _build_payload_panel(self) -> QWidget:
        """Stacked CanSat / Rocket / generic panels, switched by PAYLOAD_TYPE.

        A ``QStackedWidget`` rather than show/hide so the layout height stays
        constant when the vehicle changes -- nothing below it jumps around.
        """
        self.payload_box = QGroupBox("SCIENTIFIC PAYLOAD")
        outer = QVBoxLayout(self.payload_box)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(6)

        self.payload_stack = QStackedWidget()
        self.payload_stack.addWidget(self._build_generic_page())   # index 0
        self.payload_stack.addWidget(self._build_cansat_page())    # index 1
        self.payload_stack.addWidget(self._build_rocket_page())    # index 2
        # Without an explicit floor the stack is the first thing the scrollable
        # column squeezes when the content is taller than the viewport, and the
        # panel collapses to a few pixels.  Each page declares its own minimum
        # height and _apply_payload_panel() applies the active one.
        self.payload_stack.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        outer.addWidget(self.payload_stack)

        # Sensor reset lives here rather than only in the Settings tab: between
        # bench runs the operator wants the payload traces cleared without
        # hunting for it, and it applies to both vehicle types.
        self.reset_sensors_btn = QPushButton("RESET SENSOR DATA")
        self.reset_sensors_btn.setFixedHeight(26)
        self.reset_sensors_btn.setToolTip(
            "Clear the payload sensor history for this session:\n"
            + ("particulate and reaction-wheel traces" if SHOW_WHEEL_RPM
               else "particulate traces")
            + ", all strip charts, the ground\n"
            "track, the attitude estimate and the link counters.\n"
            "The CSV log is NOT touched and keeps recording."
        )
        self.reset_sensors_btn.clicked.connect(self.reset_sensor_data)
        outer.addWidget(self.reset_sensors_btn)
        return self.payload_box

    def _build_generic_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        label = QLabel(
            "No vehicle-specific sensors in this stream.\n"
            "Legacy v1 packets carry the common telemetry only."
        )
        label.setWordWrap(True)
        label.setAlignment(Qt.AlignCenter)
        label.setStyleSheet("color: %s;" % COL_TEXT_DIM)
        label.setMinimumHeight(64)
        layout.addWidget(label)
        page.setMinimumHeight(80)
        return page

    def _build_cansat_page(self) -> QWidget:
        """CanSat: SPS30 air quality, recovery stage and, if SHOW_WHEEL_RPM,
        the reaction wheel."""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        # --- SPS30 particulate trio ----------------------------------------
        air_label = QLabel("AIR QUALITY — SPS30 (µg/m³)")
        air_font = QFont()
        air_font.setPointSize(8)
        air_font.setBold(True)
        air_label.setFont(air_font)
        air_label.setStyleSheet("color: %s; letter-spacing: 1px;" % COL_ACCENT)
        air_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout.addWidget(air_label)

        air_row = QHBoxLayout()
        air_row.setSpacing(6)
        self.tile_pm1 = ReadoutTile("PM1.0", "", COL_PM1, value_pt=13)
        self.tile_pm25 = ReadoutTile("PM2.5", "", COL_PM25, value_pt=13)
        self.tile_pm4 = ReadoutTile("PM4.0", "", COL_PM4, value_pt=13)
        self.tile_pm10 = ReadoutTile("PM10", "", COL_PM10, value_pt=13)
        for tile in (self.tile_pm1, self.tile_pm25, self.tile_pm4,
                     self.tile_pm10):
            # Equal stretch and a small floor: four tiles now share the column
            # width evenly without the last one being clipped. The floor comes
            # down from 56 because there is one more of them.
            tile.setMinimumWidth(44)
            air_row.addWidget(tile, 1)
        layout.addLayout(air_row)

        # Particulate time series.  The SPS30 is the scored science payload, so
        # its history matters as much as its instantaneous value -- the whole
        # point of flying it is the concentration profile through the descent.
        self.chart_pm = StripChart(
            "Particulates", "µg/m³",
            [("PM1.0", COL_PM1), ("PM2.5", COL_PM25),
             ("PM4.0", COL_PM4), ("PM10", COL_PM10)],
            legend=False,   # the colour-matched tiles above are the legend
            min_y_span=10.0,
        )
        self.chart_pm.setTitle(None)
        layout.addWidget(self.chart_pm)

        # --- recovery stage and (optionally) reaction wheel ------------------
        # Without the wheel the page keeps its height and the particulate
        # chart takes the wheel chart's share (its 84-96 px plus one spacing),
        # while Recovery gets a full-width row instead of half of one.
        self.tile_wheel = None
        self.chart_wheel = None
        if SHOW_WHEEL_RPM:
            self.chart_pm.setMinimumHeight(86)
            self.chart_pm.setMaximumHeight(104)
        else:
            self.chart_pm.setMinimumHeight(86 + 84 + 6)
            self.chart_pm.setMaximumHeight(104 + 96 + 6)

        wheel_row = QHBoxLayout()
        wheel_row.setSpacing(6)
        if SHOW_WHEEL_RPM:
            self.tile_wheel = ReadoutTile("Wheel RPM", "RPM", COL_WHEEL, value_pt=15)
            self.tile_wheel.setToolTip(
                "Active stabilisation reaction wheel speed.\n"
                "Signed: sign indicates spin direction. Saturates at ±1124 RPM."
            )
            wheel_row.addWidget(self.tile_wheel, 1)

        self.tile_recovery = ReadoutTile("Recovery", "", COL_TEXT, value_pt=15)
        self.tile_recovery.setToolTip(
            "Recovery sequencer stage: STOWED -> DROGUE -> PARAFOIL."
        )
        wheel_row.addWidget(self.tile_recovery, 1)
        layout.addLayout(wheel_row)

        if not SHOW_WHEEL_RPM:
            page.setMinimumHeight(336)
            return page

        # --- reaction wheel history ----------------------------------------
        self.chart_wheel = StripChart(
            "Reaction wheel RPM", "RPM", [("rpm", COL_WHEEL)],
            min_y_span=100.0,
        )
        # Compact: this page is pinned, so every pixel it takes is a pixel the
        # scrollable panels below lose. The RPM value is the primary readout;
        # the trace is here for trend, not for precise reading.
        self.chart_wheel.setMinimumHeight(84)
        self.chart_wheel.setMaximumHeight(96)
        self.chart_wheel.setTitle(None)
        layout.addWidget(self.chart_wheel)
        page.setMinimumHeight(336)
        return page

    def _build_rocket_page(self) -> QWidget:
        """Rocket: dual-stage recovery status lights."""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        caption = QLabel("DUAL-STAGE RECOVERY")
        caption_font = QFont()
        caption_font.setPointSize(8)
        caption_font.setBold(True)
        caption.setFont(caption_font)
        caption.setStyleSheet("color: %s; letter-spacing: 1px;" % COL_ACCENT)
        caption.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        layout.addWidget(caption)

        lights = QHBoxLayout()
        lights.setSpacing(6)
        self.light_solenoid = StatusLight("Solenoid")
        self.light_solenoid.setToolTip(
            "6 V solenoid latch, released at apogee to deploy the drogue."
        )
        lights.addWidget(self.light_solenoid)
        layout.addLayout(lights)

        self.recovery_summary = QLabel("Recovery sequence not started")
        self.recovery_summary.setAlignment(Qt.AlignCenter)
        self.recovery_summary.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.recovery_summary.setStyleSheet(
            "color: %s; background:#242c38; border-radius:4px; padding:5px;"
            % COL_TEXT_DIM
        )
        layout.addWidget(self.recovery_summary)
        # The stack reserves the tallest page's height (CanSat), so send the
        # slack to the bottom rather than letting it open gaps between rows.
        layout.addStretch(1)
        page.setMinimumHeight(138)
        return page

    def _build_gps_panel(self) -> QWidget:
        box = QGroupBox("GNSS")
        layout = QVBoxLayout(box)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        grid = QGridLayout()
        grid.setSpacing(6)
        self.tile_lat = ReadoutTile("Latitude", "", COL_TEXT, value_pt=13)
        self.tile_lon = ReadoutTile("Longitude", "", COL_TEXT, value_pt=13)
        self.tile_nav_alt = ReadoutTile("GNSS alt", "m", COL_TEXT, value_pt=13)
        grid.addWidget(self.tile_lat, 0, 0)
        grid.addWidget(self.tile_lon, 0, 1)
        # NAV TIME removed: with it gone, GNSS altitude takes the whole row and
        # its value no longer has to share a half-width tile.
        grid.addWidget(self.tile_nav_alt, 1, 0, 1, 2)
        layout.addLayout(grid)

        # Kept close to square: a ground track stretched vertically
        # misrepresents the shape of the trajectory at a glance.
        self.gps_plot = GpsTrackPlot()
        self.gps_plot.setMinimumHeight(150)
        self.gps_plot.setMaximumHeight(250)
        layout.addWidget(self.gps_plot)
        return box

    def _build_command_panel(self) -> QWidget:
        """Session controls: telemetry ingest and the uplink command.

        Deliberately not on the connection bar. That bar was already at its
        width limit, and more importantly EJECT transmits: it belongs somewhere
        an operator cannot hit it while reaching for CONNECT.
        """
        # A plain container, not a QGroupBox: a titled group costs ~40 px of
        # sidebar height in chrome for what is two buttons, and the sidebar has
        # none to spare. A thin rule separates the section instead.
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(0, 2, 0, 0)
        layout.setSpacing(2)

        rule = QFrame()
        rule.setFrameShape(QFrame.HLine)
        rule.setFixedHeight(1)
        rule.setStyleSheet("background: %s; border: none;" % COL_BORDER)
        layout.addWidget(rule)

        self.telemetry_btn = QPushButton("START TELEMETRY")
        self.telemetry_btn.setObjectName("telemetryBtn")
        self.telemetry_btn.setProperty("running", "false")
        self.telemetry_btn.setToolTip(
            "Start or stop ingesting telemetry.\n\n"
            "Separate from CONNECT: the port can be open and delivering\n"
            "packets while this is stopped, and nothing is charted,\n"
            "logged or fed to the attitude estimator until you press\n"
            "START. Stopping does not disconnect -- packets on the wire\n"
            "are simply ignored.\n\n"
            "Link Status keeps showing packet rate and age either way, so\n"
            "you can confirm the radio is delivering before you start."
        )

        self.tx_start_btn = QPushButton("ROCKET TX START (A)")
        self.tx_start_btn.setObjectName("txStartBtn")
        self.tx_start_btn.setEnabled(False)
        self.tx_start_btn.setToolTip(
            "UPLINK COMMAND — sends a single byte 0x41 ('A') to the rocket.\n\n"
            "Tells the flight computer to begin transmitting telemetry. The\n"
            "command is sent 3 times, 200 ms apart (safe to repeat).\n\n"
            "Routed through RX1 if connected, otherwise RX2."
        )

        self.tx_stop_btn = QPushButton("ROCKET TX STOP (B)")
        self.tx_stop_btn.setObjectName("txStopBtn")
        self.tx_stop_btn.setEnabled(False)
        self.tx_stop_btn.setToolTip(
            "UPLINK COMMAND — sends a single byte 0x42 ('B') to the rocket.\n\n"
            "Tells the flight computer to stop transmitting telemetry. The\n"
            "LoRa recovery beacon keeps running. Asks for confirmation.\n\n"
            "Routed through RX1 if connected, otherwise RX2."
        )

        self.eject_btn = QPushButton("EJECT PAYLOAD")
        self.eject_btn.setObjectName("ejectBtn")
        self.eject_btn.setEnabled(False)   # enabled once any radio connects
        self.eject_btn.setToolTip(
            "UPLINK COMMAND — transmits to the flight computer.\n\n"
            "Sends the single byte 'E' inside an XBee 0x10 Transmit Request.\n"
            "The FC fires pin 22 (drogue solenoid) unconditionally on receipt,\n"
            "regardless of flight state or whether the drogue already deployed.\n"
            "Asks for confirmation first; logs the exact command to the Event Log.\n\n"
            "Routed through RX1 if connected, otherwise RX2."
        )
        # Stacked, not side by side: this column is ~254 px wide, and two
        # buttons sharing that clip "START TELEMETRY" and "EJECT PAYLOAD".
        # Full width each also gives EJECT a deliberately large target that is
        # hard to hit by accident on the way to something else.
        for button in (self.telemetry_btn, self.tx_start_btn,
                       self.tx_stop_btn, self.eject_btn):
            button.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
            button.setMinimumHeight(28)
            layout.addWidget(button)
        return box

    def _build_link_panel(self) -> QWidget:
        box = QGroupBox("LINK STATUS")
        grid = QGridLayout(box)
        grid.setContentsMargins(8, 8, 8, 8)
        grid.setSpacing(6)

        self.tile_rate = ReadoutTile("Packet rate", "pkt/s", COL_ACCENT, value_pt=15)
        self.tile_age = ReadoutTile("Packet age", "s", COL_TEXT, value_pt=15)
        self.tile_total = ReadoutTile("Valid/Total", "", COL_TEXT, value_pt=15)
        self.tile_corrupt = ReadoutTile("Corrupt/Rej", "", COL_TEXT, value_pt=15)
        self.tile_corrupt.setToolTip(
            "Three independent failure counters, shown as C/R/A:\n\n"
            "  C  CORRUPT  - telemetry XOR checksum failed (bad RF hop)\n"
            "  R  REJECTED - checksum passed but a value is physically\n"
            "               impossible (bad sensor)\n"
            "  A  API      - the radio's own frame checksum failed (bad\n"
            "               serial link to the XBee)\n\n"
            "They are kept apart because each points at a different layer."
        )

        # RSSI is REAL data: the 802.15.4 0x80/0x81 receive frame carries the
        # signal strength of that packet. It is the strength at the module's
        # single RF port, so it describes the whole receive path, not one
        # antenna of the pair.
        self.tile_rssi = ReadoutTile("Signal", "dBm", COL_TEXT, value_pt=15)
        self.tile_rssi.setToolTip(
            "RSSI of the most recent received packet, in dBm.\n\n"
            "Read from the RSSI byte the radio puts in every 0x80/0x81 receive\n"
            "frame -- real per-packet hardware data, not an estimate. Shows --\n"
            "when the link delivers 0x90 frames, which carry no RSSI field.\n\n"
            "Typical XBee 3 PRO: about -30 dBm touching, -100 dBm at the noise\n"
            "floor. This is the strength at the module's single RF port, so it\n"
            "covers the whole receive path, not one antenna of the pair."
        )

        grid.addWidget(self.tile_rate, 0, 0)
        grid.addWidget(self.tile_age, 0, 1)
        grid.addWidget(self.tile_total, 1, 0)
        grid.addWidget(self.tile_rssi, 1, 1)
        # Corrupt/Rej spans the bottom row: its C/R/A triple is the longest
        # value in the panel, and the full width keeps it from clipping.
        grid.addWidget(self.tile_corrupt, 2, 0, 1, 2)
        # Even columns, so the two tiles in each upper row share the width.
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        # No status banner below the tiles any more. The row used to carry
        # "TELEMETRY STOPPED" / "LINK NOMINAL" / "!! TELEMETRY STALE !!", and a
        # one-second dropout flipped it red before the link had even finished
        # recovering, which read as "broken" to an operator glancing over.
        # Nothing it said is lost: ingestion state is the START/STOP TELEMETRY
        # button, staleness colours the PACKET AGE tile and is logged, and
        # link state is on the connection bar.

        self.tile_total.set_value("0/0")
        self.tile_corrupt.set_value("0/0/0")
        self.tile_rate.set_value("0.0")
        self.tile_age.set_value("--")
        return box

    def _build_voice_row(self) -> QWidget:
        """The spoken-altitude mute switch, kept in sight below LINK STATUS.

        Not in the Settings tab: a control that silences something during a
        flight has to be reachable in one click without hunting for a tab.
        """
        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        self.voice_btn = QPushButton()
        self.voice_btn.setObjectName("voiceBtn")
        self.voice_btn.setCheckable(False)
        self.voice_btn.clicked.connect(self.toggle_voice_callouts)
        self.voice_btn.setToolTip(
            "Spoken callouts, using the operating system's own offline "
            "speech engine.\n\n"
            "While telemetry is running the current altitude is read aloud "
            "every %.0f s in every flight state, pad included. Each flight-"
            "state change (e.g. LAUNCH_PAD to ASCENT) is announced the "
            "moment it is seen, ahead of the next altitude.\n\n"
            "MUTE silences both without stopping telemetry. An utterance "
            "already in progress finishes (under 3 s); no new one starts."
            % CALLOUT_INTERVAL_S
        )
        _fit(self.voice_btn, "VOICE MUTED")
        layout.addWidget(self.voice_btn)

        self.voice_state = QLabel("")
        self.voice_state.setStyleSheet("color: %s; font-size: 9pt;" % COL_TEXT_DIM)
        layout.addWidget(self.voice_state, 1)

        if not TTS_AVAILABLE:
            self.voice_btn.setEnabled(False)
            self.voice_state.setText("speech engine unavailable")
        self._apply_voice_state()
        return row

    def _build_settings_panel(self) -> QWidget:
        box = QWidget()
        grid = QGridLayout(box)
        grid.setContentsMargins(8, 8, 8, 8)
        grid.setSpacing(6)

        grid.addWidget(QLabel("Chart window (s)"), 0, 0)
        self.window_spin = QSpinBox()
        self.window_spin.setRange(5, 1800)
        self.window_spin.setValue(DEFAULT_WINDOW_S)
        self.window_spin.setSingleStep(5)
        grid.addWidget(self.window_spin, 0, 1)

        grid.addWidget(QLabel("Batt. warn (V)"), 1, 0)
        self.volt_spin = QDoubleSpinBox()
        self.volt_spin.setRange(0.0, 60.0)
        self.volt_spin.setDecimals(2)
        self.volt_spin.setSingleStep(0.1)
        self.volt_spin.setValue(DEFAULT_VOLTAGE_WARN)
        grid.addWidget(self.volt_spin, 1, 1)

        grid.addWidget(QLabel("Vehicle panel"), 2, 0)
        self.vehicle_combo = QComboBox()
        self.vehicle_combo.addItems(["Auto-detect", "CanSat", "Rocket"])
        self.vehicle_combo.setToolTip(
            "Which payload panel to show.\n"
            "Auto-detect follows the PAYLOAD_TYPE field in the incoming stream; "
            "the manual settings pin the panel regardless of what arrives."
        )
        self.vehicle_combo.currentIndexChanged.connect(self._apply_payload_panel)
        grid.addWidget(self.vehicle_combo, 2, 1)

        self.autoscroll_check = QCheckBox("Auto-scale Y axes")
        self.autoscroll_check.setChecked(True)
        grid.addWidget(self.autoscroll_check, 3, 0, 1, 2)

        self.clear_btn = QPushButton("Clear plots && counters")
        grid.addWidget(self.clear_btn, 4, 0, 1, 2)

        grid.setColumnStretch(1, 1)
        return box

    def _build_event_log(self) -> QWidget:
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(8, 8, 8, 8)
        self.event_log = QPlainTextEdit()
        self.event_log.setReadOnly(True)
        self.event_log.setMaximumBlockCount(EVENT_LOG_LINES)
        self.event_log.setMinimumHeight(96)
        layout.addWidget(self.event_log)
        return box

    # -- plot grid -------------------------------------------------------

    def _build_plot_grid(self) -> QWidget:
        container = QWidget()
        grid = QGridLayout(container)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(6)

        self.chart_alt = StripChart("Altitude", "m", [("alt", COL_ALT)],
                                    min_y_span=10.0)
        self.chart_press = StripChart("Pressure", "hPa", [("press", COL_PRESS)],
                                      min_y_span=2.0)
        self.chart_temp = StripChart("Temperature", "°C", [("temp", COL_TEMP)],
                                     min_y_span=2.0)
        self.chart_volt = StripChart("Battery voltage", "V", [("volt", COL_VOLT)],
                                     min_y_span=0.5)
        self.chart_acc = StripChart(
            "Accelerometer", "m/s²",
            [("X", COL_XYZ[0]), ("Y", COL_XYZ[1]), ("Z", COL_XYZ[2])],
            min_y_span=4.0,
        )
        self.chart_gyro = StripChart(
            "Gyroscope", "°/s",
            [("X", COL_XYZ[0]), ("Y", COL_XYZ[1]), ("Z", COL_XYZ[2])],
            min_y_span=20.0,
        )

        self.charts = [
            self.chart_alt, self.chart_press, self.chart_temp,
            self.chart_volt, self.chart_acc, self.chart_gyro,
        ]

        placements = [
            (self.chart_alt, 0, 0), (self.chart_press, 0, 1),
            (self.chart_temp, 1, 0), (self.chart_volt, 1, 1),
            (self.chart_acc, 2, 0), (self.chart_gyro, 2, 1),
        ]
        #: Where each chart lives in the grid, so the enlarge overlay can
        #: put it back exactly where it came from.
        self._chart_home = {}
        for chart, row, column in placements:
            grid.addWidget(chart, row, column)
            self._chart_home[chart] = (grid, row, column)
            chart.setCursor(Qt.PointingHandCursor)
            chart.setToolTip(
                'Click to enlarge. Drag to pan, wheel to zoom, '
                'double-click to auto-range.'
            )
            chart.clicked.connect(self.enlarge_chart)
        for row in range(3):
            grid.setRowStretch(row, 1)
        for col in range(2):
            grid.setColumnStretch(col, 1)
        return container

    # -- attitude + session summary row ----------------------------------

    def _build_analysis_row(self) -> QWidget:
        """Bottom-right row: live attitude model beside the session donut."""
        container = QWidget()
        outer = QVBoxLayout(container)
        outer.setContentsMargins(0, 0, 0, 0)
        row = QSplitter(Qt.Horizontal)
        row.setChildrenCollapsible(False)
        outer.addWidget(row)

        attitude_box = QGroupBox("VEHICLE ATTITUDE")
        self.attitude_box = attitude_box
        attitude_layout = QVBoxLayout(attitude_box)
        attitude_layout.setContentsMargins(8, 8, 8, 8)
        # SMOOTH is remembered in the map window's settings file
        # (MapWindow is given base_dir=os.getcwd(), file map_settings.json).
        self.attitude = AttitudeWidget(
            settings_path=os.path.join(os.getcwd(), "map_settings.json"))
        attitude_layout.addWidget(self.attitude)
        attitude_box.setMinimumWidth(248)
        row.addWidget(attitude_box)

        summary_box = QGroupBox("SESSION SUMMARY")
        summary_layout = QVBoxLayout(summary_box)
        summary_layout.setContentsMargins(8, 8, 8, 8)
        self.summary = SessionSummaryWidget()
        summary_layout.addWidget(self.summary)
        summary_box.setMinimumWidth(248)
        row.addWidget(summary_box)

        # Display settings and the event log live here rather than in the left
        # sidebar: they are the two panels an operator consults occasionally
        # rather than watching continuously, so they are the right things to
        # cost a tab click in exchange for GNSS and link status never scrolling.
        tabs = QTabWidget()
        tabs.setDocumentMode(True)
        tabs.addTab(self._build_event_log(), "Event log")
        tabs.addTab(self._build_settings_panel(), "Settings")
        tabs.setMinimumWidth(240)
        row.addWidget(tabs)
        row.setSizes([340, 340, 300])

        container.setMinimumHeight(186)
        return container

    # ==================================================================
    # Signal wiring
    # ==================================================================

    def _wire_signals(self) -> None:
        # Worker -> GUI.  These are cross-thread, so Qt delivers them queued on
        # the GUI event loop; the slots must stay short.
        # Every worker signal is tagged with the radio it came from, because
        # "which radio delivered this" is now diagnostic information rather
        # than an implementation detail.
        for radio_id, worker in self.serial_workers.items():
            worker.packet_received.connect(
                lambda pkt, rid=radio_id: self.on_radio_packet(pkt, rid))
            worker.bad_frame.connect(self.on_bad_frame)
            worker.rejected_frame.connect(self.on_rejected_frame)
            worker.stats_updated.connect(
                lambda *a, rid=radio_id: self.on_stats(rid, *a))
            worker.connection_changed.connect(
                lambda ok, msg, rid=radio_id:
                self.on_connection_changed(ok, msg, rid))
            worker.log_message.connect(
                lambda text, rid=radio_id: self.append_event("%s: %s" % (rid, text)))
        # Uplink signals from both workers: every command goes through RX1 if
        # it is connected, otherwise RX2.
        for worker in self.serial_workers.values():
            worker.command_sent.connect(self.on_command_sent)
            worker.transmit_status.connect(self.on_transmit_status)

        self.csv_logger.file_opened.connect(self.on_log_file_opened)
        # Every row the logger writes also lands in the live table.
        self.csv_logger.row_written.connect(self.csv_table.add_row)
        self.callout.error_occurred.connect(self._on_callout_error)
        self.csv_logger.error_occurred.connect(self.append_event)

        # Widgets -> GUI slots.
        for radio_id in RADIO_IDS:
            w = self.radio_widgets[radio_id]
            w["rescan"].clicked.connect(self.refresh_ports)
            w["connect"].clicked.connect(
                lambda _checked=False, rid=radio_id: self.toggle_connection(rid))
        self.log_btn.clicked.connect(self.toggle_logging)
        self.clear_btn.clicked.connect(self.clear_session)
        self.telemetry_btn.clicked.connect(self.toggle_telemetry)
        # Start stopped, and show it: the banner and the green START label are
        # set through the same path a button press uses.
        self._apply_telemetry_state()
        self.tx_start_btn.clicked.connect(self.on_tx_start_clicked)
        self.tx_stop_btn.clicked.connect(self.on_tx_stop_clicked)
        self.eject_btn.clicked.connect(self.on_eject_clicked)
        self.diag_btn.clicked.connect(self.toggle_diagnostics)
        self.csv_table_btn.clicked.connect(self.toggle_csv_table)
        self.map_btn.clicked.connect(self.toggle_map)
        self.kml_btn.clicked.connect(self.export_kml)

    # ==================================================================
    # Slots — connection control
    # ==================================================================

    def refresh_ports(self) -> None:
        """Rescan serial ports, preserving whatever the user had selected."""
        for radio_id in RADIO_IDS:
            self._refresh_one_port_combo(self.radio_widgets[radio_id]["port"])

    def _refresh_one_port_combo(self, combo) -> None:
        """Repopulate one radio's port list, keeping its current selection."""
        current = combo.currentText().strip()
        combo.blockSignals(True)
        combo.clear()
        for device, description in list_serial_ports():
            combo.addItem(description, device)
        # Always offer the simulator URL so testing needs no driver install.
        combo.addItem("%s  (packet_sim.py)" % SIM_PORT_URL, SIM_PORT_URL)
        combo.blockSignals(False)

        if current:
            index = combo.findData(current)
            if index < 0:
                index = combo.findText(current, Qt.MatchStartsWith)
            if index >= 0:
                combo.setCurrentIndex(index)
            else:
                combo.setEditText(current)

    def selected_port(self, radio_id: str = "RX1") -> str:
        """Resolve the combo selection to a device name or pyserial URL.

        The combo is editable, so the text may either be one of the discovered
        entries ("COM7 — USB Serial Device") whose ``itemData`` holds the real
        device name, or something the operator typed by hand ("socket://…").
        """
        combo = self.radio_widgets[radio_id]["port"]
        text = combo.currentText().strip()
        if not text:
            return ""
        index = combo.findText(text)
        if index >= 0:
            data = combo.itemData(index)
            if data:
                return str(data)
        return text

    def toggle_connection(self, radio_id: str = "RX1") -> None:
        """Connect or disconnect ONE radio, leaving the other alone."""
        worker = self.serial_workers[radio_id]
        widgets = self.radio_widgets[radio_id]

        if self.radio_state[radio_id]["connected"]:
            worker.request_disconnect()
            self.append_event("%s: disconnect requested." % radio_id)
            self.csv_logger.log_note("%s disconnect requested by operator" % radio_id)
            self._set_connect_button(False, radio_id)
            return

        port = self.selected_port(radio_id)
        if not port:
            QMessageBox.warning(self, "No port",
                                "Select or type a serial port for %s first."
                                % radio_id)
            return
        try:
            baud = int(widgets["baud"].currentText().strip())
        except ValueError:
            QMessageBox.warning(self, "Bad baud rate", "Baud rate must be a number.")
            return

        # Both radios carry the same wire format, so the raw-CSV setting is a
        # property of the flight firmware, not of one radio.
        raw_csv = self.raw_csv_check.isChecked()
        worker.set_raw_csv_mode(raw_csv, TEAM_ID_FALLBACK)
        if raw_csv:
            self.append_event(
                "RAW CSV mode ON — no telemetry checksum; corrupt packets "
                "cannot be detected. Bench testing only."
            )

        self.append_event("%s: connecting to %s @ %d baud…" % (radio_id, port, baud))
        self.csv_logger.log_note("%s connect requested: %s @ %d"
                                 % (radio_id, port, baud))
        worker.request_connect(port, baud)
        self._set_connect_button(True, radio_id)

    def _set_connect_button(self, connected: bool, radio_id: str = "RX1") -> None:
        button = self.radio_widgets[radio_id]["connect"]
        button.setText("DISCONNECT" if connected else "CONNECT")
        button.setProperty("connected", "true" if connected else "false")
        # Re-polish so the dynamic-property stylesheet rule takes effect.
        button.style().unpolish(button)
        button.style().polish(button)

    def on_connection_changed(self, connected: bool, message: str,
                              radio_id: str = "RX1") -> None:
        self.radio_state[radio_id]["connected"] = connected
        self._set_connect_button(connected, radio_id)

        # The headline state is "is any radio delivering", because that is what
        # decides whether the dashboard can show anything at all. Which of the
        # two is up is on their own rows.
        any_up = any(st["connected"] for st in self.radio_state.values())
        both_up = all(st["connected"] for st in self.radio_state.values())
        self.is_connected = any_up
        self.tx_start_btn.setEnabled(any_up)
        self.tx_stop_btn.setEnabled(any_up)
        self.eject_btn.setEnabled(any_up)

        if both_up:
            text, color = "● RX1+RX2", COL_OK
        elif any_up:
            live = next(r for r, st in self.radio_state.items() if st["connected"])
            # One radio alone sees only half the stream. That is a degraded
            # state, not a healthy one, and it is coloured accordingly.
            text, color = "● %s ONLY" % live, COL_WARN
        else:
            text, color = "● DISCONNECTED", COL_ALERT
        self.conn_state_label.setText(text)
        self.conn_state_label.setStyleSheet("color: %s; font-weight: 700;" % color)

        self.statusBar().showMessage("%s: %s" % (radio_id, message))
        self.append_event("%s: %s" % (radio_id, message))
        self._update_radio_rows()

    def _radio_summary(self) -> str:
        """One-line description of who is delivering, for the diagnostics table."""
        bits = []
        for radio_id in RADIO_IDS:
            state = self.radio_state[radio_id]
            n = self.merger.per_source.get(radio_id, 0)
            if not state["connected"]:
                bits.append("%s off" % radio_id)
            else:
                bits.append("%s %d" % (radio_id, n))
        last = self.latest.radio if self.latest is not None else ""
        return "%s%s" % (" / ".join(bits), ("  last: %s" % last) if last else "")

    def _update_radio_rows(self) -> None:
        """Refresh each radio's own status line."""
        now = time.time()
        for radio_id in RADIO_IDS:
            state = self.radio_state[radio_id]
            label = self.radio_widgets[radio_id]["status"]
            if not state["connected"]:
                label.setText("offline")
                label.setStyleSheet("color: %s; font-size: 9pt;" % COL_TEXT_DIM)
                continue
            rate = len(state["recv"]) / RATE_WINDOW_S if state["recv"] else 0.0
            last = state["last_epoch"]
            age = (now - last) if last is not None else None
            contributed = self.merger.per_source.get(radio_id, 0)
            if age is None:
                text = "connected — no packets yet"
                colour = COL_WARN
            else:
                # "merged", not "received": this is what this radio actually
                # contributed to the merged stream. Kept short so a six-figure
                # count still fits the half-width status label.
                text = ("%.1f pkt/s · %.1f s ago · %d merged"
                        % (rate, age, contributed))
                # Stale here means this radio specifically has gone quiet, which
                # costs half the stream even while the other keeps running.
                colour = COL_ALERT if age > STALE_AFTER_S else COL_OK
            label.setText(text)
            label.setStyleSheet("color: %s; font-size: 9pt; font-weight: 600;"
                                % colour)

    # ==================================================================
    # Slots — telemetry (hot path: keep these cheap!)
    # ==================================================================

    def on_radio_packet(self, packet: TelemetryPacket, radio_id: str) -> None:
        """One packet from one radio: stamp it and hand it to the merger.

        Nothing is charted or logged here. Each radio sees only part of the
        stream, so a packet is not ready to be displayed until the merger has
        decided where it belongs in the sequence.
        """
        state = self.radio_state[radio_id]
        state["last_epoch"] = packet.gs_recv_epoch
        state["recv"].append(packet.gs_recv_epoch)
        while state["recv"] and (packet.gs_recv_epoch - state["recv"][0]) > RATE_WINDOW_S:
            state["recv"].popleft()

        packet.radio = radio_id
        self.merger.add(packet, radio_id)

    def _drain_merger(self) -> None:
        """Emit whatever the merger says is now in order. Timer driven."""
        try:
            for packet, _radio in self.merger.drain():
                self.on_packet(packet)
        except Exception as exc:      # pragma: no cover - defensive
            self.append_event("Merge error: %r" % exc)

    def _on_merge_warning(self, text: str) -> None:
        """Surface a merge anomaly once, in the operator's own log."""
        self.append_event("MERGE: %s" % text)
        self.csv_logger.log_note("merge: %s" % text)

    @staticmethod
    def _is_routine_gap(first: int, last: int, lost: int) -> bool:
        """True for the one gap shape this flight's routing plan predicts.

        Exactly one packet_count, and that count routed to LoRa. Deliberately
        narrow: a two-count gap is not what the routing produces, so it stays
        loud even though one of its counts may be a multiple of the modulus.
        """
        if LORA_ROUTING_MODULUS <= 1:
            return False
        return lost == 1 and first == last and first % LORA_ROUTING_MODULUS == 0

    def _on_merge_gap(self, first: int, last: int, lost: int) -> None:
        """Decide how loudly to report one confirmed gap.

        The merger has already counted it -- ``missing`` and ``gaps`` are
        updated before this is called, for routine and unexpected alike. All
        that is decided here is what reaches the operator's log.
        """
        if not self._is_routine_gap(first, last, lost):
            self._report_unexpected_gap(first, last, lost)
            return

        if self._routine_gaps == 0:
            self._routine_gap_since = time.time()
            self._routine_gap_first = first
        self._routine_gap_last = last
        self._routine_gaps += 1
        if self._routine_gaps >= GAP_SUMMARY_MAX_PENDING:
            self._flush_routine_gaps()

    def _report_unexpected_gap(self, first: int, last: int, lost: int) -> None:
        """Log an unexpected gap now, or bank it if one was just reported.

        Not the expected pattern: a dropout, a corrupted frame, or anything
        else. The first one after a quiet period goes out immediately and in
        full -- that instant is the whole reason this branch exists.
        """
        now = time.time()
        if now - self._anomaly_last_logged < GAP_ANOMALY_QUIET_S:
            # The same anomaly, still going. Count it; the timer will say so.
            self._anomaly_repeats += 1
            self._anomaly_packets += lost
            if self._anomaly_first is None:
                self._anomaly_first = first
            self._anomaly_last = last
            return

        # Any routine gaps banked so far happened BEFORE this, and the log
        # would imply otherwise if they were emitted after it.
        self._flush_routine_gaps(before_anomaly=True)
        span = str(first) if first == last else "%d-%d" % (first, last)
        self._on_merge_warning(
            "UNEXPECTED gap -- packet_count %s never arrived (%d packet%s); "
            "charts will show a gap" % (span, lost, "" if lost == 1 else "s")
        )
        self._anomaly_last_logged = now

    def _flush_anomaly_repeats(self) -> None:
        """Emit one line for unexpected gaps that repeated since the last one."""
        if self._anomaly_repeats <= 0:
            return
        text = ("%d further unexpected gaps (packet_count %d-%d, %d packets) "
                "-- still losing data, not the routine 1-in-%d pattern"
                % (self._anomaly_repeats, self._anomaly_first,
                   self._anomaly_last, self._anomaly_packets,
                   LORA_ROUTING_MODULUS))
        self.append_event("MERGE: %s" % text)
        self.csv_logger.log_note("merge: %s" % text)
        self._anomaly_repeats = 0
        self._anomaly_first = None
        self._anomaly_last = None
        self._anomaly_packets = 0
        self._anomaly_last_logged = time.time()

    def _flush_routine_gaps(self, before_anomaly: bool = False) -> None:
        """Emit one summary line for the routine gaps banked so far."""
        if self._routine_gaps <= 0:
            return
        elapsed = max(time.time() - self._routine_gap_since, 0.0)
        text = ("%d routine gaps in %.0f s (packet_count %d-%d, each a single "
                "multiple of %d -- LoRa-routed, not received over XBee)"
                % (self._routine_gaps, elapsed,
                   self._routine_gap_first, self._routine_gap_last,
                   LORA_ROUTING_MODULUS))
        if before_anomaly:
            text += " [preceding the gap above]"
        self.append_event("MERGE: %s" % text)
        self.csv_logger.log_note("merge: %s" % text)
        self._routine_gaps = 0
        self._routine_gap_first = None
        self._routine_gap_last = None
        self._routine_gap_since = time.time()

    def _tick_routine_gap_summary(self) -> None:
        """Timer hook: emit either summary once its interval has elapsed."""
        now = time.time()
        if (self._routine_gaps > 0
                and now - self._routine_gap_since >= GAP_SUMMARY_INTERVAL_S):
            self._flush_routine_gaps()
        if (self._anomaly_repeats > 0
                and now - self._anomaly_last_logged >= GAP_ANOMALY_QUIET_S):
            self._flush_anomaly_repeats()

    def on_packet(self, packet: TelemetryPacket) -> None:
        """Store one validated packet.  No widget is touched here — see _render."""
        try:

            # Raw wire view and the diagnostics table. Both are plain setText
            # work; the table is skipped entirely while its window is hidden so
            # a closed diagnostics view costs nothing here.
            #
            # Link liveness is recorded either way: it describes the wire, not
            # the telemetry, and keeps PACKET RATE / PACKET AGE truthful (and
            # TELEMETRY STALE quiet) while ingestion is deliberately stopped.
            self.last_packet_epoch = packet.gs_recv_epoch
            self.recv_times.append(packet.gs_recv_epoch)

            if self._tx_cmd_stopped:
                self._tx_cmd_stopped = False

            # STOPPED: ignore the packet entirely. Nothing is charted, logged,
            # or fed to the attitude estimator -- the packet is dropped here.
            if not self.telemetry_active:
                return

            self.latest = packet
            self.session_packets += 1

            self.raw_strip.show_packet(packet.raw_frame)
            if self.diagnostics.isVisible():
                self.diagnostics.update_packet(
                    packet, voltage_warn=float(self.volt_spin.value())
                )

            # One shared x-axis value for every chart on this packet.
            x = self._plot_time(packet)

            self.chart_alt.add_point(x, {"alt": packet.altitude_m})
            self.chart_press.add_point(x, {"press": packet.pressure_hpa})
            self.chart_temp.add_point(x, {"temp": packet.temp_c})
            self.chart_volt.add_point(x, {"volt": packet.voltage_v})
            self.chart_acc.add_point(
                x, {"X": packet.acc_x, "Y": packet.acc_y, "Z": packet.acc_z}
            )
            self.chart_gyro.add_point(
                x, {"X": packet.gyro_x, "Y": packet.gyro_y, "Z": packet.gyro_z}
            )

            # Vehicle-specific series and panel switching.
            if packet.payload_type != self._detected_payload:
                self._detected_payload = packet.payload_type
                self._apply_payload_panel()
                self.append_event("Payload type detected: %s" % packet.payload_type)

            if packet.is_cansat:
                # Only chart the wheel when the frame actually reported it.
                # The raw-CSV format carries particulates but no actuator
                # telemetry, and a flat zero line reads as "wheel idle" rather
                # than "no such measurement".
                if (self.chart_wheel is not None
                        and getattr(packet, "has_actuator_data", True)):
                    self.chart_wheel.add_point(
                        x, {"rpm": float(packet.reaction_wheel_rpm)}
                    )
                self.chart_pm.add_point(x, {
                    "PM1.0": packet.pm1_0,
                    "PM2.5": packet.pm2_5,
                    "PM4.0": packet.pm4_0,
                    "PM10": packet.pm10,
                })

            # Attitude estimator and session summary get every packet; both are
            # cheap accumulate-only slots that repaint on their own timers.
            self.attitude.on_packet(packet)
            self.summary.on_packet(packet)

            if packet.has_fix:
                self.gps_plot.add_fix(packet.lat, packet.lon)
            # The map and the KML share one store, filled here so a fix is
            # never missed because a window happened to be closed. O(1).
            self.track_store.add_packet(packet)

            if (getattr(packet, "has_fsm_data", True)
                    and packet.fsm_state != self._last_fsm):
                previous = FSM_STATES.get(self._last_fsm, "—")
                changed = self._last_fsm is not None
                self._last_fsm = packet.fsm_state
                self.append_event(
                    "FSM %s → %s at T+%s"
                    % (previous, packet.fsm_name, packet.mission_time_hms)
                )
                # Spoken the moment it is seen, not on the altitude timer.
                # Queued behind an utterance in progress rather than dropped:
                # a transition is not superseded by the next one.
                if changed and not self.callouts_muted:
                    self.callout.announce_state(packet.fsm_name)

            if self.logging_enabled:
                self.csv_logger.log_packet(packet)

            self._readouts_dirty = True
        except Exception as exc:  # a display bug must never stop ingestion
            self.append_event("Packet handling error: %r" % exc)

    def _plot_time(self, packet: TelemetryPacket) -> float:
        """Return the shared x-axis value for this packet, in seconds.

        Every strip chart plots against this one number, so the charts can
        never disagree about the time base and a bug here cannot affect one
        chart differently from another.

        The value is derived from the raw ``MISSION_TIME_S`` float on the
        packet.  It is never parsed back out of ``MISSION_TIME_HMS`` or any
        other formatted string -- those are display-only, and re-deriving a
        coordinate from ``HH:MM:SS`` is precisely how an x-axis ends up
        wrapping every 60 seconds.

        The result is guaranteed non-decreasing.  If the source time base jumps
        backwards -- a flight-computer reboot, a restarted transmitter, or a
        different vehicle appearing on the link -- the plot clock carries on
        forward from where it was instead of drawing back across the chart.
        """
        mission = packet.mission_time_s
        if not math.isfinite(mission):
            # No usable mission time: fall back on ground-station elapsed time,
            # which is monotonic by construction.
            mission = packet.gs_recv_epoch - self.session_start

        if self._last_mission_time is not None:
            if mission < self._last_mission_time - TIME_RESET_TOLERANCE_S:
                # Rebase so the next x continues just after the last one.
                self._plot_time_offset = (
                    self._last_plot_time + PLOT_TIME_GAP_S - mission
                )
                self._time_resets += 1
                self.append_event(
                    "Mission time jumped backwards (%.2fs → %.2fs); plot clock "
                    "continues forward. Flight computer reset?"
                    % (self._last_mission_time, mission)
                )
                self.csv_logger.log_note(
                    "mission time reset: %.3f -> %.3f"
                    % (self._last_mission_time, mission)
                )

        self._last_mission_time = mission
        x = mission + self._plot_time_offset
        self._last_plot_time = x

        if self.first_mission_time is None:
            self.first_mission_time = mission
        return x

    def on_bad_frame(self, raw: str, reason: str) -> None:
        """A frame failed checksum or parsing — always archived, never fatal."""
        # Still show the bytes: during bring-up, seeing corrupt traffic is far
        # more informative than seeing nothing -- but not while ingestion is
        # stopped, when nothing else on screen is moving either.
        if self.telemetry_active:
            self.raw_strip.show_corrupt(raw)
        # Errors are logged unconditionally so a corrupted-link investigation
        # still has data even if CSV logging was never switched on.
        self.csv_logger.log_error(raw, reason)

    def on_rejected_frame(self, raw: str, reason: str) -> None:
        """A frame survived the link intact but carries impossible values.

        Archived with the offending fields named, and shown on the raw strip
        under its own tag so it reads differently from a corrupt frame at a
        glance. Deliberately not plotted and not sent to the attitude widget.
        """
        if self.telemetry_active:
            self.raw_strip.show_rejected(raw)
        self.csv_logger.log_error(raw, reason)

    def on_stats(self, radio_id: str, total_frames: int, valid: int,
                 corrupt: int, resyncs: int, rejected: int,
                 api_errors: int) -> None:
        """Per-radio counters, summed for the combined LINK STATUS panel.

        The aggregate is what the operator judges the link by, but the split is
        kept because a radio contributing zero is the thing worth spotting.
        """
        self.radio_state[radio_id]["stats"] = (
            total_frames, valid, corrupt, resyncs, rejected, api_errors)
        totals = [0] * 6
        for state in self.radio_state.values():
            for i, v in enumerate(state["stats"]):
                totals[i] += v
        (self.total_frames, self.valid_packets, self.corrupt_packets,
         self.resyncs, self.rejected_packets, self.api_frame_errors) = totals
        self.summary.set_link_stats(self.valid_packets, self.corrupt_packets,
                                    self.resyncs)

    def on_log_file_opened(self, path: str) -> None:
        # File name only: the full path does not fit the header at 1366 px and
        # clips to a meaningless fragment. It stays available as the tooltip.
        self.log_path_label.setText("CSV: %s" % os.path.basename(path))
        self.log_path_label.setToolTip(path)
        # Point the live table at the new session file and drop the previous
        # session's rows, which belong to a different file.
        self.csv_table.set_csv_path(path)
        self.append_event("Logging to %s" % path)

    # ==================================================================
    # Rendering (timer driven)
    # ==================================================================

    def _render(self) -> None:
        """Repaint readouts and charts at a fixed rate, independent of RX rate."""
        try:
            if self._readouts_dirty:
                self._readouts_dirty = False
                self._update_readouts()

                window_s = float(self.window_spin.value())
                autoscale = self.autoscroll_check.isChecked()
                for chart in self.charts:
                    chart.redraw(window_s, autoscale)
                # The reaction-wheel chart lives in the CanSat payload page, so
                # it is redrawn explicitly rather than via self.charts (which is
                # the main grid only) and only when that page is visible.
                if self.payload_stack.currentIndex() == 1:
                    if self.chart_wheel is not None:
                        self.chart_wheel.redraw(window_s, autoscale)
                    self.chart_pm.redraw(window_s, autoscale)
                self.gps_plot.redraw()
        except Exception as exc:  # pragma: no cover - defensive
            self.append_event("Render error: %r" % exc)

    def _update_readouts(self) -> None:
        packet = self.latest
        if packet is None:
            return

        self.tile_team.set_value(packet.team_id)
        self.tile_count.set_value(str(packet.packet_count))
        self.tile_mission.set_value(packet.mission_time_hms)
        self.tile_alt.set_value(self._fmt(packet.altitude_m, 1))
        self.tile_press.set_value(self._fmt(packet.pressure_hpa, 2))
        self.tile_temp.set_value(self._fmt(packet.temp_c, 1))

        # Battery warning: configurable threshold, plus a hard alert 10% below it.
        # Formats that carry no battery telemetry get "--" rather than 0.00 V,
        # which would read as a flat pack and trip a false alert.
        if not getattr(packet, "has_voltage", True):
            self.tile_volt.set_value("--")
            self.tile_volt.set_level("normal")
        else:
            self.tile_volt.set_value(self._fmt(packet.voltage_v, 2))
            threshold = float(self.volt_spin.value())
            voltage = packet.voltage_v
            if not math.isfinite(voltage):
                self.tile_volt.set_level("alert")
            elif voltage < threshold * 0.9:
                self.tile_volt.set_level("alert")
            elif voltage < threshold:
                self.tile_volt.set_level("warn")
            else:
                self.tile_volt.set_level("ok")

        # Satellite count and GPS altitude are absent from the current raw-CSV
        # firmware -- it sends both over a separate LoRa link this station does
        # not ingest. Showing 0 would read as "no satellites, no altitude" and
        # colour the tile red for a receiver that is working perfectly, so an
        # absent field says "--" and stays neutral.
        if getattr(packet, "has_sats", True):
            self.tile_sats.set_value(str(packet.sats))
            self.tile_sats.set_level(
                "ok" if packet.sats >= 6
                else ("warn" if packet.sats >= 4 else "alert")
            )
        else:
            self.tile_sats.set_value("--")
            self.tile_sats.set_level("normal")

        self.tile_lat.set_value(self._fmt(packet.lat, 6))
        self.tile_lon.set_value(self._fmt(packet.lon, 6))
        self.tile_nav_alt.set_value(
            self._fmt(packet.nav_alt_m, 1)
            if getattr(packet, "has_nav_alt", True) else "--"
        )
        self.tile_lat.set_level("normal" if packet.has_fix else "warn")
        self.tile_lon.set_level("normal" if packet.has_fix else "warn")

        self._update_payload_readouts(packet)
        # None makes the banner read "NO DATA" instead of showing BOOT, which
        # this format never actually reported.
        self._style_fsm(packet.fsm_state
                        if getattr(packet, "has_fsm_data", True) else None)

    def enlarge_chart(self, chart) -> None:
        """Open one chart in the full-window overlay."""
        if self.chart_overlay.is_open:
            return
        home = self._chart_home.get(chart)
        if home is None:
            return
        grid, row, column = home
        self.chart_overlay.open_with(chart, grid, row, column)

    def toggle_csv_table(self) -> None:
        """Show or hide the live CSV table window."""
        if self.csv_table.isVisible():
            self.csv_table.hide()
            self.append_event("CSV table window closed.")
            return
        self.csv_table.show()
        self.csv_table.raise_()
        self.csv_table.activateWindow()
        self.append_event("CSV table window opened.")

    def toggle_map(self) -> None:
        """Show or hide the live map window."""
        if self.map_window.isVisible():
            self.map_window.hide()
            self.append_event("Map window closed.")
            return
        self.map_window.show()
        self.map_window.raise_()
        self.map_window.activateWindow()
        self.append_event("Map window opened.")

    def export_kml(self) -> None:
        """Write this session's tracks to a KML file for Google Earth."""
        tracks = self.track_store.non_empty()
        if not tracks:
            QMessageBox.information(
                self, "Nothing to export",
                "No GNSS fix has been recorded this session, so there is no "
                "track to export.\n\nThe KML needs at least one packet with "
                "a valid fix (has_fix true, non-zero coordinates)."
            )
            self.append_event("KML export: no fixes recorded, nothing written.")
            return

        team_id = self.latest.team_id if self.latest is not None else TEAM_ID_FALLBACK
        default = os.path.join(self.csv_logger.log_dir, kml_filename(team_id))
        path, _filter = QFileDialog.getSaveFileName(
            self, "Export KML for Google Earth", default,
            "Google Earth KML (*.kml)")
        if not path:
            self.append_event("KML export cancelled.")
            return

        try:
            text = build_kml(tracks, {
                "team_id": team_id,
                "session_date": datetime.fromtimestamp(
                    self.session_start).strftime("%Y-%m-%d %H:%M:%S"),
                "source": "live session",
                "jump_m": self.track_store.jump_m,
                "jump_window_s": self.track_store.jump_window_s,
            })
            with open(path, "w", encoding="utf-8") as handle:
                handle.write(text)
        except OSError as exc:
            QMessageBox.warning(self, "KML export failed",
                                "Could not write %s:\n\n%s" % (path, exc))
            self.append_event("KML export FAILED: %s" % exc)
            return

        counts = ", ".join("%s %d" % (t.vehicle, len(t.points)) for t in tracks)
        self.append_event("KML exported: %s (%s)" % (path, counts))
        self.csv_logger.log_note("KML exported: %s (%s)" % (path, counts))

    def toggle_diagnostics(self) -> None:
        """Show or hide the raw diagnostics table window."""
        if self.diagnostics.isVisible():
            self.diagnostics.hide()
            self.append_event("Diagnostics window closed.")
            return

        self.diagnostics.show()
        self.diagnostics.raise_()
        self.diagnostics.activateWindow()
        # Populate immediately rather than waiting for the next packet, so the
        # window is never briefly blank on a stale or disconnected link.
        if self.latest is not None:
            self.diagnostics.update_packet(
                self.latest, voltage_warn=float(self.volt_spin.value())
            )
        self._push_link_diagnostics()
        self.append_event("Diagnostics window opened.")

    def _push_link_diagnostics(self) -> None:
        """Send the current link statistics to the diagnostics table."""
        if not self.diagnostics.isVisible():
            return
        now = time.time()
        age = (now - self.last_packet_epoch
               if self.last_packet_epoch is not None else None)
        rate = len(self.recv_times) / RATE_WINDOW_S if self.recv_times else 0.0
        self.diagnostics.update_link(
            rate=rate, age=age, valid=self.valid_packets,
            total=self.total_frames, corrupt=self.corrupt_packets,
            connected=self.is_connected, stale_after=STALE_AFTER_S,
            rejected=self.rejected_packets,
            api_errors=self.api_frame_errors,
            rssi_dbm=self._best_rssi(),
            radio=self._radio_summary(),
        )

    def _apply_payload_panel(self) -> None:
        """Show the panel for the selected (or auto-detected) vehicle type."""
        choice = self.vehicle_combo.currentText()
        if choice == "CanSat":
            payload = PAYLOAD_CANSAT
            source = "manual"
        elif choice == "Rocket":
            payload = PAYLOAD_ROCKET
            source = "manual"
        else:
            payload = self._detected_payload or ""
            source = "auto"

        # The panel is named for what it shows -- the science instruments --
        # rather than for the vehicle. The vehicle is already stated on the
        # attitude panel, and the page switch below still follows it.
        if payload == PAYLOAD_CANSAT:
            self.payload_stack.setCurrentIndex(1)
        elif payload == PAYLOAD_ROCKET:
            self.payload_stack.setCurrentIndex(2)
        else:
            self.payload_stack.setCurrentIndex(0)
        # Pin state is deliberately not shown: it is set in Settings and is not
        # something an operator needs to re-read off a panel header mid-flight.
        self.payload_box.setTitle("SCIENTIFIC PAYLOAD")

        # The 3D model follows the same resolved choice, so a pinned vehicle is
        # no longer silently overridden by whatever the stream announces.
        if hasattr(self, "attitude"):
            self.attitude.set_vehicle(payload or PAYLOAD_ROCKET)
            # The vehicle-type suffix stays here -- it says which model is on
            # screen -- but the pin tag is gone, whether pinned or auto.
            if payload:
                suffix = payload if source == "manual" else "%s  (auto-detected)" % payload
            else:
                suffix = "awaiting telemetry"
            self.attitude_box.setTitle("VEHICLE ATTITUDE — %s" % suffix)

        # Re-floor the stack to the visible page so a short page (rocket) does
        # not leave dead space and a tall one (CanSat) is not squeezed away.
        current = self.payload_stack.currentWidget()
        if current is not None:
            height = current.minimumHeight()
            self.payload_stack.setMinimumHeight(height)
            self.payload_stack.setMaximumHeight(height)

    def _update_payload_readouts(self, packet: TelemetryPacket) -> None:
        """Refresh the vehicle-specific tiles from the latest packet."""
        if packet.is_cansat:
            self.tile_pm1.set_value(self._fmt(packet.pm1_0, 1))
            self.tile_pm25.set_value(self._fmt(packet.pm2_5, 1))
            self.tile_pm4.set_value(self._fmt(packet.pm4_0, 1))
            self.tile_pm10.set_value(self._fmt(packet.pm10, 1))

            # WHO 24-hour guideline for PM2.5 is 15 µg/m³; well above that is
            # exactly the plume the SPS30 is flown to measure, so a high value
            # is a successful measurement, not a fault. Colour it as
            # "elevated"/"high" rather than warn/alert.
            pm25 = packet.pm2_5
            if not math.isfinite(pm25):
                self.tile_pm25.set_level("normal")
            elif pm25 >= 55.0:
                self.tile_pm25.set_level("alert")
            elif pm25 >= 15.0:
                self.tile_pm25.set_level("warn")
            else:
                self.tile_pm25.set_level("ok")

            # The raw-CSV firmware sends particulates but no actuator
            # telemetry. "+0 rpm" and stage 0's name are dataclass defaults,
            # not readings, so say "--" rather than render them.
            if not getattr(packet, "has_actuator_data", True):
                if self.tile_wheel is not None:
                    self.tile_wheel.set_value("--")
                    self.tile_wheel.set_level("normal")
                self.tile_recovery.set_value("--")
                self.tile_recovery.value.setStyleSheet("color: %s;" % COL_TEXT_DIM)
            else:
                if self.tile_wheel is not None:
                    rpm = packet.reaction_wheel_rpm
                    self.tile_wheel.set_value("%+d" % rpm)
                    # Near saturation the wheel can no longer authority-control
                    # the spin, which is worth flagging to the operator.
                    self.tile_wheel.set_level(
                        "alert" if abs(rpm) >= 1050 else "normal")

                stage = packet.recovery_stage
                self.tile_recovery.set_value(
                    RECOVERY_STAGES.get(stage, "UNKNOWN(%s)" % stage)
                )
                color = RECOVERY_STAGE_COLORS.get(stage, COL_TEXT)
                self.tile_recovery.value.setStyleSheet("color: %s;" % color)

        elif packet.is_rocket:
            self.light_solenoid.set_state(packet.solenoid_fired)

            if packet.solenoid_fired:
                text = "Drogue deployed (apogee)"
                style = "color:#0b1219; background:%s;" % COL_WARN
            else:
                text = "Recovery armed — no events fired"
                style = "color:%s; background:#242c38;" % COL_TEXT_DIM
            self.recovery_summary.setText(text)
            self.recovery_summary.setStyleSheet(
                style + " border-radius:4px; padding:5px;"
            )

    def _style_fsm(self, state: Optional[int]) -> None:
        if state is None:
            # Raw-CSV firmware sends no flight state; say so rather than
            # implying the vehicle reported one.
            text, color, fg = "NO FSM DATA", "#dbe2ec", COL_TEXT_DIM
        else:
            text = FSM_STATES.get(state, "UNKNOWN (%s)" % state)
            color = FSM_COLORS.get(state, "#8a2be2")
            fg = "#ffffff"
        self.fsm_label.setText("%s%s" % (text, "" if state is None else "  [%d]" % state))
        self.fsm_label.setStyleSheet(
            "background-color: %s; color: %s; border-radius: 6px;"
            "letter-spacing: 2px; padding: 6px;" % (color, fg)
        )

    def _update_link_status(self) -> None:
        """Packet rate, staleness and counters — runs even when no data arrives."""
        now = time.time()

        # Packets per second over a trailing window.
        while self.recv_times and (now - self.recv_times[0]) > RATE_WINDOW_S:
            self.recv_times.popleft()
        rate = len(self.recv_times) / RATE_WINDOW_S if self.recv_times else 0.0
        self.tile_rate.set_value("%.1f" % rate)

        self.tile_total.set_value("%d/%d" % (self.valid_packets, self.total_frames))
        self.tile_corrupt.set_value(
            "%d/%d/%d" % (self.corrupt_packets, self.rejected_packets,
                          self.api_frame_errors))
        self.tile_corrupt.set_level(
            "alert" if (self.corrupt_packets or self.rejected_packets
                        or self.api_frame_errors) else "normal")

        # Real RSSI from the radio's own receive frame. None until a frame that
        # carries the field (0x80/0x81) has arrived -- 0x90 has no RSSI byte.
        rssi = self._best_rssi()
        if rssi is None:
            self.tile_rssi.set_value("--")
            self.tile_rssi.set_level("normal")
        else:
            self.tile_rssi.set_value("%d" % rssi)
            # Typical 802.15.4 link budget: > -70 comfortable, < -85 marginal.
            self.tile_rssi.set_level(
                "ok" if rssi > -70 else ("warn" if rssi > -85 else "alert"))

        self._update_radio_rows()
        self._push_link_diagnostics()
        self._tick_routine_gap_summary()

        if self.last_packet_epoch is None:
            self.tile_age.set_value("--")
            self.tile_age.set_level("normal")
            return

        age = now - self.last_packet_epoch
        stale = age > STALE_AFTER_S
        if stale and self._tx_cmd_stopped:
            self.tile_age.set_value("TX STOP")
            self.tile_age.set_level("warn")
        else:
            self.tile_age.set_value("%.1f" % age)
            self.tile_age.set_level("alert" if stale else "ok")

        if stale != self._was_stale:
            self._was_stale = stale
            if stale:
                if self._tx_cmd_stopped:
                    self.append_event("TX STOPPED BY COMMAND — link quiet as expected.")
                    self.csv_logger.log_note("tx stopped by command")
                else:
                    self.append_event("TELEMETRY STALE — no valid packet for >%.0f s"
                                      % STALE_AFTER_S)
                    self.csv_logger.log_note("telemetry stale")
            else:
                self.append_event("Telemetry recovered.")
                self.csv_logger.log_note("telemetry recovered")

    def _render_attitude(self) -> None:
        """Attitude repaint tick. No-op while ingestion is stopped, because
        nothing new reaches the estimator then."""
        if not self.telemetry_active:
            return
        self.attitude.redraw()

    # ==================================================================
    # Spoken altitude
    # ==================================================================

    def _callout_gate_open(self) -> bool:
        """True when there is a current altitude worth speaking right now.

        No flight-state condition: altitude is spoken in every FSM state, and
        on links that carry no FSM state at all.
        """
        if self.callouts_muted or not self.telemetry_active:
            return False
        packet = self.latest
        if packet is None or not math.isfinite(packet.altitude_m):
            return False
        # A dead link must not keep announcing the last altitude it saw as
        # if the vehicle were still there. Silence is the honest signal.
        if (self.last_packet_epoch is None
                or time.time() - self.last_packet_epoch > STALE_AFTER_S):
            return False
        return True

    def _tick_altitude_callout(self) -> None:
        """Every CALLOUT_INTERVAL_S: speak the current altitude, or not."""
        open_now = self._callout_gate_open()
        if open_now != self._callout_armed:
            self._callout_armed = open_now
            if open_now:
                self.append_event(
                    "Altitude callouts ON — every %.0f s" % CALLOUT_INTERVAL_S)
            elif not self.callouts_muted and self.telemetry_active:
                self.append_event("Altitude callouts off — no current altitude")
        if not open_now:
            return
        # request() refuses -- and speaks nothing -- while the previous
        # utterance is still going. Next tick offers a fresher altitude,
        # which is the one the operator should hear. No backlog, ever.
        self.callout.request(self.latest.altitude_m)

    def toggle_voice_callouts(self) -> None:
        self.callouts_muted = not self.callouts_muted
        self._apply_voice_state()
        self.append_event("Altitude callouts %s"
                          % ("MUTED" if self.callouts_muted else "unmuted"))
        # Re-evaluate immediately so the log transition and the next spoken
        # altitude do not wait a full interval -- and restart the timer from
        # this instant, so the tick after it is a full interval away rather
        # than whatever was left of the old phase.
        self.callout_timer.start()
        self._tick_altitude_callout()

    def _apply_voice_state(self) -> None:
        muted = self.callouts_muted
        self.voice_btn.setText("VOICE MUTED" if muted else "VOICE ON")
        self.voice_btn.setProperty("muted", "true" if muted else "false")
        self.voice_btn.style().unpolish(self.voice_btn)
        self.voice_btn.style().polish(self.voice_btn)
        if TTS_AVAILABLE:
            self.voice_state.setText(
                "callouts silenced" if muted
                else "altitude + state changes spoken")

    def _on_callout_error(self, message: str) -> None:
        self.append_event("VOICE: %s" % message)
        self.voice_state.setText("speech engine error — see log")
        self.voice_state.setStyleSheet("color: %s; font-size: 9pt;" % COL_ALERT)

    def toggle_telemetry(self) -> None:
        """Start or stop ingesting telemetry, without touching the link."""
        self.telemetry_active = not self.telemetry_active
        self._apply_telemetry_state()

        if self.telemetry_active:
            if not self.callouts_muted:
                self.callout.warm_up()
            self.append_event(
                "Telemetry STARTED — packets are now being displayed"
                + (" and logged." if self.logging_enabled else ".")
            )
            self.csv_logger.log_note("telemetry ingest started")
            # Draw at once rather than waiting for the next timer tick.
            self._readouts_dirty = True
            self._render()
            self.attitude.redraw()
        else:
            # Bank nothing across a stop: the summaries belong with the
            # packets they describe, not with whatever runs next.
            self._flush_anomaly_repeats()
            self._flush_routine_gaps()
            self.append_event(
                "Telemetry STOPPED — link still open; arriving packets are "
                "ignored, not displayed and not logged."
            )
            self.csv_logger.log_note("telemetry ingest stopped")

    def _apply_telemetry_state(self) -> None:
        """Bring the button and banner into line with ``telemetry_active``.

        Split out so the initial state at start-up goes through exactly the
        same path as a button press, rather than being set up twice.
        """
        running = self.telemetry_active
        self.telemetry_btn.setText(
            "STOP TELEMETRY" if running else "START TELEMETRY")
        self.telemetry_btn.setProperty("running", "true" if running else "false")
        self.telemetry_btn.style().unpolish(self.telemetry_btn)
        self.telemetry_btn.style().polish(self.telemetry_btn)

    # ------------------------------------------------------------------
    # Rocket telemetry start / stop uplink
    # ------------------------------------------------------------------

    def _best_rssi(self) -> Optional[int]:
        """Strongest signal among the connected radios, or None."""
        values = [self.serial_workers[rid].last_rssi_dbm for rid in RADIO_IDS
                  if self.radio_state[rid]["connected"]]
        return max((v for v in values if v is not None), default=None)

    def _pick_tx_worker(self):
        """Return (SerialWorker, radio_id) for uplink, preferring RX1."""
        for rid in RADIO_IDS:
            if self.radio_state[rid]["connected"]:
                return self.serial_workers[rid], rid
        return None, None

    def _queue_repeated(self, worker, payload: bytes,
                        description: str, count: int, interval_ms: int) -> None:
        """Queue *payload* through *worker* exactly *count* times, spaced by
        *interval_ms* ms. Uses QTimer so the GUI thread is never blocked."""
        def send(idx: int) -> None:
            label = "%s (%d/%d)" % (description, idx, count)
            if not worker.send_command(payload, label):
                self.on_command_sent(False, "%s: link closed" % label)

        for i in range(count):
            QTimer.singleShot(i * interval_ms, lambda idx=i + 1: send(idx))

    def on_tx_start_clicked(self) -> None:
        """Queue TX START (b'A') 3 times, 200 ms apart."""
        worker, radio_id = self._pick_tx_worker()
        if worker is None:
            QMessageBox.warning(self, "Not connected",
                                "No receiver is connected; cannot transmit.")
            return

        stamp = datetime.now().isoformat(timespec="milliseconds")
        self.append_event(
            "TX START queued at %s via %s: %r" % (stamp, radio_id, TX_START_COMMAND))
        self.csv_logger.log_note(
            "TX START command queued via %s: %r" % (radio_id, TX_START_COMMAND))

        self._queue_repeated(worker, TX_START_COMMAND, "TX START", 3, 200)

        self._tx_start_time = time.time()
        QTimer.singleShot(3000, self._check_tx_start_confirmed)

    def on_tx_stop_clicked(self) -> None:
        """Confirm, then queue TX STOP (b'B') 3 times, 200 ms apart."""
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle("Stop rocket telemetry?")
        box.setText("Stop rocket telemetry?")
        box.setInformativeText(
            "The rocket stops sending packets until you press START.\n"
            "The LoRa recovery beacon keeps running."
        )
        box.setStandardButtons(QMessageBox.Cancel | QMessageBox.Ok)
        box.setDefaultButton(QMessageBox.Cancel)
        box.button(QMessageBox.Ok).setText("STOP TELEMETRY")
        if box.exec_() != QMessageBox.Ok:
            return

        worker, radio_id = self._pick_tx_worker()
        if worker is None:
            QMessageBox.warning(self, "Not connected",
                                "No receiver is connected; cannot transmit.")
            return

        stamp = datetime.now().isoformat(timespec="milliseconds")
        self.append_event(
            "TX STOP queued at %s via %s: %r" % (stamp, radio_id, TX_STOP_COMMAND))
        self.csv_logger.log_note(
            "TX STOP command queued via %s: %r" % (radio_id, TX_STOP_COMMAND))

        self._queue_repeated(worker, TX_STOP_COMMAND, "TX STOP", 3, 200)

        self._tx_cmd_stopped = True
        self._tx_stop_time = time.time()
        QTimer.singleShot(3000, self._check_tx_stop_confirmed)

    def _check_tx_start_confirmed(self) -> None:
        """3 s after TX START: warn if no packets have arrived."""
        if self._tx_start_time is None:
            return
        if (self.last_packet_epoch is not None
                and self.last_packet_epoch > self._tx_start_time):
            return   # at least one packet arrived after the command — confirmed
        self.append_event("TX START not confirmed: no packets received")
        self.csv_logger.log_note("TX START not confirmed: no packets received")

    def _check_tx_stop_confirmed(self) -> None:
        """3 s after TX STOP: warn if packets are still arriving."""
        if self._tx_stop_time is None:
            return
        if (self.last_packet_epoch is not None
                and self.last_packet_epoch > self._tx_stop_time):
            self.append_event("TX STOP not confirmed: packets still arriving")
            self.csv_logger.log_note("TX STOP not confirmed: packets still arriving")

    def on_eject_clicked(self) -> None:
        """Confirm, then transmit the single-byte 'E' eject command over the radio."""
        team = self.latest.team_id if self.latest is not None else "UNKNOWN"

        if not self.is_connected:
            QMessageBox.warning(
                self, "Not connected",
                "The radio link is closed, so nothing can be transmitted.\n\n"
                "Connect first, then retry."
            )
            self.append_event("EJECT aborted: link not connected.")
            return

        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle("Confirm payload ejection")
        box.setText("Send EJECT command to %s?" % team)
        box.setInformativeText(
            "This transmits the single-byte command 'E' to the flight computer.\n"
            "The FC will immediately de-energise the drogue solenoid (pin 22),\n"
            "releasing the parachute latch — regardless of flight state.\n\n"
            "This cannot be undone."
        )
        box.setStandardButtons(QMessageBox.Cancel | QMessageBox.Yes)
        box.setDefaultButton(QMessageBox.Cancel)   # never fire on a stray Enter
        box.button(QMessageBox.Yes).setText("SEND EJECT")
        if box.exec_() != QMessageBox.Yes:
            self.append_event("EJECT cancelled by operator.")
            self.csv_logger.log_note("EJECT cancelled by operator")
            return

        # Chosen after the dialog: a radio can drop while it is open.
        worker, radio_id = self._pick_tx_worker()

        # Single-byte 'E' — FC handleCommand() strips whitespace, requires
        # exactly one byte; multi-byte payloads like $CMD,EJECT*XX are ignored.
        payload = b"E"
        queued = (worker is not None
                  and worker.send_command(payload, "EJECT via %s" % radio_id))
        stamp = datetime.now().isoformat(timespec="milliseconds")
        if not queued:
            self.append_event("EJECT NOT SENT — link closed at %s" % stamp)
            self.csv_logger.log_note("EJECT not sent: link closed")
            return
        self.append_event(
            "EJECT command queued at %s via %s: b'E'" % (stamp, radio_id))
        self.csv_logger.log_note("EJECT command queued via %s: b'E'" % radio_id)

    def on_command_sent(self, ok: bool, detail: str) -> None:
        """Report what actually went out of the serial port."""
        if ok:
            self.append_event("UPLINK WRITTEN — %s" % detail)
            self.csv_logger.log_note("uplink written: %s" % detail)
        else:
            self.append_event("UPLINK FAILED — %s" % detail)
            self.csv_logger.log_note("uplink failed: %s" % detail)

    def on_transmit_status(self, frame_id: int, status: int) -> None:
        """0x8B from our own radio: did the frame go on the air?

        Commands are broadcast, and a broadcast is never acknowledged, so a
        good status must not be reported as delivery to the vehicle.
        """
        if status == 0x00:
            text = ("transmitted by the ground radio (broadcast: the vehicle "
                    "does not acknowledge, so confirm from telemetry)")
        else:
            text = "NOT transmitted, status 0x%02X" % status
        self.append_event("UPLINK STATUS frame_id=%d: %s" % (frame_id, text))
        self.csv_logger.log_note(
            "uplink status frame_id=%d status=0x%02X" % (frame_id, status))

    @staticmethod
    def _fmt(value: float, digits: int) -> str:
        if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
            return "--"
        return ("%%.%df" % digits) % value

    # ==================================================================
    # Logging control / session management
    # ==================================================================

    def toggle_logging(self) -> None:
        self.logging_enabled = not self.logging_enabled
        self.log_btn.setText("STOP LOGGING" if self.logging_enabled else "START LOGGING")
        self.log_btn.setProperty("logging", "true" if self.logging_enabled else "false")
        self.log_btn.style().unpolish(self.log_btn)
        self.log_btn.style().polish(self.log_btn)

        if self.logging_enabled:
            # Each press starts a genuinely new file: the logger closes any
            # previous one and stamps the next with the time of this press, so
            # runs can never be overwritten or mixed together.
            self.csv_logger.begin_session()
            # A new Flight_*.csv is a new session: the map's tracks belong to
            # the run being recorded, not to whatever was on screen before.
            self.track_store.clear()
            self.map_window.canvas.invalidate_tracks()
            # Nor does the attitude playback carry keyframes across.
            self.attitude.clear_playback()
            self.log_path_label.setText("CSV: waiting for first packet (TEAM_ID)…")
            self.log_path_label.setToolTip("")
            self.append_event(
                "CSV logging ON — new session file will be created on the "
                "first packet."
            )
            self.csv_logger.log_note("CSV logging started (new session file)")
        else:
            self.append_event("CSV logging OFF (file flushed and left open).")
            self.csv_logger.log_note("CSV logging stopped")

    def reset_sensor_data(self) -> None:
        """Clear the session's sensor history, readouts and counters.

        Deliberately does not stop or truncate the CSV: resetting the display
        between bench runs must never cost recorded telemetry.
        """
        self.clear_session()
        self.track_store.clear()
        self.map_window.canvas.invalidate_tracks()
        self.latest = None
        self._last_fsm = None

        # Blank the payload readouts so stale values are not mistaken for live
        # ones while waiting for the next packet.
        for tile in (self.tile_pm1, self.tile_pm25, self.tile_pm4,
                     self.tile_pm10, self.tile_wheel, self.tile_recovery):
            if tile is None:            # wheel tile when SHOW_WHEEL_RPM is off
                continue
            tile.set_value("--")
            tile.set_level("normal")
        self.light_solenoid.set_state(None)
        self.recovery_summary.setText("Recovery sequence not started")
        self.recovery_summary.setStyleSheet(
            "color:%s; background:#242c38; border-radius:4px; padding:5px;"
            % COL_TEXT_DIM
        )
        self._style_fsm(None)
        self.diagnostics.clear()
        self.raw_strip.clear()
        self.append_event("Sensor data reset (CSV logging unaffected).")

    def clear_session(self) -> None:
        """Wipe the plots and the on-screen counters (does not touch the CSV)."""
        for chart in self.charts:
            chart.clear_data()
        if self.chart_wheel is not None:
            self.chart_wheel.clear_data()
        self.chart_pm.clear_data()
        self.gps_plot.clear_data()
        self.attitude.clear()
        self.summary.clear()
        self.recv_times.clear()
        self.session_packets = 0
        self.first_mission_time = None
        self._last_mission_time = None
        self._last_plot_time = 0.0
        self._plot_time_offset = 0.0
        self._time_resets = 0
        self.session_start = time.time()
        for worker in self.serial_workers.values():
            worker.reset_counters()
        self.total_frames = self.valid_packets = self.corrupt_packets = 0
        self.resyncs = 0
        self.rejected_packets = 0
        self.api_frame_errors = 0
        self.tile_total.set_value("0/0")
        self.tile_corrupt.set_value("0/0/0")
        self.append_event("Plots and counters cleared.")

    def append_event(self, text: str) -> None:
        """Append a timestamped line to the on-screen event log and status bar."""
        self.event_log.appendPlainText("[%s] %s" % (time.strftime("%H:%M:%S"), text))
        self.statusBar().showMessage(text)

    # ==================================================================
    # Clean shutdown
    # ==================================================================

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt naming
        """Keep the enlarge overlay covering the window as it is resized."""
        super().resizeEvent(event)
        overlay = getattr(self, "chart_overlay", None)
        if overlay is not None and overlay.isVisible():
            overlay._relayout()

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt naming
        """Stop timers, stop both worker threads, flush and close every file.

        Order matters: timers first (so nothing repaints against half-torn-down
        state), then the serial thread (so no new packets are produced), then the
        logger (so it can drain whatever is still queued before closing files).
        """
        try:
            self._flush_anomaly_repeats()
            self._flush_routine_gaps()
            self.callout_timer.stop()
            self.render_timer.stop()
            self.status_timer.stop()
            self.attitude_timer.stop()
            self.diagnostics.close()
            self.csv_table.close()
            # Stops the map's redraw timer and drains its tile thread pool,
            # so no worker outlives the window it reports to.
            self.map_window.shutdown()
            self.map_window.close()
            if self.chart_overlay.is_open:
                # Put the chart back before teardown so the grid owns it.
                self.chart_overlay.close_overlay()

            # Release anything still held for reordering before the workers
            # go away, so a clean exit does not silently drop buffered packets.
            try:
                for packet, _radio in self.merger.flush():
                    self.on_packet(packet)
            except Exception:
                pass

            for worker in self.serial_workers.values():
                worker.stop()
            for worker in self.serial_workers.values():
                if not worker.wait(3000):
                    worker.terminate()
                    worker.wait(500)

            self.csv_logger.log_note("session ended")
            self.csv_logger.stop()
            if not self.csv_logger.wait(5000):
                self.csv_logger.terminate()
                self.csv_logger.wait(500)

            # An utterance in progress finishes on its own within ~3 s; the
            # thread is only forced if the speech engine has hung.
            self.callout.stop()
            if not self.callout.wait(4000):
                self.callout.terminate()
                self.callout.wait(500)
        except Exception:
            # Shutdown must never raise — the user is trying to close the window.
            pass
        finally:
            event.accept()


def apply_daylight_palette(app: QApplication) -> None:
    """Apply the Fusion style + daylight stylesheet at application level."""
    app.setStyle("Fusion")
    app.setStyleSheet(DAYLIGHT_QSS)


#: Kept so existing imports keep working after the dark -> daylight rename.
apply_dark_palette = apply_daylight_palette
