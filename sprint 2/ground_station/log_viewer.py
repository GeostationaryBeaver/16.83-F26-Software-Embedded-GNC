"""
Logs tab: the telemetry logs in recordings/, plotted.

ground_station.py writes one log per connection (from Connect to Disconnect). Pick one on
the left: every plot shares one time axis (seconds since the log's first packet). Scroll
to zoom, drag to pan, hover for the values at a moment. Shaded = hopper ARMED, red line =
FAILSAFE, dashed line = the hopper rebooted.
"""

import csv
import math
from datetime import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QColor, QDesktopServices, QFont
from PySide6.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QListWidget,
                               QListWidgetItem, QPushButton, QScrollArea, QStackedWidget, QVBoxLayout,
                               QWidget)

import style as S
from protocol import CTRL_MODES, PHASES, STATES

RAD2DEG = 180 / math.pi
STATE_ARMED, STATE_FAILSAFE = 1, 2
PHASE_ASCENT = 1
CHUNK_ROWS = 5000  # rows turned into an array at a time (keeps each GIL hold short for the link threads)

# Trace pens: 0 = main, 1 and 2 = other traces, "sp" = a setpoint (dashed)
PENS = {0: dict(color=S.INK), 1: dict(color="#2f6fd6"), 2: dict(color="#c2410c"),
        "sp": dict(color=S.DIM, style=Qt.DashLine)}
# (title, unit, decimals, [(CSV column, name, scale, pen), ...], y tick names or None, shown at start)
GROUPS = [
    ("Altitude", "m", 3, [("z_m", "z", 1, 0), ("z_sp_m", "setpoint", 1, "sp"), ("laser_z_m", "laser", 1, 1)],
     None, True),
    ("Vertical velocity", "m/s", 3, [("vz_ms", "v_z", 1, 0), ("vz_sp_ms", "setpoint", 1, "sp")], None, True),
    ("Valve", "%", 0, [("valve_pct", "valve", 1, 0)], None, True),
    ("Pressure", "psi", 1, [("psi", "pressure", 1, 0)], None, True),
    ("Acceleration", "m/s²", 2, [("ax", "x", 1, 1), ("ay", "y", 1, 2), ("az", "z", 1, 0)], None, True),
    ("Angular rate", "°/s", 1, [("gx_rads", "x", RAD2DEG, 1), ("gy_rads", "y", RAD2DEG, 2),
                                ("gz_rads", "z", RAD2DEG, 0)], None, False),
    ("Hop phase", "", 0, [("phase", "phase", 1, 0)], PHASES, True),
    ("State", "", 0, [("state", "state", 1, 0)], STATES, False),
    ("Accel bias", "m/s²", 3, [("accel_bias", "bias", 1, 0)], None, False),
    ("Servo rail", "V", 2, [("servo_v", "servo", 1, 0)], None, False),
    ("Valve temp", "°C", 2, [("temp_c", "temp", 1, 0)], None, False),
    ("PT loop", "mA", 3, [("pt_ma", "loop", 1, 0)], None, False),
    ("Signal", "dBm", 0, [("rssi", "RSSI", 1, 0)], None, False),
    ("Latency", "ms", 1, [("rtt_ms", "round trip", 1, 0), ("max_gap_ms", "cmd gap max", 1, 1)], None, False),
    ("Counters", "", 0, [("failsafes", "failsafes", 1, 0), ("i2c_errors", "I2C errors", 1, 1)], None, False),
]
ZERO_IS_NONE = {"rssi"}  # 0 dBm = no reading yet


def fmt(x, d):
    return f"{x:.{d}f}" if x is not None and math.isfinite(x) else "—"


def fmt_duration(s):
    if s is None or not math.isfinite(s):
        return "—"
    if s < 60:
        return f"{s:.1f} s"
    s = int(round(s))
    return f"{s // 60} min {s % 60:02d} s" if s < 3600 else f"{s // 3600} h {s % 3600 // 60:02d} min"


def fmt_size(n):
    return f"{n / 1e6:.1f} MB" if n >= 1e6 else f"{max(1, round(n / 1e3))} KB"


def peak(a):
    a = a[np.isfinite(a)]
    return float(a.max()) if len(a) else None


def runs(mask):
    """(first, last) indices of each run of True in a boolean array."""
    m = np.concatenate([[0], mask.astype(np.int8), [0]])
    d = np.diff(m)
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1))


def time_base(time_ms, host_ms):
    """Seconds since the first packet, and the times the hopper rebooted.

    The hopper's clock (time_ms) is the precise one, but it restarts at 0 when the hopper
    reboots; the laptop's clock (host_ms) bridges each such jump."""
    n = len(time_ms)
    if n == 0:
        return np.empty(0), []
    t = time_ms.astype(float)
    if not np.isfinite(t).all():  # a log without hopper time: laptop time only
        t = host_ms.astype(float) if np.isfinite(host_ms).all() else np.arange(n) * 20.0
    t = t.copy()
    jumps = np.flatnonzero(np.diff(t) < 0) + 1
    for j in jumps:
        gap = host_ms[j] - host_ms[j - 1]
        t[j:] += t[j - 1] + (gap if math.isfinite(gap) and gap > 0 else 0.0) - t[j]
    t = (t - t[0]) / 1000
    return t, [float(t[j]) for j in jumps]


class Log:
    """One log file: each CSV column as floats (blank = NaN), plus t in seconds."""

    def __init__(self, path, partial=False):
        """partial: the file is still being written, so its last row may be cut short."""
        with open(path, newline="") as f:
            reader = csv.reader(f)
            head = next(reader, None)
            if not head:
                raise ValueError("empty file")
            width = len(head)
            chunks, rows = [], []
            for row in reader:
                if len(row) != width:
                    continue
                try:
                    rows.append([float(x) if x else math.nan for x in row])
                except ValueError:
                    continue
                if len(rows) == CHUNK_ROWS:
                    chunks.append(np.array(rows))
                    rows = []
            if rows:
                chunks.append(np.array(rows))
        data = np.concatenate(chunks) if chunks else np.empty((0, width))
        if partial and len(data):
            data = data[:-1]
        self.path = Path(path)
        self.n = len(data)
        self.cols = {name: data[:, i] for i, name in enumerate(head)}
        self.t, self.restarts = time_base(self.get("time_ms"), self.get("host_ms"))
        state = self.get("state")
        self.armed = [(self.t[a], self.t[b]) for a, b in runs(state == STATE_ARMED)]
        self.failsafes = [self.t[a] for a, _ in runs(state == STATE_FAILSAFE)]

    def get(self, name):
        c = self.cols.get(name)
        return c if c is not None else np.full(self.n, math.nan)

    def summary(self):
        """[(key, value text)] for the Summary panel."""
        t, n = self.t, self.n
        host = self.get("host_ms")
        start = (datetime.fromtimestamp(host[0] / 1000).strftime("%a %d %b %Y  %H:%M:%S")
                 if n and math.isfinite(host[0]) else "—")
        duration = float(t[-1]) if n else 0.0
        d = np.diff(self.get("seq"))
        lost = int((d[d > 1] - 1).sum()) if len(d) else 0
        state, phase = self.get("state"), self.get("phase")
        armed_s = float(np.diff(t)[state[:-1] == STATE_ARMED].sum()) if n > 1 else 0.0
        hops = len(runs(phase == PHASE_ASCENT))
        modes = sorted({int(m) for m in self.get("ctrl_mode")[state == STATE_ARMED] if math.isfinite(m)})
        z, psi, valve = peak(self.get("z_m")), peak(self.get("psi")), peak(self.get("valve_pct"))
        return [
            ("Started", start),
            ("Duration", fmt_duration(duration)),
            ("Packets", f"{n:,}" + (f"  ({n / duration:.0f} Hz)" if duration > 0 else "")),
            ("Lost", f"{lost:,}"),
            ("Hopper reboots", str(len(self.restarts))),
            ("Armed", f"{fmt_duration(armed_s)}  ({len(self.armed)}×)" if self.armed else "never"),
            ("Controller", ", ".join(CTRL_MODES[m] if m < len(CTRL_MODES) else str(m) for m in modes) or "—"),
            ("Hops", str(hops)),
            ("Failsafes", str(len(self.failsafes))),
            ("Max altitude", f"{fmt(z, 3)} m"),
            ("Max pressure", f"{fmt(psi, 1)} psi"),
            ("Max valve", f"{fmt(valve, 0)} %"),
        ]


def log_info(path):
    """(start, duration s or None, size in bytes), from the name and the first and last
    lines only, so listing a folder of big logs stays quick."""
    size = path.stat().st_size
    try:
        start = datetime.strptime(path.stem, "hopper_%Y-%m-%dT%H-%M-%S")
    except ValueError:
        start = datetime.fromtimestamp(path.stat().st_mtime)
    duration = None
    try:
        with open(path, "rb") as f:
            head = f.readline().decode().strip().split(",")
            first = f.readline().decode()
            f.seek(max(0, size - 4096))
            tail = f.read().decode(errors="ignore").splitlines()
        i = head.index("host_ms")
        rows = [r for r in tail if r[:1].isdigit() and r.count(",") == len(head) - 1]
        if first[:1].isdigit() and rows:
            duration = (float(rows[-1].split(",")[i]) - float(first.split(",")[i])) / 1000
    except (OSError, ValueError, IndexError, UnicodeDecodeError):
        pass
    return start, duration, size


class AutoAxis(pg.AxisItem):
    """Ticks with just enough decimals for their spacing, and no "-0"."""

    def tickStrings(self, values, scale, spacing):
        places = max(0, math.ceil(-math.log10(spacing * scale))) if spacing > 0 else 0
        out = []
        for v in values:
            s = f"{v * scale:.{places}f}"
            out.append(s[1:] if s.startswith("-") and float(s) == 0 else s)
        return out


def pen(key):
    return pg.mkPen(width=1, **PENS[key])


def swatch(key):
    """A legend mark in the trace's colour: a square, or a dash for a setpoint."""
    p = PENS[key]
    return f"<span style='color:{p['color']}'>{'╌' if key == 'sp' else '■'}</span>"


class LogPlot(QFrame):
    """One group's plot: title and legend, value readout at the cursor, the traces."""

    def __init__(self, group):
        super().__init__(objectName="logplot")
        self.title, self.unit, self.decimals, self.series, self.ticks, _ = group
        self.data = []
        self.marks = []
        self.setMinimumHeight(190)

        head = QHBoxLayout()
        head.setContentsMargins(16, 10, 16, 2)
        head.setSpacing(14)
        name = QLabel((f"{self.title} ({self.unit})" if self.unit else self.title).upper())
        name.setFont(S.label_font())
        name.setProperty("role", "dim")
        head.addWidget(name)
        if len(self.series) > 1:
            for _, sname, _, key in self.series:
                lg = QLabel(f"{swatch(key)}&nbsp;{sname}", textFormat=Qt.RichText)
                lg.setFont(S.font(10))
                lg.setProperty("role", "dim")
                head.addWidget(lg)
        head.addStretch()
        self.readout = QLabel(textFormat=Qt.RichText)
        self.readout.setFont(S.font(12))
        head.addWidget(self.readout)

        self.plot = pg.PlotWidget(background=S.BG, axisItems={"left": AutoAxis("left")})
        self.plot.hideButtons()
        self.plot.setMenuEnabled(False)
        item = self.plot.getPlotItem()
        item.setContentsMargins(0, 0, 16, 0)
        vb = item.getViewBox()
        vb.setMouseEnabled(x=True, y=False)  # scroll/drag move time only; y fits what's shown
        vb.setDefaultPadding(0.08)
        tick_font = S.font(10)
        left, bottom = item.getAxis("left"), item.getAxis("bottom")
        for ax in (left, bottom):
            ax.setStyle(tickLength=0, tickTextOffset=8, tickFont=tick_font)
            ax.setTextPen(pg.mkPen(S.FAINT))
            ax.setZValue(-1)  # grid behind the traces: a flat trace on a grid line stays visible
        left.setPen(pg.mkPen(S.GRID))
        left.setGrid(255)
        left.setWidth(64)
        bottom.setPen(pg.mkPen(S.GRID))  # the time grid takes the axis colour
        bottom.setGrid(255)
        if self.ticks:
            left.setTicks([[(i, n) for i, n in enumerate(self.ticks)], []])
            vb.setYRange(-0.4, len(self.ticks) - 0.6, padding=0)
        else:
            vb.enableAutoRange(axis="y")
            vb.setAutoVisible(y=True)

        self.curves = []
        for _, _, _, key in self.series:
            c = self.plot.plot(pen=pen(key), connect="finite")
            c.setDownsampling(auto=True, method="peak")  # long logs: each pixel's min and max
            c.setClipToView(True)
            self.curves.append(c)
        self.cursor = pg.InfiniteLine(angle=90, pen=pg.mkPen(S.DIM))
        self.cursor.setZValue(10)
        self.cursor.hide()
        self.plot.addItem(self.cursor, ignoreBounds=True)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 6)
        lay.setSpacing(0)
        lay.addLayout(head)
        lay.addWidget(self.plot, 1)

    @property
    def viewbox(self):
        return self.plot.getPlotItem().getViewBox()

    def set_log(self, log):
        for m in self.marks:
            self.plot.removeItem(m)
        self.marks = []
        self.data = []
        for curve, (col, _, scale, _) in zip(self.curves, self.series):
            y = log.get(col) * scale
            if col in ZERO_IS_NONE:
                y = np.where(y == 0, math.nan, y)
            self.data.append(y)
            if np.isfinite(y).any():
                curve.setData(log.t, y)
            else:
                curve.setData([], [])
        armed = QColor(S.WARN)
        armed.setAlpha(36)
        for a, b in log.armed:
            r = pg.LinearRegionItem((a, b), movable=False, brush=pg.mkBrush(armed), pen=pg.mkPen(None),
                                    hoverBrush=pg.mkBrush(armed), hoverPen=pg.mkPen(None))
            r.setZValue(-10)
            self.marks.append(r)
        self.marks += [pg.InfiniteLine(t, angle=90, pen=pg.mkPen(S.BAD)) for t in log.failsafes]
        self.marks += [pg.InfiniteLine(t, angle=90, pen=pg.mkPen(S.DIM, style=Qt.DashLine))
                       for t in log.restarts]
        for m in self.marks:
            self.plot.addItem(m, ignoreBounds=True)
        end = float(log.t[-1]) if log.n else 1.0
        self.viewbox.setLimits(xMin=-0.05 * end - 0.5, xMax=1.05 * end + 0.5, minXRange=0.05)
        self.hide_cursor()

    def show_cursor(self, x, i):
        self.cursor.setPos(x)
        self.cursor.show()
        parts = []
        for (_, name, _, key), y in zip(self.series, self.data):
            v = float(y[i])
            if self.ticks and math.isfinite(v):
                text = self.ticks[int(v)] if 0 <= v < len(self.ticks) else str(int(v))
            else:
                text = fmt(v, self.decimals)
            parts.append(f"{swatch(key)}&nbsp;{text}" if len(self.series) > 1 else text)
        unit = f"<span style='color:{S.DIM}'>&nbsp;{self.unit}</span>" if self.unit else ""
        self.readout.setText("&nbsp;&nbsp;&nbsp;".join(parts) + unit)

    def hide_cursor(self):
        self.cursor.hide()
        self.readout.setText("")


def section(title, extra=None):
    """A side panel section, as in the Live tab: grey header strip, then the content."""
    sec = QFrame(objectName="section")
    v = QVBoxLayout(sec)
    v.setContentsMargins(0, 0, 0, 0)
    v.setSpacing(0)
    head = QLabel(title.upper(), objectName="sectionhead")
    head.setFont(S.label_font())
    row = QHBoxLayout()
    row.setSpacing(0)
    row.addWidget(head, 1)
    if extra is not None:
        extra.setObjectName("sectionhead")
        extra.setFont(S.label_font())
        extra.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(extra)
    v.addLayout(row)
    body = QVBoxLayout()
    body.setContentsMargins(16, 12, 16, 14)
    body.setSpacing(8)
    v.addLayout(body, 1)
    return sec, body


def small_button(text, variant=None):
    b = QPushButton(text.upper())
    b.setCursor(Qt.PointingHandCursor)
    if variant:
        b.setProperty("variant", variant)
    return b


class LogViewer(QWidget):
    """The Logs tab."""

    def __init__(self, folder, side_width):
        super().__init__(objectName="root")
        self.folder = Path(folder)
        self.active = None      # path of the log being written now, if any
        self.log = None         # the Log shown
        self.loaded = None      # (file size, was being recorded) when loaded: changed = load again

        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        lay.addWidget(self._build_side(side_width))

        right = QVBoxLayout()
        right.setSpacing(0)
        bar = QFrame(objectName="logbar")
        h = QHBoxLayout(bar)
        h.setContentsMargins(16, 10, 16, 10)
        h.setSpacing(16)
        self.title = QLabel("No log open")
        self.title.setFont(S.font(13, QFont.DemiBold))
        h.addWidget(self.title)
        self.cursor_label = QLabel()
        self.cursor_label.setFont(S.font(12))
        h.addWidget(self.cursor_label)
        h.addStretch()
        tip = QLabel("Scroll to zoom · drag to pan · hover for values · shaded = armed")
        tip.setFont(S.font(11, mono=False))
        tip.setProperty("role", "hint")
        h.addWidget(tip)
        self.whole_btn = small_button("Whole log")
        self.whole_btn.clicked.connect(self.reset_zoom)
        h.addWidget(self.whole_btn)
        right.addWidget(bar)

        self.stack = QStackedWidget()
        self.empty = QLabel(alignment=Qt.AlignCenter, wordWrap=True)
        self.empty.setFont(S.font(13, mono=False))
        self.empty.setProperty("role", "hint")
        self.stack.addWidget(self.empty)
        plots_w = QWidget(objectName="logplots")
        pl = QVBoxLayout(plots_w)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.setSpacing(0)
        self.plots = [LogPlot(g) for g in GROUPS]
        for p, g in zip(self.plots, GROUPS):
            pl.addWidget(p, 1)
            p.setVisible(g[5])
            p.plot.scene().sigMouseMoved.connect(lambda pos, p=p: self.on_mouse(p, pos))
        for p in self.plots[1:]:
            p.plot.setXLink(self.plots[0].plot)
        scroll = QScrollArea(objectName="logscroll")
        scroll.setWidget(plots_w)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.stack.addWidget(scroll)
        right.addWidget(self.stack, 1)
        lay.addLayout(right, 1)

        self.show_empty("Pick a log on the left.")
        self.refresh()

    def _build_side(self, width):
        side = QFrame(objectName="logside")
        side.setFixedWidth(width)
        sl = QVBoxLayout(side)
        sl.setContentsMargins(0, 0, 1, 0)  # the 1 px: room for the border on the right
        sl.setSpacing(0)

        self.count_label = QLabel()
        sec, body = section("Logs", self.count_label)
        body.setContentsMargins(16, 6, 16, 14)
        self.files = QListWidget(objectName="loglist")
        self.files.setFont(S.font(11))
        self.files.setMinimumHeight(160)
        self.files.currentItemChanged.connect(self.open_selected)
        body.addWidget(self.files, 1)
        row = QHBoxLayout()
        row.setSpacing(8)
        refresh = small_button("↻ Refresh")
        refresh.clicked.connect(self.refresh)
        folder = small_button("Open folder")
        folder.setToolTip(str(self.folder))
        folder.clicked.connect(self.open_folder)
        row.addWidget(refresh, 1)
        row.addWidget(folder, 1)
        body.addLayout(row)
        sl.addWidget(sec, 1)

        sec, body = section("Summary")
        self.summary = QGridLayout()
        self.summary.setHorizontalSpacing(0)
        self.summary.setVerticalSpacing(0)
        self.summary.setColumnStretch(1, 1)
        body.addLayout(self.summary)
        sl.addWidget(sec)

        sec, body = section("Plots")
        grid = QGridLayout()
        grid.setSpacing(6)
        for i, g in enumerate(GROUPS):  # self.plots is built after this panel; only used on a click
            b = small_button(g[0], "toggle")
            b.setCheckable(True)
            b.setChecked(g[5])
            b.toggled.connect(lambda on, i=i: self.toggle_plot(i, on))
            grid.addWidget(b, i // 2, i % 2)
        body.addLayout(grid)
        sec.setStyleSheet("QFrame#section { border-bottom: none; }")
        sl.addWidget(sec)
        return side

    def toggle_plot(self, i, on):
        p = self.plots[i]
        p.setVisible(on)
        if not on:
            p.hide_cursor()

    # ---- file list ----
    def set_active(self, path):
        self.active = Path(path) if path else None

    def refresh(self):
        shown = str(self.log.path) if self.log else None
        current = self.files.currentItem()
        keep = current.data(Qt.UserRole) if current else shown
        self.files.blockSignals(True)
        self.files.clear()
        try:
            paths = sorted(self.folder.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
        except OSError:
            paths = []
        for path in paths:
            try:
                start, duration, size = log_info(path)
            except OSError:
                continue
            live = self.active is not None and path == self.active
            text = (f"{start:%a %d %b  %H:%M:%S}\n"
                    + ("● RECORDING · " if live else "") + f"{fmt_duration(duration)} · {fmt_size(size)}")
            item = QListWidgetItem(text)
            item.setData(Qt.UserRole, str(path))
            item.setToolTip(path.name)
            if live:
                item.setForeground(QColor(S.BAD))
            self.files.addItem(item)
            if str(path) == keep:
                self.files.setCurrentItem(item)
        self.files.blockSignals(False)
        self.count_label.setText(f"{len(paths)}")
        if shown and not Path(shown).exists():
            self.clear_log("That log is gone from the folder.")
        elif shown and (Path(shown).stat().st_size, Path(shown) == self.active) != self.loaded:
            self.load(Path(shown))  # it grew, or was saved since: show it all
        elif not paths:
            self.show_empty("No logs yet. One is made each time the ground board connects, "
                            "and saved when it disconnects.")

    def open_folder(self):
        self.folder.mkdir(exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.folder)))

    def open_selected(self, item, _prev=None):
        if item is not None:
            self.load(Path(item.data(Qt.UserRole)))

    # ---- showing a log ----
    def load(self, path):
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            size, recording = path.stat().st_size, path == self.active
            log = Log(path, partial=recording)
        except (OSError, ValueError, csv.Error) as e:
            self.clear_log(f"Can't read {path.name}: {e}")
            return
        finally:
            QApplication.restoreOverrideCursor()
        self.log, self.loaded = log, (size, recording)
        self.title.setText(path.name)
        self.cursor_label.setText("")
        self.fill_summary(log.summary())
        if log.n < 2:
            self.show_empty("This log has no telemetry yet." if log.n == 0 else "This log has a single packet.")
            return
        for p in self.plots:
            p.set_log(log)
        self.stack.setCurrentIndex(1)
        self.reset_zoom()

    def clear_log(self, message):
        self.log, self.loaded = None, None
        self.title.setText("No log open")
        self.cursor_label.setText("")
        self.fill_summary([])
        self.show_empty(message)

    def show_empty(self, message):
        self.empty.setText(message)
        self.stack.setCurrentIndex(0)

    def fill_summary(self, rows):
        while self.summary.count():
            w = self.summary.takeAt(0).widget()
            if w:
                w.hide()  # deleteLater waits for the event loop: don't draw it under the new one meanwhile
                w.deleteLater()
        for r, (k, v) in enumerate(rows):
            kl = QLabel(k.upper())
            kl.setFont(S.label_font())
            kl.setProperty("role", "k")
            vl = QLabel(v)
            vl.setFont(S.font(11))
            vl.setProperty("role", "v")
            vl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self.summary.addWidget(kl, r, 0)
            self.summary.addWidget(vl, r, 1)

    def reset_zoom(self):
        if self.log and self.log.n:
            self.plots[0].plot.setXRange(0, max(float(self.log.t[-1]), 0.1), padding=0.01)

    def on_mouse(self, plot, pos):
        log = self.log
        if not log or log.n < 2 or not plot.viewbox.sceneBoundingRect().contains(pos):
            return
        x = plot.viewbox.mapSceneToView(pos).x()
        i = int(np.clip(np.searchsorted(log.t, x), 1, log.n - 1))
        i = i - 1 if x - log.t[i - 1] < log.t[i] - x else i  # the nearer packet
        for p in self.plots:
            if p.isVisible():
                p.show_cursor(float(log.t[i]), i)
        host = log.get("host_ms")[i]
        clock = f"  ·  {datetime.fromtimestamp(host / 1000):%H:%M:%S}" if math.isfinite(host) else ""
        self.cursor_label.setText(f"t = {log.t[i]:.2f} s{clock}")
