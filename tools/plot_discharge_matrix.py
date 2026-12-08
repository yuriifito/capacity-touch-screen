#!/usr/bin/env python3
"""Live view of the 6x6 touch matrix and the detected finger position.

The ESP32 sends one line per frame:  "M r0 .. r5 c0 .. c5"  (raw touchRead()).
The position algorithm lives in tools/touch_position.py; this script shows:
  * top:    history of every row / column (value - baseline, counts)
  * bottom: value - baseline of each line (counts) with the weak-axis
            threshold (dashed), and the real diamond layout of the panel
            (each diamond lit by the signal of its line) with the finger
            position in mm.

Usage:
    pip install pyserial pyqtgraph PyQt6 numpy
    python tools/plot_discharge_matrix.py                  # auto-detect port
    python tools/plot_discharge_matrix.py /dev/ttyACM0     # explicit port
    python tools/plot_discharge_matrix.py --csv log.csv    # also save raw frames
    python tools/plot_discharge_matrix.py --replay log.csv # play a recording back
                                                           # (tune the algorithm offline)

Keys in the window:
    B  - recapture the baseline (keep fingers off the panel for a moment)
    R  - toggle raw values / value - baseline in the history plots

Close the serial monitor in VS Code first - only one program can open the port.
"""
import argparse
import csv
import os
import signal
import sys
import threading
import time

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from touch_position import HELD, OK, Geometry, Params, TouchTracker

BAUD = 921600          # must match SERIAL_BAUD in include/config.h
NUM_ROWS = 6           # must match NUM_ROWS / NUM_COLS in include/config.h
NUM_COLS = 6
NUM_LINES = NUM_ROWS + NUM_COLS
HISTORY = 500          # frames kept in the history plots
TRAIL = 40             # positions kept for the trail on the panel

ROW_NAMES = [f"R{i}" for i in range(NUM_ROWS)]
COL_NAMES = [f"C{i}" for i in range(NUM_COLS)]
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b"]
STATUS_COLORS = {OK: "#e41a1c", HELD: "#ff9900"}
# diamond colours on the panel view: idle -> full signal
IDLE_RGB = np.array([235, 235, 235])
V_RGB = np.array([31, 119, 180])    # vertical diamonds (columns): blue
H_RGB = np.array([255, 127, 14])    # horizontal diamonds (rows): orange


class StickyRange:
    """Axis range that grows at once to fit new data but shrinks back slowly,
    so the plots do not jump around on every frame."""

    def __init__(self, min_span, shrink=0.02):
        self.min_span = min_span   # never zoom in closer than this (counts)
        self.shrink = shrink       # fraction of the gap closed per redraw (~1.5 s)
        self.reset()

    def reset(self):
        self.lo = self.hi = None

    def update(self, lo, hi):
        if not (np.isfinite(lo) and np.isfinite(hi)):
            return None
        if self.lo is None:
            self.lo, self.hi = lo, hi
        else:
            self.lo = lo if lo < self.lo else self.lo + self.shrink * (lo - self.lo)
            self.hi = hi if hi > self.hi else self.hi + self.shrink * (hi - self.hi)
        lo, hi = self.lo, self.hi
        if hi - lo < self.min_span:
            mid = (hi + lo) / 2
            lo, hi = mid - self.min_span / 2, mid + self.min_span / 2
        pad = 0.05 * (hi - lo)
        return lo - pad, hi + pad


def find_port():
    for p in serial.tools.list_ports.comports():
        if any(k in (p.description or "") for k in ("CP210", "CH34", "USB", "JTAG")):
            return p.device
    return None


def fmt_axis(name, axis):
    if axis.pos is None:
        return f"{name} ?"
    return f"{name} {axis.pos:.1f}" + (" (held)" if axis.status == HELD else "")


def fmt_position(res):
    """'x 41 mm, y 63 mm (held) on V(3,2)' - what the tracker knows right now."""
    parts = []
    for name, v, axis in (("x", res.x_mm, res.col), ("y", res.y_mm, res.row)):
        if v is None:
            parts.append(f"{name} ?")
        else:
            parts.append(f"{name} {v:.0f} mm" + (" (held)" if axis.status == HELD else ""))
    text = ", ".join(parts)
    if res.diamond:
        k, n, m = res.diamond
        text += f" on {k}({n},{m})"
    return text


class Reader(threading.Thread):
    """Reads frames from the serial port (or a CSV recording) and runs the tracker."""

    def __init__(self, port, csv_path, replay_path, params, geometry):
        super().__init__(daemon=True)
        self.stop_event = threading.Event()
        self.port = port         # None -> auto-detect on every (re)connect
        self.replay_path = replay_path
        self.status = "connecting..."
        self.lock = threading.Lock()
        self.tracker = TouchTracker(NUM_ROWS, NUM_COLS, params, geometry)
        self.raw = []            # raw frames, last HISTORY
        self.deltas = []         # value - baseline per frame (NaN until baseline is ready)
        self.result = None       # last tracker Result
        self.trail = []          # recent (row, col) positions while touched
        self.count = 0           # frames received in total
        self.arrivals = []       # PC time of recent frames, for the update rate
        self.backlog = 0         # frames waiting unread in the serial buffer
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["frame", "pc_time_s"] + ROW_NAMES + COL_NAMES)

    def recapture_baseline(self):
        with self.lock:
            self.tracker.reset()
        print("collecting baseline - don't touch the panel...")

    def push_frame(self, frame):
        with self.lock:
            was_touched = self.result is not None and self.result.touched
            was_ready = self.result is not None and self.result.ready
            res = self.tracker.update(frame)
            self.result = res
            self.count += 1
            self.arrivals = (self.arrivals + [time.monotonic()])[-50:]
            self.raw = (self.raw + [frame])[-HISTORY:]
            d = res.delta if res.ready else np.full(NUM_LINES, np.nan)
            self.deltas = (self.deltas + [d])[-HISTORY:]
            if res.touched and res.x_mm is not None and res.y_mm is not None:
                self.trail = (self.trail + [(res.x_mm, res.y_mm)])[-TRAIL:]
            elif not res.touched:
                self.trail = []
        if res.ready and not was_ready:
            print("baseline: " + " ".join(
                f"{n}={b:.0f}±{s:.1f}" for n, b, s in
                zip(ROW_NAMES + COL_NAMES, self.tracker.baseline, self.tracker.sigma)))
        if res.touched and not was_touched:
            print(f"touch  (peak {res.peak:.0f}): {fmt_position(res)}"
                  f"  [{fmt_axis('row', res.row)}, {fmt_axis('col', res.col)}]")
        elif was_touched and not res.touched:
            print("release")
        if self.csv:
            self.csv.writerow([self.count, time.time()] + list(frame))

    def run(self):
        if self.replay_path:
            self.replay()
            return
        # Survive unplugging / board resets / re-uploads: reconnect forever.
        while not self.stop_event.is_set():
            port = self.port or find_port()
            if port is None:
                self.status = "no serial port found - plug the board in"
                time.sleep(1)
                continue
            try:
                with serial.Serial(port, BAUD, timeout=1) as ser:
                    self.status = f"connected: {port}"
                    print(self.status)
                    self.read_loop(ser)
            except (serial.SerialException, OSError) as e:
                self.status = f"disconnected ({port}), retrying..."
                print(f"{self.status} [{e}]")
                time.sleep(1)

    def read_loop(self, ser):
        # Read everything that is waiting in one go instead of line by line:
        # far fewer Python calls, so this thread empties the OS buffer quickly
        # even while the GUI thread is busy drawing.
        buf = b""
        while not self.stop_event.is_set():
            chunk = ser.read(ser.in_waiting or 1)  # blocks (timeout) only when idle
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            # frames still waiting in the OS / USB buffer = how far behind we are
            self.backlog = ser.in_waiting // 90  # ~90 bytes per "M ..." line
            for raw_line in lines:
                self.handle_line(raw_line.decode(errors="ignore").strip())

    def handle_line(self, line):
        """One text line from the board: "# ..." status or "M ..." frame."""
        if not line:
            return
        if line.startswith("#"):
            print(line)  # status messages from the board
            if "ready" in line:
                self.recapture_baseline()  # board was reset
            return
        if not line.startswith("M"):
            return
        # Lines can arrive damaged (e.g. right after connecting) - drop them.
        try:
            frame = [int(p) for p in line.split()[1:]]
        except ValueError:
            return
        if len(frame) == NUM_LINES:
            self.push_frame(frame)

    def replay(self):
        """Play a CSV saved with --csv at its original speed."""
        self.status = f"replay: {os.path.basename(self.replay_path)}"
        with open(self.replay_path, newline="") as f:
            rows = list(csv.DictReader(f))
        names = ROW_NAMES + COL_NAMES
        t_prev = None
        for r in rows:
            if self.stop_event.is_set():
                return
            t = float(r["pc_time_s"])
            if t_prev is not None:
                time.sleep(min(max(t - t_prev, 0), 0.5))
            t_prev = t
            self.push_frame([int(r[n]) for n in names])
        self.status += " (finished)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--csv", help="save every raw frame to this CSV file")
    ap.add_argument("--replay", help="play back a CSV saved with --csv instead of the board")
    args = ap.parse_args()

    params = Params()
    geo = Geometry(NUM_ROWS, NUM_COLS)
    reader = Reader(args.port, args.csv, args.replay, params, geo)
    reader.start()

    app = pg.mkQApp("Touch matrix")
    pg.setConfigOptions(antialias=False, background="w", foreground="k")
    win = pg.GraphicsLayoutWidget(title="Touch matrix")
    win.resize(1400, 850)

    # ---- top: history of every line ----------------------------------------
    def history_plot(col, title, names):
        p = win.addPlot(row=0, col=col, title=title)
        p.setLabel("bottom", "frames ago")
        p.getAxis("left").enableAutoSIPrefix(False)
        p.getAxis("left").setWidth(70)   # fixed: tick labels must not resize the plot
        p.disableAutoRange()
        p.setXRange(-HISTORY + 1, 0, padding=0.01)
        p.showGrid(x=True, y=True, alpha=0.3)
        p.addLegend(offset=(10, 10))
        curves = [p.plot(pen=pg.mkPen(COLORS[i % len(COLORS)], width=1), name=n)
                  for i, n in enumerate(names)]
        return p, curves

    p_rh, row_curves = history_plot(0, "Rows (horizontal lines)", ROW_NAMES)
    p_ch, col_curves = history_plot(1, "Columns (vertical lines)", COL_NAMES)
    win.ci.layout.setColumnStretchFactor(0, 1)
    win.ci.layout.setColumnStretchFactor(1, 1)

    # ---- bottom: current values + panel -----------------------------------
    bottom = win.addLayout(row=1, col=0, colspan=2)
    thr_pen = pg.mkPen("gray", style=QtCore.Qt.PenStyle.DashLine)

    p_rb = bottom.addPlot(row=0, col=0, title="Rows: value - baseline, counts")
    p_rb.invertY(True)  # R0 on top, like on the panel
    p_rb.getAxis("left").setTicks([list(enumerate(ROW_NAMES))])
    p_rb.showGrid(x=True, alpha=0.3)
    p_rb.getAxis("left").setWidth(30)
    p_rb.disableAutoRange()
    p_rb.setYRange(-0.5, NUM_ROWS - 0.5, padding=0.02)
    row_bars = pg.BarGraphItem(x0=np.zeros(NUM_ROWS), y=np.arange(NUM_ROWS),
                               height=0.7, width=np.zeros(NUM_ROWS),
                               brushes=COLORS[:NUM_ROWS])
    p_rb.addItem(row_bars)
    # dashed line: half of axis_min - roughly what one line needs when its
    # neighbour carries the other half (axis strength = peak + neighbour)
    p_rb.addLine(x=params.axis_min / 2, pen=thr_pen)

    p_cb = bottom.addPlot(row=0, col=1, title="Columns: value - baseline, counts")
    p_cb.getAxis("bottom").setTicks([list(enumerate(COL_NAMES))])
    p_cb.showGrid(y=True, alpha=0.3)
    p_cb.getAxis("left").setWidth(70)
    p_cb.getAxis("left").enableAutoSIPrefix(False)
    p_rb.getAxis("bottom").enableAutoSIPrefix(False)
    p_cb.disableAutoRange()
    p_cb.setXRange(-0.5, NUM_COLS - 0.5, padding=0.02)
    col_bars = pg.BarGraphItem(x=np.arange(NUM_COLS), y0=np.zeros(NUM_COLS),
                               width=0.7, height=np.zeros(NUM_COLS),
                               brushes=COLORS[:NUM_COLS])
    p_cb.addItem(col_bars)
    p_cb.addLine(y=params.axis_min / 2, pen=thr_pen)

    p_m = bottom.addPlot(row=0, col=2)
    p_m.invertY(True)
    p_m.setAspectLocked(True)
    p_m.setLabel("bottom", "x, mm")
    p_m.setLabel("left", "y, mm")
    # line names on the opposite axes, at the line positions
    p_m.showAxis("top")
    p_m.showAxis("right")
    p_m.getAxis("left").setWidth(45)
    p_m.getAxis("right").setWidth(35)
    p_m.getAxis("top").setTicks([[(geo.col_x(i), n) for i, n in enumerate(COL_NAMES)]])
    p_m.getAxis("right").setTicks([[(geo.row_y(i), n) for i, n in enumerate(ROW_NAMES)]])
    # every diamond of the panel, filled by the signal of its line:
    # V (columns) blue, H (rows) orange
    h = geo.half_diag
    diamonds = []  # (QGraphicsPolygonItem, kind, line index)
    for kind, n, m, cx, cy in geo.diamonds():
        poly = QtGui.QPolygonF([QtCore.QPointF(cx, cy - h), QtCore.QPointF(cx + h, cy),
                                QtCore.QPointF(cx, cy + h), QtCore.QPointF(cx - h, cy)])
        item = QtWidgets.QGraphicsPolygonItem(poly)
        item.setPen(pg.mkPen((150, 150, 150), width=0))
        item.setBrush(pg.mkBrush(*IDLE_RGB))
        p_m.addItem(item)
        diamonds.append((item, kind, m if kind == "V" else n))
    trail = p_m.plot(pen=pg.mkPen((0, 0, 0, 120), width=2))
    h_line = pg.InfiniteLine(angle=0, movable=False)   # y from the rows
    v_line = pg.InfiniteLine(angle=90, movable=False)  # x from the columns
    p_m.addItem(h_line)
    p_m.addItem(v_line)
    dot = pg.ScatterPlotItem(size=18, pen=pg.mkPen("k", width=2))
    p_m.addItem(dot)
    w, hgt = geo.size
    p_m.setRange(xRange=(0, w), yRange=(0, hgt), padding=0.03)
    p_m.disableAutoRange()
    # equal widths of the three bottom plots, whatever their titles say
    for i in range(3):
        bottom.layout.setColumnStretchFactor(i, 1)
    for p in (p_rb, p_cb, p_m):
        # let the layout ignore what each plot "would like" (it changes with
        # tick labels and titles) and split the width by the stretch factors
        p.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                        QtWidgets.QSizePolicy.Policy.Preferred)
        p.titleLabel.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                   QtWidgets.QSizePolicy.Policy.Fixed)
        for name in ("left", "bottom", "top", "right"):
            p.getAxis(name).setStyle(autoExpandTextSpace=False)

    # value axes: grow at once, shrink slowly; never zoom into the idle noise
    hist_ranges = [StickyRange(1000), StickyRange(1000)]
    bar_ranges = [StickyRange(2 * params.axis_min), StickyRange(2 * params.axis_min)]

    win.show()

    show_raw = [False]
    last_count = [-1]

    def set_history_labels():
        unit = "raw touchRead value" if show_raw[0] else "value - baseline"
        for p in (p_rh, p_ch):
            p.setLabel("left", unit + ", counts")

    def toggle_raw():
        show_raw[0] = not show_raw[0]
        set_history_labels()
        for r in hist_ranges:
            r.reset()          # raw and delta live on very different scales
        last_count[0] = -1  # force a redraw

    set_history_labels()
    QtGui.QShortcut(QtGui.QKeySequence("B"), win, activated=reader.recapture_baseline)
    QtGui.QShortcut(QtGui.QKeySequence("R"), win, activated=toggle_raw)

    def set_panel_title(text):
        # LabelItem makes its minimum width as wide as its text, so a title
        # that changes every frame would keep resizing the plot columns
        p_m.setTitle(text)
        p_m.titleLabel.setMinimumWidth(0)

    def show_axis_line(line, axis, value):
        if axis is None or axis.pos is None:
            line.hide()
            return
        style = QtCore.Qt.PenStyle.SolidLine if axis.status == OK else QtCore.Qt.PenStyle.DashLine
        line.setPen(pg.mkPen(STATUS_COLORS[axis.status], width=3, style=style))
        line.setValue(value)
        line.show()

    def update():
        with reader.lock:
            raw = np.array(reader.raw, dtype=float)
            deltas = np.array(reader.deltas, dtype=float)
            res, path = reader.result, list(reader.trail)
            count, arrivals = reader.count, list(reader.arrivals)
        rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 else 0
        state = "" if res is None or res.ready else \
            f" | BASELINE {res.collected}/{params.baseline_frames} - don't touch"
        win.setWindowTitle(f"{reader.status} | {rate:.0f} frames/s"
                           f" | backlog {reader.backlog} frames{state}"
                           f" | B = new baseline, R = raw/delta")
        if count == last_count[0] or res is None:
            return  # nothing new - don't redraw
        last_count[0] = count

        series = raw if show_raw[0] else deltas
        x = np.arange(-len(series) + 1, 1)   # 0 = newest frame
        for i, c in enumerate(row_curves):
            c.setData(x, series[:, i], connect="finite")
        for i, c in enumerate(col_curves):
            c.setData(x, series[:, NUM_ROWS + i], connect="finite")
        for plot, rng, part in ((p_rh, hist_ranges[0], series[:, :NUM_ROWS]),
                                (p_ch, hist_ranges[1], series[:, NUM_ROWS:])):
            if np.isfinite(part).any():
                yr = rng.update(np.nanmin(part), np.nanmax(part))
                if yr:
                    plot.setYRange(*yr, padding=0)

        if not res.ready:
            set_panel_title("collecting baseline...")
            return
        row_bars.setOpts(width=res.delta[:NUM_ROWS])
        col_bars.setOpts(height=res.delta[NUM_ROWS:])
        for i, (rng, part) in enumerate(zip(bar_ranges, (res.delta[:NUM_ROWS],
                                                         res.delta[NUM_ROWS:]))):
            r = rng.update(min(0.0, part.min()), max(params.axis_min, part.max()))
            if r:
                (p_rb.setXRange if i == 0 else p_cb.setYRange)(*r, padding=0)
        # full colour at the current peak (at least touch_on); square root so
        # the weak axis (a few hundred counts next to ~20000) is still visible,
        # while idle drift (~100 of 5000) stays almost grey
        scale = max(res.peak, params.touch_on)
        dr, dc = res.delta[:NUM_ROWS], res.delta[NUM_ROWS:]
        for item, kind, i in diamonds:
            d = dc[i] if kind == "V" else dr[i]
            f = float(np.sqrt(np.clip(d / scale, 0, 1)))
            rgb = IDLE_RGB + f * ((V_RGB if kind == "V" else H_RGB) - IDLE_RGB)
            item.setBrush(pg.mkBrush(*rgb.astype(int)))

        if not res.touched:
            set_panel_title(f"no touch | peak {res.peak:.0f} counts"
                         f" (needs {params.touch_on:.0f})")
            for item in (h_line, v_line, dot, trail):
                item.hide()
            return

        set_panel_title(f"touch | {fmt_position(res)}")
        show_axis_line(h_line, res.row, res.y_mm)
        show_axis_line(v_line, res.col, res.x_mm)
        if res.x_mm is not None and res.y_mm is not None:
            both_ok = res.row.status == OK and res.col.status == OK
            dot.setData([res.x_mm], [res.y_mm], brush=STATUS_COLORS[OK if both_ok else HELD])
            dot.show()
        else:
            dot.hide()
        if path:
            trail.setData(*zip(*path))
            trail.show()
        else:
            trail.hide()

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(50)  # 20 redraws/s is plenty for the eye; drawing is the costly part

    # Ctrl+C in the terminal: Qt's C++ loop blocks Python's default handler,
    # so install our own that closes the window. The timer above keeps
    # returning control to Python, which lets the handler run promptly.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    app.exec()

    # Orderly shutdown: stop the GUI timer, let the serial thread finish its
    # current readline (timeout=1 s) and close the port, then save the CSV.
    timer.stop()
    reader.stop_event.set()
    reader.join(timeout=2)

    if reader.csv:
        reader.csv_file.close()
        print(f"saved {args.csv}")
    print(f"stopped after {reader.count} frames")
    # Skip Python's interpreter teardown: destroying PyQt6/pyqtgraph objects
    # in random order at exit can segfault. Everything is saved by now.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
