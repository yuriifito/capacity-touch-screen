#!/usr/bin/env python3
"""Live view of the 6x6 touch matrix: capacitance of every row and column line.

The ESP32 sends one line per frame:  "M r0 .. r5 c0 .. c5"  (raw touchRead()).
The script subtracts a baseline (no finger) from each line and shows:
  * top:    history of every row / column (value - baseline)
  * bottom: the current value of each row and column as bars, and a 6x6
            preview "row delta x col delta" - the brightest cell is where the
            finger is.

Usage:
    pip install pyserial pyqtgraph PyQt6
    python tools/plot_discharge_matrix.py                 # auto-detect port
    python tools/plot_discharge_matrix.py /dev/ttyACM0    # explicit port
    python tools/plot_discharge_matrix.py --csv log.csv   # also save raw frames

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
from pyqtgraph.Qt import QtCore, QtGui

BAUD = 921600          # must match SERIAL_BAUD in include/config.h
NUM_ROWS = 6           # must match NUM_ROWS / NUM_COLS in include/config.h
NUM_COLS = 6
NUM_LINES = NUM_ROWS + NUM_COLS
HISTORY = 500          # frames kept in the history plots
BASELINE_FRAMES = 50   # frames averaged for the baseline (no finger!)
SMOOTH = 4             # default moving-average window, frames

ROW_NAMES = [f"R{i}" for i in range(NUM_ROWS)]
COL_NAMES = [f"C{i}" for i in range(NUM_COLS)]
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b"]


def find_port():
    for p in serial.tools.list_ports.comports():
        if any(k in (p.description or "") for k in ("CP210", "CH34", "USB", "JTAG")):
            return p.device
    return None


def moving_average(a, n):
    """Trailing moving average along axis 0 of a (frames x lines) array."""
    if n <= 1 or len(a) == 0:
        return a
    c = np.cumsum(a, axis=0, dtype=float)
    out = c.copy()
    out[n:] = c[n:] - c[:-n]
    counts = np.minimum(np.arange(1, len(a) + 1), n)[:, None]
    return out / counts


class Reader(threading.Thread):
    def __init__(self, port, csv_path):
        super().__init__(daemon=True)
        self.stop_event = threading.Event()
        self.port = port         # None -> auto-detect on every (re)connect
        self.status = "connecting..."
        self.lock = threading.Lock()
        self.frames = []         # list of raw frames (NUM_LINES ints), last HISTORY
        self.count = 0           # frames received in total
        self.arrivals = []       # PC time of recent frames, for the update rate
        self.baseline = None     # np.array(NUM_LINES) or None while collecting
        self.base_acc = []       # frames collected for the next baseline
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["frame", "pc_time_s"] + ROW_NAMES + COL_NAMES)

    def recapture_baseline(self):
        with self.lock:
            self.baseline = None
            self.base_acc = []
        print("collecting baseline - don't touch the panel...")

    def run(self):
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
        while not self.stop_event.is_set():
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            if line.startswith("#"):
                print(line)  # status messages from the board
                if "ready" in line:
                    self.recapture_baseline()  # board was reset
                continue
            if not line.startswith("M"):
                continue
            # Lines can arrive damaged (e.g. right after connecting) - drop them.
            try:
                frame = [int(p) for p in line.split()[1:]]
            except ValueError:
                continue
            if len(frame) != NUM_LINES:
                continue
            with self.lock:
                self.count += 1
                self.arrivals = (self.arrivals + [time.monotonic()])[-50:]
                self.frames = (self.frames + [frame])[-HISTORY:]
                if self.baseline is None:
                    self.base_acc.append(frame)
                    if len(self.base_acc) >= BASELINE_FRAMES:
                        self.baseline = np.mean(self.base_acc, axis=0)
                        print("baseline:",
                              " ".join(f"{n}={v:.0f}" for n, v in
                                       zip(ROW_NAMES + COL_NAMES, self.baseline)))
            if self.csv:
                self.csv.writerow([self.count, time.time()] + frame)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--csv", help="save every raw frame to this CSV file")
    ap.add_argument("--smooth", type=int, default=SMOOTH,
                    help=f"moving-average window, frames (default {SMOOTH})")
    args = ap.parse_args()
    smooth = max(args.smooth, 1)

    reader = Reader(args.port, args.csv)
    reader.recapture_baseline()
    reader.start()

    app = pg.mkQApp("Touch matrix")
    pg.setConfigOptions(antialias=True, background="w", foreground="k")
    win = pg.GraphicsLayoutWidget(title="Touch matrix")
    win.resize(1400, 850)

    # ---- top: history of every line ----------------------------------------
    def history_plot(col, title, names):
        p = win.addPlot(row=0, col=col, title=title)
        p.setLabel("bottom", "frame #")
        p.getAxis("left").enableAutoSIPrefix(False)
        p.showGrid(x=True, y=True, alpha=0.3)
        p.addLegend(offset=(10, 10))
        curves = [p.plot(pen=pg.mkPen(COLORS[i % len(COLORS)], width=2), name=n)
                  for i, n in enumerate(names)]
        return p, curves

    p_rh, row_curves = history_plot(0, "Rows (horizontal lines)", ROW_NAMES)
    p_ch, col_curves = history_plot(1, "Columns (vertical lines)", COL_NAMES)
    win.ci.layout.setColumnStretchFactor(0, 1)
    win.ci.layout.setColumnStretchFactor(1, 1)

    # ---- bottom: current values + matrix preview ---------------------------
    bottom = win.addLayout(row=1, col=0, colspan=2)

    p_rb = bottom.addPlot(row=0, col=0, title="Rows: value - baseline")
    p_rb.invertY(True)  # R0 on top, like on the panel
    p_rb.getAxis("left").setTicks([list(enumerate(ROW_NAMES))])
    p_rb.getAxis("bottom").enableAutoSIPrefix(False)
    p_rb.showGrid(x=True, alpha=0.3)
    row_bars = pg.BarGraphItem(x0=np.zeros(NUM_ROWS), y=np.arange(NUM_ROWS),
                               height=0.7, width=np.zeros(NUM_ROWS),
                               brushes=COLORS[:NUM_ROWS])
    p_rb.addItem(row_bars)

    p_cb = bottom.addPlot(row=0, col=1, title="Columns: value - baseline")
    p_cb.getAxis("bottom").setTicks([list(enumerate(COL_NAMES))])
    p_cb.getAxis("left").enableAutoSIPrefix(False)
    p_cb.showGrid(y=True, alpha=0.3)
    col_bars = pg.BarGraphItem(x=np.arange(NUM_COLS), y0=np.zeros(NUM_COLS),
                               width=0.7, height=np.zeros(NUM_COLS),
                               brushes=COLORS[:NUM_COLS])
    p_cb.addItem(col_bars)

    p_m = bottom.addPlot(row=0, col=2, title="Preview: row delta × col delta")
    p_m.invertY(True)
    p_m.setAspectLocked(True)
    p_m.getAxis("left").setTicks([[(i + 0.5, n) for i, n in enumerate(ROW_NAMES)]])
    p_m.getAxis("bottom").setTicks([[(i + 0.5, n) for i, n in enumerate(COL_NAMES)]])
    heat = pg.ImageItem(np.zeros((NUM_COLS, NUM_ROWS)))  # image is indexed [x, y]
    heat.setLookupTable(pg.colormap.get("viridis").getLookupTable())
    p_m.addItem(heat)
    p_m.setRange(xRange=(0, NUM_COLS), yRange=(0, NUM_ROWS), padding=0)

    win.show()

    show_raw = [False]

    def toggle_raw():
        show_raw[0] = not show_raw[0]
        unit = "raw touchRead value" if show_raw[0] else "value - baseline"
        for p in (p_rh, p_ch):
            p.setLabel("left", unit + ", counts")
        last_count[0] = -1  # force a redraw

    QtGui.QShortcut(QtGui.QKeySequence("B"), win, activated=reader.recapture_baseline)
    QtGui.QShortcut(QtGui.QKeySequence("R"), win, activated=toggle_raw)

    last_count = [-1]
    show_raw[0] = True
    toggle_raw()  # start in "value - baseline" mode and set the axis labels

    def update():
        with reader.lock:
            frames = np.array(reader.frames, dtype=float)
            count, arrivals = reader.count, list(reader.arrivals)
            baseline = None if reader.baseline is None else reader.baseline.copy()
            collected = len(reader.base_acc)
        rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 else 0
        state = "" if baseline is not None else \
            f" | BASELINE {collected}/{BASELINE_FRAMES} - don't touch"
        win.setWindowTitle(f"{reader.status} | {rate:.0f} frames/s{state}"
                           f" | B = new baseline, R = raw/delta")
        if count == last_count[0] or len(frames) == 0:
            return  # nothing new - don't redraw
        last_count[0] = count

        smoothed = moving_average(frames, smooth)
        x = np.arange(count - len(frames) + 1, count + 1)
        if show_raw[0] or baseline is None:
            series = smoothed
        else:
            series = smoothed - baseline
        for i, c in enumerate(row_curves):
            c.setData(x, series[:, i])
        for i, c in enumerate(col_curves):
            c.setData(x, series[:, NUM_ROWS + i])

        if baseline is None:
            return
        delta = smoothed[-1] - baseline
        dr, dc = delta[:NUM_ROWS], delta[NUM_ROWS:]
        row_bars.setOpts(width=dr)
        col_bars.setOpts(height=dc)
        m = np.outer(np.clip(dc, 0, None), np.clip(dr, 0, None))  # [col, row]
        peak = m.max()
        heat.setImage(m, autoLevels=False, levels=(0, peak if peak > 0 else 1))
        if peak > 0:
            r, c = int(np.argmax(dr)), int(np.argmax(dc))
            p_m.setTitle(f"Preview: row delta × col delta | max at {ROW_NAMES[r]}, {COL_NAMES[c]}")

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(30)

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
