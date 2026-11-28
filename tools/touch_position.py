"""Finger position on the row/column line matrix from raw touchRead() frames.

Pure numpy, no GUI: feed one frame at a time to TouchTracker.update().
The same steps can later be ported to the firmware.

Pipeline for every frame:
  1. Smoothing      EMA on the raw value of every line.
  2. Baseline       mean of the first frames (no finger), then it follows
                    drift (~1 s time constant) while nobody touches the panel,
                    so the idle signal stays near zero. Frozen during a touch.
  3. Signal         delta = value - baseline, in counts. All thresholds are in
                    counts: the real disturbance is slow drift (~300 counts),
                    which a per-line noise sigma does not see. No dead zone:
                    small signals of the weak axis make the position accurate.
                    (z = delta / noise is still returned, for display.)
  4. Per axis       peak line + its stronger neighbour = axis strength. A finger
                    between two lines splits its signal over both of them, so
                    the pair sees it even when each single line is weak.
                    Position = centroid of the 3 lines around the peak, which
                    gives a fractional coordinate (e.g. row 2.4).
  5. Detection      in raw counts, on the strongest line: a finger gives
                    12000..30000, idle drift ~300, so "is there a finger" is a
                    plain threshold with hysteresis + debounce. One strong line
                    is enough, so a weak axis never hides the touch. Detection
                    and position are separate: the threshold does not cut the
                    small signals the position needs.
  6. Weak axis      while touching, an axis is trusted down to a lower
                    threshold; below it, its last good position is held for a
                    while ("held"), after that it is "unknown" and only the
                    other coordinate is reported.
  7. Position EMA   jitter filter on the final coordinates.
  8. Geometry       line coordinates -> mm on the diamond pattern (Geometry).
"""
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

OK, HELD, UNKNOWN = "ok", "held", "unknown"


@dataclass
class Geometry:
    """Diamond pattern of the panel, everything in mm.

    Every line is a chain of full diamonds (10x10 mm squares turned by 45°).
    Column m links the "vertical" diamonds V(n, m); row n links the
    "horizontal" diamonds H(n, m). H(n, m) sits half a pitch left of and
    below V(n, m):

         V(0,0)       V(0,1)            x ->   C0 is the leftmost column,
      H(0,0)  H(0,1)       H(0,2)       y |    R0 the top row
         V(1,0)       V(1,1)              v
      H(1,0)  H(1,1)       H(1,2)

    Neighbouring V and H diamonds face each other across a gap, so their
    centres are (side + gap) apart along the 45° diagonal, and the distance
    between two lines of the same kind is pitch = (side + gap) * sqrt(2).
    Origin (0, 0) = top-left corner of the bounding box of all diamonds.
    """
    num_rows: int = 6
    num_cols: int = 6
    side_mm: float = 10.0        # side of one square diamond
    gap_mm: float = 2.0          # gap between neighbouring diamonds

    @property
    def pitch(self):             # distance between neighbouring lines, ~17 mm
        return (self.side_mm + self.gap_mm) * np.sqrt(2)

    @property
    def half_diag(self):         # centre-to-corner of one diamond, ~7.1 mm
        return self.side_mm / np.sqrt(2)

    @property
    def size(self):              # (width, height) of the whole pattern
        return (self.col_x(self.num_cols - 1) + self.half_diag,
                self.row_y(self.num_rows - 1) + self.half_diag)

    def col_x(self, m):
        """x of column m (fractional m allowed)."""
        return self.half_diag + self.pitch * (m + 0.5)

    def row_y(self, n):
        """y of row n (fractional n allowed)."""
        return self.half_diag + self.pitch * (n + 0.5)

    def diamonds(self):
        """[(kind, n, m, x, y)] centres of every diamond, kind 'V' or 'H'."""
        out = []
        for n in range(self.num_rows):
            for m in range(self.num_cols):
                out.append(("V", n, m, self.col_x(m), self.row_y(n) - self.pitch / 2))
                out.append(("H", n, m, self.col_x(m) - self.pitch / 2, self.row_y(n)))
        return out

    def nearest_diamond(self, x, y):
        """(kind, n, m) of the diamond whose centre is closest to (x, y)."""
        k, n, m, _, _ = min(self.diamonds(), key=lambda d: (d[3] - x) ** 2 + (d[4] - y) ** 2)
        return k, n, m


@dataclass
class Params:
    baseline_frames: int = 50    # frames averaged for the initial baseline
    smooth_alpha: float = 0.4    # EMA weight of the newest raw frame (1 = no smoothing)
    noise_floor: float = 3.0     # counts; a line's sigma is never taken below this
    touch_on: float = 5000.0     # counts on the strongest line to start a touch
                                 # (real panel: finger 12000..30000, idle ~300)
    touch_off: float = 2500.0    # counts; touch ends below this (hysteresis)
    debounce: int = 2            # frames above touch_on before a touch starts
    axis_min: float = 400.0      # counts; weakest axis strength (peak + neighbour)
                                 # still trusted in a touch - must be above what idle
                                 # drift leaves on two neighbouring lines
    centroid_floor: float = 150.0  # counts subtracted from centroid weights, so drift
                                   # on idle neighbours does not pull the position
    hold_frames: int = 40        # frames a lost axis keeps its last position
    pos_alpha: float = 0.5       # EMA weight of the newest position (1 = no smoothing)
    drift_alpha: float = 0.01    # baseline update speed while not touched (~1 s at 100 fps)


@dataclass
class Axis:
    pos: Optional[float]         # fractional line index (0 .. n-1), None if unknown
    status: str                  # OK / HELD / UNKNOWN
    strength: float              # peak + stronger neighbour, counts
    peak: int                    # line with the biggest signal


@dataclass
class Result:
    ready: bool                  # False while the baseline is being collected
    collected: int = 0           # baseline frames collected so far
    z: np.ndarray = field(default_factory=lambda: np.zeros(0))  # signal per line, sigma
    delta: np.ndarray = field(default_factory=lambda: np.zeros(0))  # value - baseline, counts
    touched: bool = False
    strength: float = 0.0        # row strength + col strength, counts
    peak: float = 0.0            # biggest value - baseline over all lines, counts
    row: Optional[Axis] = None
    col: Optional[Axis] = None
    x_mm: Optional[float] = None     # finger position on the panel (None if unknown)
    y_mm: Optional[float] = None
    diamond: Optional[tuple] = None  # (kind 'V'/'H', n, m) under the finger, if both known


def axis_strength(d):
    """Peak line + its stronger neighbour (negative values count as 0)."""
    w = np.clip(d, 0, None)
    p = int(np.argmax(w))
    left = w[p - 1] if p > 0 else 0.0
    right = w[p + 1] if p + 1 < len(w) else 0.0
    return float(w[p] + max(left, right)), p


def centroid(d, peak, floor):
    """Weighted centre of the peak and its two neighbours -> fractional index."""
    lo, hi = max(peak - 1, 0), min(peak + 2, len(d))
    w = np.clip(d[lo:hi] - floor, 0, None)
    if w.sum() <= 0:
        return float(peak)
    return float(np.dot(np.arange(lo, hi), w) / w.sum())


class TouchTracker:
    def __init__(self, num_rows, num_cols, params=None, geometry=None):
        self.nr, self.nc = num_rows, num_cols
        self.p = params or Params()
        self.geo = geometry or Geometry(num_rows, num_cols)
        self.reset()

    def reset(self):
        """Forget everything and collect a new baseline (no finger on the panel!)."""
        self.ema = None
        self.collect = []
        self.baseline = None
        self.sigma = None
        self.touched = False
        self.above = 0                       # consecutive frames above touch_on
        self.last = [None, None]             # last trusted position: row, col
        self.age = [0, 0]                    # frames since that position was trusted

    def update(self, raw):
        p = self.p
        raw = np.asarray(raw, dtype=float)
        self.ema = raw.copy() if self.ema is None else \
            self.ema + p.smooth_alpha * (raw - self.ema)

        # ---- 2. baseline -----------------------------------------------------
        if self.baseline is None:
            self.collect.append(self.ema.copy())
            if len(self.collect) < p.baseline_frames:
                return Result(ready=False, collected=len(self.collect))
            c = np.array(self.collect)
            self.baseline = c.mean(axis=0)
            self.sigma = np.maximum(c.std(axis=0), p.noise_floor)

        delta = self.ema - self.baseline
        z = delta / self.sigma                                     # 3.
        dr, dc = delta[:self.nr], delta[self.nr:]

        sr, pr = axis_strength(dr)                                 # 4.
        sc, pc = axis_strength(dc)
        total = sr + sc
        peak = float(np.max(delta))

        # ---- 5. touch detection with hysteresis + debounce -------------------
        if self.touched:
            if peak < p.touch_off:
                self.touched = False
                self.last = [None, None]
        else:
            self.above = self.above + 1 if peak > p.touch_on else 0
            if self.above >= p.debounce:
                self.touched = True
                self.last = [None, None]
                self.age = [0, 0]

        # Baseline follows drift (temperature, humidity, the ~300 counts the
        # real panel wanders) whenever there is no finger, so idle lines stay
        # near zero and do not disturb the weak axis of the next touch.
        # It also absorbs constant offsets (wires moved, a cable touched the
        # table) of any size below touch_on. A real finger reaches touch_on in
        # a fraction of a second, so the baseline barely moves meanwhile.
        if not self.touched:
            self.baseline += p.drift_alpha * (self.ema - self.baseline)
        # A line far *below* its baseline cannot be a finger: the baseline was
        # taken with a finger on it. Let that line recover fast, even while
        # another finger position is being tracked.
        neg = delta < -p.touch_off
        self.baseline[neg] += 20 * p.drift_alpha * (self.ema[neg] - self.baseline[neg])

        res = Result(ready=True, z=z, delta=delta, touched=self.touched,
                     strength=total, peak=peak)
        if not self.touched:
            res.row = Axis(None, UNKNOWN, sr, pr)
            res.col = Axis(None, UNKNOWN, sc, pc)
            return res

        # ---- 6./7. position per axis -----------------------------------------
        axes = []
        for k, (dd, s, peak) in enumerate(((dr, sr, pr), (dc, sc, pc))):
            if s >= p.axis_min:
                new = centroid(dd, peak, p.centroid_floor)
                old = self.last[k]
                self.last[k] = new if old is None else old + p.pos_alpha * (new - old)
                self.age[k] = 0
                axes.append(Axis(self.last[k], OK, s, peak))
            elif self.last[k] is not None and self.age[k] < p.hold_frames:
                self.age[k] += 1
                axes.append(Axis(self.last[k], HELD, s, peak))
            else:
                self.last[k] = None
                axes.append(Axis(None, UNKNOWN, s, peak))
        res.row, res.col = axes

        # ---- 8. line coordinates -> mm on the panel --------------------------
        # Rows give y, columns give x. A finger centred on a V diamond splits
        # the row signal evenly between rows n-1 and n (row pos n - 0.5), which
        # maps exactly onto that diamond's centre - the half-pitch offset of
        # the two diamond grids is taken care of by col_x / row_y.
        if res.col.pos is not None:
            res.x_mm = self.geo.col_x(res.col.pos)
        if res.row.pos is not None:
            res.y_mm = self.geo.row_y(res.row.pos)
        if res.x_mm is not None and res.y_mm is not None:
            res.diamond = self.geo.nearest_diamond(res.x_mm, res.y_mm)
        return res
