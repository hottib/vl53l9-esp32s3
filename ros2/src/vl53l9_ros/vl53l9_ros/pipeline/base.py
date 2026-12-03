"""Common pieces of the host post-processing pipeline (no ROS imports).

Block order (ST TN1641 Fig. 1, our subset):
    Calibration -> TNR -> Radial to perpendicular -> Rate normalization -> Confidence
    -> Reflectance
All maps in FrameState are in raw sensor order (row 0 = bottom row, as in the #F line);
the node converts to image order only for publishing. Distances are in mm.
"""
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np


@dataclass
class FrameState:
    frame: int
    width: int
    height: int
    temp_c: int = 0
    raw_mm: Optional[np.ndarray] = None     # (H, W) uint16 as received (bit 15 masked)
    radial: Optional[np.ndarray] = None     # (H, W) float32 mm, 0 = invalid
    flag: Optional[np.ndarray] = None       # (H, W) bool, bit 15 (STEP4/5 measurement)
    amp: Optional[np.ndarray] = None        # (H, W) float32 amplitude or None
    valid: Optional[np.ndarray] = None      # (H, W) bool
    rays: Optional[np.ndarray] = None       # (H, W, 3) unit rays, optical frame
    xyz: Optional[np.ndarray] = None        # (H, W, 3) float32 mm, NaN = invalid
    z: Optional[np.ndarray] = None          # (H, W) float32 perpendicular depth mm
    signal_rate: Optional[np.ndarray] = None
    confidence: Optional[np.ndarray] = None
    reflectance: Optional[np.ndarray] = None
    refl_flags: Optional[np.ndarray] = None  # int8: 0 ok, -1 below min, +1 above max
    # geometry set by the node: flips (sensor -> image order) and the radial range limits
    flip_v: bool = True
    flip_h: bool = False
    min_range_mm: float = 50.0
    max_range_mm: float = 8000.0

    @classmethod
    def from_frame(cls, f, amp=None, **geom):
        radial = f.mm.astype(np.float32)
        return cls(frame=f.frame, width=f.width, height=f.height, temp_c=f.temp_c,
                   raw_mm=f.mm, radial=radial, flag=f.long_flag.copy(),
                   amp=None if amp is None else np.asarray(amp, dtype=np.float32),
                   valid=radial > 0, **geom)

    @property
    def shape(self):
        return (self.height, self.width)

    @property
    def binning(self) -> float:
        """SPADs per zone (108 SPAD columns; 54 zones at binning 2)."""
        return 108.0 / self.width


# parameter spec: key -> (default, description, range) with range None, ('float', lo, hi)
# or ('int', lo, hi) or ('choice', (a, b, ...))
ParamSpec = Dict[str, Tuple[object, str, Optional[tuple]]]


class Block:
    """One pipeline stage. Subclasses set NAME, TITLE, PARAMS and implement process()."""

    NAME = 'block'           # parameter prefix
    TITLE = 'Block'
    STATUS_KEY = 'block'     # key in ~/pipeline_status
    PARAMS: ParamSpec = {}
    TRIGGERS: Tuple[str, ...] = ()   # bool params that reset themselves to false

    def __init__(self, pipe: 'Pipeline' = None, **values):
        self.pipe = pipe
        self.p = {k: v[0] for k, v in self.PARAMS.items()}
        self.p.update(values)
        self.last_ms = 0.0
        self.stats: dict = {}

    @property
    def enabled(self) -> bool:
        return bool(self.p.get('enable', False))

    # ---- parameters
    def validate(self, key, value) -> Optional[str]:
        spec = self.PARAMS.get(key)
        if spec is None:
            return f'unknown parameter {self.NAME}.{key}'
        rng = spec[2]
        if rng and rng[0] == 'choice' and value not in rng[1]:
            return f'{self.NAME}.{key} must be one of {", ".join(rng[1])}'
        return None

    def set_param(self, key, value):
        old = self.p.get(key)
        self.p[key] = value
        if old != value:
            self.on_change(key, value)

    def on_change(self, key, value):
        """Side effects of a changed parameter (override)."""

    # ---- processing
    def process(self, s: FrameState) -> FrameState:
        return s

    def bypass(self, s: FrameState) -> FrameState:
        return s

    def reset(self):
        pass

    def status(self) -> dict:
        d = {'enable': self.enabled, 'ms': round(self.last_ms, 2)}
        d.update(self.stats)
        return d

    def log(self, level, msg):
        if self.pipe is not None:
            self.pipe.log(level, f'[{self.NAME}] {msg}')

    def request_param(self, key, value):
        """Ask the node to set one of our parameters (e.g. to clear a trigger)."""
        if self.pipe is not None:
            self.pipe.pending.append((f'{self.NAME}.{key}', value))


class Pipeline:
    """Runs the blocks in fixed order; a disabled block runs its bypass()."""

    def __init__(self, blocks: List[Block], log: Callable[[str, str], None] = None):
        self.blocks = blocks
        self.by_name = {b.NAME: b for b in blocks}
        for b in blocks:
            b.pipe = self
        self._log = log
        self.pending: List[Tuple[str, object]] = []
        self.total_ms = 0.0

    def __getitem__(self, name) -> Block:
        return self.by_name[name]

    @property
    def order(self):
        return [b.NAME for b in self.blocks]

    def log(self, level, msg):
        if self._log is not None:
            self._log(level, msg)

    def run(self, s: FrameState) -> FrameState:
        t_all = time.perf_counter()
        for b in self.blocks:
            t0 = time.perf_counter()
            s = b.process(s) if b.enabled else b.bypass(s)
            b.last_ms = (time.perf_counter() - t0) * 1e3
        self.total_ms = (time.perf_counter() - t_all) * 1e3
        return s

    def reset_temporal(self):
        """Clear the state of the temporal blocks (TNR memory, confidence statistics)."""
        for name in ('tnr', 'conf'):
            if name in self.by_name:
                self.by_name[name].reset()

    def params(self):
        """[(full name, default, description, range)] of all blocks, in pipeline order."""
        out = []
        for b in self.blocks:
            for k, (d, desc, rng) in b.PARAMS.items():
                out.append((f'{b.NAME}.{k}', d, desc, rng))
        return out

    def route(self, name):
        """'tnr.max_counter' -> (block, 'max_counter') or (None, None)."""
        if '.' not in name:
            return None, None
        prefix, key = name.split('.', 1)
        b = self.by_name.get(prefix)
        if b is None or key not in b.PARAMS:
            return None, None
        return b, key

    def status(self) -> Dict[str, dict]:
        d = {b.STATUS_KEY: b.status() for b in self.blocks}
        d['order'] = [b.STATUS_KEY for b in self.blocks]
        d['total_ms'] = round(self.total_ms, 2)
        return d


def neighbours3x3(a: np.ndarray, fill=np.nan) -> np.ndarray:
    """(9, H, W) stack of the 3x3 neighbourhood values (centre included), padded with fill."""
    p = np.pad(a, 1, constant_values=fill)
    h, w = a.shape
    return np.stack([p[i:i + h, j:j + w] for i in range(3) for j in range(3)])


@dataclass
class FrameCapture:
    """Collects N frames of one or more maps of one size."""
    n: int
    maps: Dict[str, list] = field(default_factory=dict)

    def add(self, **maps) -> bool:
        if any(lst and np.shape(lst[0]) != np.shape(maps[k])
               for k, lst in self.maps.items() if k in maps):
            self.maps = {}                      # frame size changed: start over
        for k, v in maps.items():
            self.maps.setdefault(k, []).append(np.array(v))
        return self.count >= self.n

    @property
    def count(self):
        return min((len(v) for v in self.maps.values()), default=0)

    @property
    def progress(self):
        return [self.count, self.n]
