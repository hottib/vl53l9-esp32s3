"""Confidence block (TN1641 sec. 9), our model (confidence.py).

ST compares a signal metric with threshold maps that depend on ambient, exposure and cover
glass (not documented). Ours: temporal x spatial x signal x flag factors, see confidence.py.
The signal factor uses the normalised signal rate (rate * exposure_ms, i.e. vignetting
corrected amplitude) when rate normalization is active, else the raw amplitude, else 1.
Zones below conf.min_confidence become invalid.
Disabled: confidence = 1 for valid zones (all green), nothing is dropped.
"""
import numpy as np

from vl53l9_ros.confidence import Confidence, ConfidenceParams
from vl53l9_ros.pipeline.base import Block

COLOR_MODES = ('confidence', 'range', 'reflectance', 'none')


class ConfidenceBlock(Block):
    NAME = 'conf'
    TITLE = 'Confidence'
    STATUS_KEY = 'confidence'
    PARAMS = {
        'enable': (False, 'compute the per-zone confidence (false: confidence = 1)', None),
        'color_mode': ('confidence', 'cloud colour: confidence (red 0, yellow 0.5, green 1), '
                                     'range (rainbow), reflectance (grey) or none (white)',
                       ('choice', COLOR_MODES)),
        'min_confidence': (0.0, 'zones below this confidence are dropped (NaN)',
                           ('float', 0, 1)),
        'threshold_scaler': (1.0, '> 1 tightens all thresholds (ST conf-threshold-scaler)',
                             ('float', 0.01, 100)),
        'temporal_sigma_mm': (5.0, 'temporal std giving factor exp(-1)', ('float', 0.1, 1000)),
        'temporal_alpha': (0.2, 'weight of the moving mean / variance', ('float', 0.001, 1)),
        'jump_mm': (50.0, 'larger jumps restart the temporal statistics of a zone',
                    ('float', 0, 10000)),
        'spatial_mm': (15.0, 'distance to the 3x3 median giving factor exp(-1)',
                       ('float', 0.1, 1000)),
        'amp_ref': (500.0, 'amplitude (or rate x exposure) giving signal factor 1',
                    ('float', 1, 1e6)),
        'long_flag_factor': (1.0, 'factor for zones with bit 15 set (STEP4/5 measurement)',
                             ('float', 0, 1)),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self.conf = Confidence(ConfidenceParams())
        self._sync()
        self.frac_low = 0.0

    def _sync(self):
        for k in ConfidenceParams.names():
            setattr(self.conf.p, k, self.p[k])

    def on_change(self, key, value):
        self._sync()
        if key == 'enable':
            self.conf.reset()

    def reset(self):
        self.conf.reset()

    def bypass(self, s):
        s.confidence = np.where(s.valid, 1.0, 0.0).astype(np.float32)
        self.stats = {'mean': None, 'signal': None, 'frac_below_min': 0.0}
        self.frac_low = 0.0
        return s

    def process(self, s):
        signal, src = None, None
        if s.signal_rate is not None:
            exp_ms = self.pipe['rate'].p['exposure_ms'] if self.pipe and 'rate' in self.pipe.by_name else 1.0
            signal, src = s.signal_rate * exp_ms, 'rate'
        elif s.amp is not None:
            signal, src = s.amp, 'amplitude'
        z = np.where(s.valid, s.radial, 0.0)
        conf = self.conf.update(z, s.flag, signal)
        nv = int(s.valid.sum())
        low = s.valid & (conf < self.p['min_confidence'])
        self.frac_low = float(low.sum() / max(nv, 1))
        s.valid = s.valid & ~low
        s.confidence = conf
        self.stats = {'mean': round(self.conf.mean_conf, 3), 'signal': src,
                      'frac_below_min': round(self.frac_low, 3)}
        return s

    def status(self):
        d = super().status()
        d.update({'color_mode': self.p['color_mode'], 'min_confidence': self.p['min_confidence'],
                  'threshold_scaler': self.p['threshold_scaler']})
        return d
