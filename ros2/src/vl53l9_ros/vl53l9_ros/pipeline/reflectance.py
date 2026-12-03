"""Reflectance block (TN1641 sec. 8), our Lambertian approximation.

  reflectance = k * signal_rate * d^2 / cos(incidence)          d = radial distance in m

incidence = angle between the ray and the local surface normal (from the 3x3 xyz
neighbourhood; refl.use_incidence, cos clipped at refl.min_cos). k is calibrated with a
capture on a target of known reflectance refl.ref_reflectance (k = ref / median of the
uncalibrated value over the central zones), stored in refl.cal_file. Uncalibrated, k = 1
(relative values) and the min / max limits are not applied.
Validation (ST minimum-reflectance): calibrated zones below refl.min_reflectance or above
refl.max_reflectance (0 = no upper limit) get refl_flags -1 / +1 and, with
refl.reject_invalid, become invalid. Needs rate normalization (signal_rate).
"""
import json
import os
import time

import numpy as np

from vl53l9_ros.pipeline.base import Block, FrameCapture


def incidence_cos(xyz: np.ndarray, rays: np.ndarray, min_cos: float) -> np.ndarray:
    """|cos| between the ray and the surface normal from central differences of xyz."""
    p = np.pad(xyz.astype(np.float64), ((1, 1), (1, 1), (0, 0)), mode='edge')
    dx = p[1:-1, 2:] - p[1:-1, :-2]
    dy = p[2:, 1:-1] - p[:-2, 1:-1]
    n = np.cross(dx, dy)
    norm = np.linalg.norm(n, axis=-1)
    with np.errstate(all='ignore'):
        c = np.abs(np.sum(n * rays, axis=-1)) / norm
    c = np.where(np.isfinite(c), c, 1.0)     # holes / edges: assume facing the sensor
    return np.clip(c, min_cos, 1.0)


class ReflectanceBlock(Block):
    NAME = 'refl'
    TITLE = 'Reflectance'
    STATUS_KEY = 'reflectance'
    TRIGGERS = ('capture_calibration',)
    PARAMS = {
        'enable': (False, 'Lambertian reflectance estimate (needs rate normalization)', None),
        'use_incidence': (True, 'divide by cos(incidence) from the local surface normal', None),
        'min_cos': (0.2, 'cos(incidence) is clipped at this', ('float', 0.01, 1)),
        'ref_reflectance': (0.5, 'reflectance of the calibration target (0..1)',
                            ('float', 0.01, 1)),
        'cal_file': ('~/.ros/vl53l9_reflectance_cal.json', 'reflectance calibration (k)', None),
        'cal_frames': (20, 'frames averaged for a calibration capture', ('int', 1, 1000)),
        'capture_calibration': (False, 'set true to calibrate on the reference target now '
                                       '(fills the central view, resets itself)', None),
        'min_reflectance': (0.0, 'calibrated zones below are flagged (ST minimum-reflectance)',
                            ('float', 0, 10)),
        'max_reflectance': (0.0, 'calibrated zones above are flagged (0 = no limit)',
                            ('float', 0, 100)),
        'reject_invalid': (True, 'flagged zones become invalid (dropped from the cloud)', None),
        'display_max': (1.0, 'reflectance shown white in color_mode reflectance',
                        ('float', 0.01, 100)),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self.k = None
        self.cal_info = {}
        self.capture = None
        self.last_capture = {}

    def load_files(self):
        try:
            with open(os.path.expanduser(self.p['cal_file'])) as fh:
                self.cal_info = json.load(fh)
            self.k = float(self.cal_info['k'])
            self.log('info', f'reflectance calibration loaded: k = {self.k:.4g}')
        except (OSError, ValueError, KeyError, TypeError):
            self.k, self.cal_info = None, {}

    def on_change(self, key, value):
        if key == 'capture_calibration' and value:
            self.capture = FrameCapture(self.p['cal_frames'])
            self.log('info', f'reflectance calibration: target of reflectance '
                             f'{self.p["ref_reflectance"]} in the centre, keep still for '
                             f'{self.capture.n} frames')
        elif key == 'cal_file':
            self.load_files()

    def raw_value(self, s):
        """signal_rate * d^2 / cos (k = 1)."""
        d_m = s.radial.astype(np.float64) * 1e-3
        v = s.signal_rate * d_m * d_m
        if self.p['use_incidence'] and s.xyz is not None and s.rays is not None:
            v = v / incidence_cos(s.xyz, s.rays, self.p['min_cos'])
        return np.where(s.valid, v, np.nan)

    def _feed_capture(self, s, raw):
        if self.capture is None:
            return
        if not self.capture.add(raw=raw):
            return
        cap, self.capture = self.capture, None
        self.request_param('capture_calibration', False)
        with np.errstate(all='ignore'):
            m = np.nanmedian(np.array(cap.maps['raw']), axis=0)
        h, w = m.shape
        c = m[h // 4:h - h // 4, w // 4:w - w // 4]
        c = c[np.isfinite(c) & (c > 0)]
        if c.size < 10:
            self.last_capture = {'ok': False, 'error': 'too few valid central zones'}
            self.log('error', 'reflectance calibration failed: too few valid central zones')
            return
        k = self.p['ref_reflectance'] / float(np.median(c))
        info = {'k': k, 'ref_reflectance': self.p['ref_reflectance'],
                'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'frames': cap.n,
                'raw_median': float(np.median(c)), 'use_incidence': self.p['use_incidence'],
                'distance_mm': round(float(np.median(s.radial[s.valid])), 1)
                if s.valid.any() else None}
        path = os.path.expanduser(self.p['cal_file'])
        try:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            with open(path, 'w') as fh:
                json.dump(info, fh, indent=1)
        except OSError as e:
            self.log('warn', f'could not save {path}: {e}')
        self.k, self.cal_info = k, info
        self.last_capture = {'ok': True}
        self.log('info', f'reflectance calibrated: k = {k:.4g}')

    def bypass(self, s):
        s.reflectance = None
        s.refl_flags = None
        self.stats = {'active': False}
        return s

    def process(self, s):
        s.reflectance, s.refl_flags = None, None
        if s.signal_rate is None:
            self.stats = {'active': False, 'reason': 'needs rate normalization with amplitude'}
            return s
        raw = self.raw_value(s)
        self._feed_capture(s, raw)
        calibrated = self.k is not None
        refl = raw * (self.k if calibrated else 1.0)
        flags = np.zeros(s.shape, dtype=np.int8)
        if calibrated:
            lo, hi = self.p['min_reflectance'], self.p['max_reflectance']
            flags[s.valid & (refl < lo)] = -1
            if hi > 0:
                flags[s.valid & (refl > hi)] = 1
            if self.p['reject_invalid']:
                s.valid = s.valid & (flags == 0)
        s.reflectance = refl.astype(np.float32)
        s.refl_flags = flags
        v = refl[np.isfinite(refl)]
        self.stats = {'active': True, 'calibrated': calibrated,
                      'median': round(float(np.median(v)), 4) if v.size else None,
                      'below_min': int((flags == -1).sum()), 'above_max': int((flags == 1).sum())}
        return s

    def status(self):
        d = super().status()
        d['k'] = self.k
        d['calibration'] = self.cal_info or None
        if self.capture is not None:
            d['capturing'] = self.capture.progress
        d['last_capture'] = self.last_capture
        return d
