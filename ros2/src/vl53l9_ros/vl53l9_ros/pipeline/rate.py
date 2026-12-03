"""Rate normalization block (TN1641 sec. 7), our approximation.

  signal_rate = amplitude / (exposure_ms * ref)      per zone, amplitude counts per ms

ref is the reference amplitude map normalised to mean 1 (lens vignetting / signal
uniformity), from
  source capture: our own capture on a flat, uniform target facing the sensor: median
                  amplitude per zone times (d / mean d)^2 (removes the 1/d^2 fall-off),
                  saved with distance and exposure in rate.ref_file (+ .json)
  source otp:     the 7x5 OTP lens amplitude map (calibration.lens_calibration), bilinear
                  upsampled. Our decoding (layout not documented) correlates 0.87 with the
                  measured vignetting of our sensor.
Ambient: not streamed by the firmware, so ST's ambient rescaling / ambient rate is a TODO.
Without amplitude frames (#A, firmware VL53L9_EMIT_AMPLITUDE 1) the block passes through
and reports active = false.
"""
import json
import os
import time

import numpy as np

from vl53l9_ros.calibration import lens_calibration
from vl53l9_ros.pipeline.base import Block, FrameCapture


def upsample_bilinear(m: np.ndarray, h: int, w: int) -> np.ndarray:
    """Coarse map (sensor order) sampled at the zone centres of an (h, w) frame."""
    mh, mw = m.shape
    y = (np.arange(h) + 0.5) / h * mh - 0.5
    x = (np.arange(w) + 0.5) / w * mw - 0.5
    y = np.clip(y, 0, mh - 1)
    x = np.clip(x, 0, mw - 1)
    y0, x0 = np.floor(y).astype(int), np.floor(x).astype(int)
    y1, x1 = np.minimum(y0 + 1, mh - 1), np.minimum(x0 + 1, mw - 1)
    fy, fx = (y - y0)[:, None], (x - x0)[None, :]
    top = m[y0][:, x0] * (1 - fx) + m[y0][:, x1] * fx
    bot = m[y1][:, x0] * (1 - fx) + m[y1][:, x1] * fx
    return top * (1 - fy) + bot * fy


def reference_from_capture(amps: np.ndarray, radials: np.ndarray):
    """(N, H, W) amplitude and radial mm frames -> (ref map mean 1, info)."""
    a = np.median(np.asarray(amps, dtype=np.float64), axis=0)
    r = np.asarray(radials, dtype=np.float64)
    r = np.where(r > 0, r, np.nan)
    with np.errstate(all='ignore'):
        d = np.nanmedian(r, axis=0)
    ok = np.isfinite(d) & (a > 0)
    if ok.sum() < 10:
        raise ValueError('too few valid zones with amplitude')
    dm = float(np.mean(d[ok]))
    ref = np.where(ok, a * (d / dm) ** 2, np.nan)
    ref /= np.nanmean(ref)
    ref = np.where(np.isfinite(ref), ref, 1.0)
    info = {'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'frames': int(len(amps)),
            'shape': list(a.shape), 'distance_mm': round(dm, 1),
            'amplitude_median': round(float(np.median(a[ok])), 1),
            'ref_min': round(float(ref.min()), 3), 'ref_max': round(float(ref.max()), 3)}
    return ref.astype(np.float32), info


class RateBlock(Block):
    NAME = 'rate'
    TITLE = 'Rate normalization'
    STATUS_KEY = 'rate'
    TRIGGERS = ('capture_reference',)
    PARAMS = {
        'enable': (False, 'signal rate = amplitude / (exposure_ms * reference map)', None),
        'source': ('otp', 'reference map: otp (7x5 OTP lens map) or capture (own capture)',
                   ('choice', ('otp', 'capture'))),
        'exposure_ms': (4.0, 'exposure in ms, must match the firmware VL53L9_EXPOSURE_MS',
                        ('float', 0.1, 100)),
        'ref_file': ('~/.ros/vl53l9_ref_amplitude.npy', 'captured reference amplitude map',
                     None),
        'ref_frames': (20, 'frames averaged for a reference capture', ('int', 1, 1000)),
        'capture_reference': (False, 'set true to capture the reference amplitude now: flat, '
                                     'uniform target facing the sensor (resets itself)', None),
        'min_ref': (0.2, 'reference values are clipped to at least this (no division blow-up)',
                    ('float', 0.01, 1)),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self.captured = None
        self.captured_info = {}
        self.capture = None
        self.last_capture = {}
        self._cache = {}

    def load_files(self):
        path = os.path.expanduser(self.p['ref_file'])
        try:
            self.captured = np.load(path, allow_pickle=False).astype(np.float32)
        except (OSError, ValueError):
            self.captured = None
            return
        try:
            with open(os.path.splitext(path)[0] + '.json') as fh:
                self.captured_info = json.load(fh)
        except (OSError, ValueError):
            self.captured_info = {}
        self.log('info', f'reference amplitude loaded: {self.captured_info}')

    def on_change(self, key, value):
        self._cache = {}
        if key == 'capture_reference' and value:
            self.capture = FrameCapture(self.p['ref_frames'])
            self.log('info', f'reference capture: flat uniform target, keep still for '
                             f'{self.capture.n} frames (needs amplitude frames)')
        elif key == 'ref_file':
            self.load_files()

    def ref_map(self, h, w):
        """Normalised reference (mean 1, clipped at min_ref), or (None, reason)."""
        key = (h, w, self.p['source'], self.p['min_ref'], id(self.captured),
               id(self.pipe['calib'].otp) if self.pipe and 'calib' in self.pipe.by_name else 0)
        if key in self._cache:
            return self._cache[key]
        ref, why = None, ''
        if self.p['source'] == 'capture':
            if self.captured is None:
                why = 'no captured reference (press Capture rate reference)'
            elif self.captured.shape != (h, w):
                why = f'captured reference is {self.captured.shape[1]}x{self.captured.shape[0]}'
            else:
                ref = self.captured.astype(np.float64)
        else:
            otp = self.pipe['calib'].otp if self.pipe and 'calib' in self.pipe.by_name else None
            if otp is None:
                why = 'no OTP data (#C) yet'
            else:
                ref = upsample_bilinear(lens_calibration(otp.data)['map'].astype(np.float64),
                                        h, w)
        if ref is not None:
            ref = np.maximum(ref / ref.mean(), self.p['min_ref']).astype(np.float32)
        self._cache = {key: (ref, why)}
        return ref, why

    def _feed_capture(self, s):
        if self.capture is None or s.amp is None:
            return
        if not self.capture.add(amp=s.amp, radial=s.radial):
            return
        cap, self.capture = self.capture, None
        self.request_param('capture_reference', False)
        try:
            ref, info = reference_from_capture(cap.maps['amp'], cap.maps['radial'])
        except ValueError as e:
            self.last_capture = {'ok': False, 'error': str(e)}
            self.log('error', f'reference capture failed: {e}')
            return
        info['exposure_ms'] = self.p['exposure_ms']
        path = os.path.expanduser(self.p['ref_file'])
        try:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            np.save(path, ref)
            with open(os.path.splitext(path)[0] + '.json', 'w') as fh:
                json.dump(info, fh, indent=1)
        except OSError as e:
            self.log('warn', f'could not save the reference: {e}')
        self.captured, self.captured_info, self._cache = ref, info, {}
        self.last_capture = {'ok': True}
        self.log('info', f'reference amplitude captured: {info}')

    def bypass(self, s):
        self._feed_capture(s)
        s.signal_rate = None
        self.stats = {'active': False}
        return s

    def process(self, s):
        self._feed_capture(s)
        s.signal_rate = None
        if s.amp is None:
            self.stats = {'active': False, 'reason': 'no amplitude frames (#A)'}
            return s
        ref, why = self.ref_map(s.height, s.width)
        if ref is None:
            self.stats = {'active': False, 'reason': why}
            return s
        rate = s.amp / (self.p['exposure_ms'] * ref)
        s.signal_rate = np.where(s.valid, rate, 0.0).astype(np.float32)
        v = s.signal_rate[s.valid]
        self.stats = {'active': True, 'source': self.p['source'],
                      'rate_median': round(float(np.median(v)), 2) if v.size else None,
                      'ref_min': round(float(ref.min()), 3), 'ref_max': round(float(ref.max()), 3)}
        return s

    def status(self):
        d = super().status()
        d['captured'] = dict(self.captured_info) if self.captured is not None else None
        if self.capture is not None:
            d['capturing'] = self.capture.progress
        d['last_capture'] = self.last_capture
        return d
