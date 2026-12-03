"""Host-side flat-field calibration (alternative to the OTP offsets), no ROS imports.

Capture: point the sensor at a flat wall / floor that fills the view, keep it still, average
N raw frames (median per zone), fit a plane through the projected points (3-sigma outlier
rejection) and store, per zone, the radial correction that moves the zone onto that plane:

    corr = t_plane - r_measured     (mm, sensor order, NaN = no correction)
    t_plane = (c . n) / (ray . n)   range where the zone's ray meets the fitted plane

Apply: z_cal = z + corr on the raw radial distance (sensor order, before projection).
It removes the systematic per-zone and lens / FOV errors seen on that plane; it is exact for
the capture distance and approximate for others.
Stored as <file>.npy (float32 H x W) plus <file>.json (capture info).
"""
import json
import os
import time
from typing import Optional

import numpy as np


def _plane(P: np.ndarray):
    c = P.mean(axis=0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][2]
    return c, n


def compute_flatfield(frames_mm: np.ndarray, rays_sensor: np.ndarray, max_abs_mm: float = 100.0):
    """frames_mm (N, H, W) raw mm, 0 = invalid; rays_sensor (H, W, 3) unit rays in sensor order.

    Returns (corr float32 (H, W) with NaN, info dict). Raises ValueError if the fit fails.
    """
    f = np.asarray(frames_mm, dtype=np.float64)
    f = np.where(f > 0, f, np.nan)
    with np.errstate(all='ignore'):
        med = np.nanmedian(f, axis=0)
    ok = np.isfinite(med)
    if ok.sum() < 10:
        raise ValueError(f'only {int(ok.sum())} valid zones')
    P = rays_sensor * med[..., None]
    good = ok
    c, n = _plane(P[good])
    for _ in range(3):
        res = (P - c) @ n
        s = np.nanstd(res[ok])
        good = ok & (np.abs(res) <= 3.0 * max(s, 1e-6))
        if good.sum() < 10:
            raise ValueError('plane fit failed (too many outliers)')
        c, n = _plane(P[good])
    with np.errstate(all='ignore'):
        t = (c @ n) / (rays_sensor @ n)
    corr = t - med
    corr[~ok | ~np.isfinite(corr) | (np.abs(corr) > max_abs_mm)] = np.nan
    res = ((P - c) @ n)[good]
    P2 = rays_sensor * (med + np.nan_to_num(corr))[..., None]
    res2 = ((P2 - c) @ n)[good & np.isfinite(corr)]
    info = {
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'frames': int(f.shape[0]),
        'shape': [int(med.shape[0]), int(med.shape[1])],
        'valid_zones': int(np.isfinite(corr).sum()),
        'plane_inliers': int(good.sum()),
        'plane_dist_mm': round(float(abs(c @ n)), 1),
        'rms_before_mm': round(float(np.sqrt(np.mean(res ** 2))), 2),
        'rms_after_mm': round(float(np.sqrt(np.mean(res2 ** 2))), 2) if res2.size else None,
        'corr_min_mm': round(float(np.nanmin(corr)), 1),
        'corr_max_mm': round(float(np.nanmax(corr)), 1),
        'corr_std_mm': round(float(np.nanstd(corr)), 2),
    }
    return corr.astype(np.float32), info


class FlatField:

    def __init__(self, corr: np.ndarray, info: dict = None):
        self.corr = np.asarray(corr, dtype=np.float32)
        self.info = dict(info or {})
        self.warning = ''

    def apply(self, z: np.ndarray) -> np.ndarray:
        """Radial mm (sensor order, 0 = invalid) -> corrected float32, <= 0 becomes 0."""
        z = np.asarray(z, dtype=np.float32)
        if z.shape != self.corr.shape:
            self.warning = (f'flat-field is {self.corr.shape[1]}x{self.corr.shape[0]}, frame is '
                            f'{z.shape[1]}x{z.shape[0]}: not applied (capture a new one)')
            return z
        self.warning = ''
        out = np.where((z > 0) & np.isfinite(self.corr), z + self.corr, z).astype(np.float32)
        out[out <= 0] = 0.0
        return out

    def summary(self) -> dict:
        d = {'loaded': True}
        d.update(self.info)
        return d

    def save(self, path: str):
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp.npy'
        np.save(tmp, self.corr)
        os.replace(tmp, path)
        with open(os.path.splitext(path)[0] + '.json', 'w') as fh:
            json.dump(self.info, fh, indent=1)

    @classmethod
    def load(cls, path: str) -> Optional['FlatField']:
        path = os.path.expanduser(path)
        try:
            corr = np.load(path, allow_pickle=False)
        except (OSError, ValueError):
            return None
        if corr.ndim != 2:
            return None
        info = {}
        try:
            with open(os.path.splitext(path)[0] + '.json') as fh:
                info = json.load(fh)
        except (OSError, ValueError):
            pass
        return cls(corr, info)


class Capture:
    """Collects N raw frames of one size."""

    def __init__(self, n: int):
        self.n = max(int(n), 1)
        self.frames = []

    def add(self, mm: np.ndarray) -> bool:
        if self.frames and self.frames[0].shape != mm.shape:
            self.frames = []          # size changed: start over
        self.frames.append(np.array(mm, dtype=np.uint16))
        return len(self.frames) >= self.n

    @property
    def progress(self):
        return len(self.frames), self.n
