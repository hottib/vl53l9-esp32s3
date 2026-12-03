"""Per-zone confidence 0..1 for the VL53L9 depth plane (numpy, no ROS imports).

confidence = temporal * spatial * amplitude * flag, 0 for invalid zones (z <= 0)
  temporal   exp(-(sigma_t / temporal_sigma_mm)^2), sigma_t from a per-zone exponential moving
             mean / variance (weight temporal_alpha). A jump of more than jump_mm restarts the
             zone (mean = sample, variance = temporal_sigma_mm^2, i.e. factor e^-1).
  spatial    exp(-(|d - median of the valid 3x3 neighbourhood| / spatial_mm)^2);
             0.5 if fewer than 4 valid neighbours (without the zone itself)
  amplitude  clip(amp / amp_ref, 0, 1), only when an amplitude plane is given (the pipeline
             passes signal_rate * exposure_ms when rate normalization is active)
  threshold_scaler (ST conf-threshold-scaler): > 1 tightens, temporal_sigma_mm and spatial_mm
             are divided by it and amp_ref is multiplied by it
  flag       long_flag_factor for zones with bit 15 set (measured in STEP4/5, TN1641), else 1
Inputs are in any consistent zone order (the node uses sensor order, after calibration + TNR).
"""
import warnings
from dataclasses import dataclass, fields

import numpy as np


@dataclass
class ConfidenceParams:
    temporal_sigma_mm: float = 5.0
    temporal_alpha: float = 0.2
    jump_mm: float = 50.0
    spatial_mm: float = 15.0
    amp_ref: float = 500.0
    long_flag_factor: float = 1.0
    threshold_scaler: float = 1.0   # > 1 tightens (sigmas / scaler, amp_ref * scaler), like ST

    @classmethod
    def names(cls):
        return [f.name for f in fields(cls)]


def _neighbours(z: np.ndarray) -> np.ndarray:
    """(8, H, W) values of the 8 neighbours, NaN outside / invalid."""
    p = np.pad(np.where(z > 0, z, np.nan), 1, constant_values=np.nan)
    h, w = z.shape
    return np.stack([p[i:i + h, j:j + w] for i in range(3) for j in range(3)
                     if (i, j) != (1, 1)])


def spatial_factor(z: np.ndarray, spatial_mm: float) -> np.ndarray:
    z = np.asarray(z, dtype=np.float64)
    nb = _neighbours(z)
    n_valid = np.isfinite(nb).sum(axis=0)
    both = np.concatenate([nb, np.where(z > 0, z, np.nan)[None]])
    with np.errstate(all='ignore'), warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)   # all-NaN neighbourhoods
        med = np.nanmedian(both, axis=0)
        f = np.exp(-((z - med) / max(spatial_mm, 1e-6)) ** 2)
    f = np.where(n_valid < 4, 0.5, f)
    return np.where(z > 0, np.nan_to_num(f), 0.0)


def colormap(conf: np.ndarray) -> np.ndarray:
    """confidence -> packed 0x00RRGGBB uint32: red 0, yellow 0.5, green 1."""
    c = np.clip(np.nan_to_num(conf), 0.0, 1.0)
    r = np.clip(2.0 - 2.0 * c, 0.0, 1.0)
    g = np.clip(2.0 * c, 0.0, 1.0)
    return ((np.round(r * 255).astype(np.uint32) << 16)
            | (np.round(g * 255).astype(np.uint32) << 8))


def range_colormap(rng: np.ndarray) -> np.ndarray:
    """Rainbow by range (blue near, red far) over the valid range span, packed uint32."""
    v = np.isfinite(rng)
    out = np.full(rng.shape, 0x808080, dtype=np.uint32)
    if not v.any():
        return out
    lo, hi = float(np.min(rng[v])), float(np.max(rng[v]))
    t = np.clip(np.nan_to_num((rng - lo) / max(hi - lo, 1e-6)), 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4 * t - 3), 0, 1)
    g = np.clip(1.5 - np.abs(4 * t - 2), 0, 1)
    b = np.clip(1.5 - np.abs(4 * t - 1), 0, 1)
    rgb = ((np.round(r * 255).astype(np.uint32) << 16)
           | (np.round(g * 255).astype(np.uint32) << 8) | np.round(b * 255).astype(np.uint32))
    return np.where(v, rgb, out)


class Confidence:

    def __init__(self, params: ConfidenceParams = None):
        self.p = params or ConfidenceParams()
        self.shape = None
        self.mean_conf = 0.0

    def reset(self, shape=None):
        self.shape = shape or self.shape
        if self.shape is None:
            return
        self.mean = np.zeros(self.shape)
        self.var = np.zeros(self.shape)
        self.init = np.zeros(self.shape, dtype=bool)

    def update(self, z, long_flag=None, amp=None) -> np.ndarray:
        z = np.asarray(z, dtype=np.float64)
        if self.shape != z.shape:
            self.reset(z.shape)
        p = self.p
        valid = z > 0
        sc = max(p.threshold_scaler, 1e-6)
        s0 = max(p.temporal_sigma_mm / sc, 1e-6)
        a = min(max(p.temporal_alpha, 1e-6), 1.0)

        # ---- temporal (EMA mean / variance)
        diff = z - self.mean
        restart = valid & (~self.init | (np.abs(diff) > p.jump_mm))
        upd = valid & ~restart
        self.mean = np.where(upd, self.mean + a * diff, self.mean)
        self.var = np.where(upd, (1 - a) * (self.var + a * diff * diff), self.var)
        self.mean = np.where(restart, z, self.mean)
        self.var = np.where(restart, s0 * s0, self.var)
        self.init |= valid
        conf = np.exp(-self.var / (s0 * s0))

        # ---- spatial, amplitude, flag
        conf = conf * spatial_factor(z, p.spatial_mm / sc)
        if amp is not None:
            amp = np.asarray(amp, dtype=np.float64)
            if amp.shape == z.shape:
                conf = conf * np.clip(amp / max(p.amp_ref * sc, 1e-6), 0.0, 1.0)
        if long_flag is not None:
            conf = np.where(np.asarray(long_flag, dtype=bool), conf * p.long_flag_factor, conf)
        conf = np.where(valid, conf, 0.0).astype(np.float32)
        self.mean_conf = float(conf[valid].mean()) if valid.any() else 0.0
        return conf
