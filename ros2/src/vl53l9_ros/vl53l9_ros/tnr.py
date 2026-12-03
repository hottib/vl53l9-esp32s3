"""Temporal noise reduction (ST TN1641 "TNR" block), host side, numpy, no ROS imports.

ST's library is closed; this is our own per-pixel implementation of the described idea.
Each pixel keeps two candidates (depth d, amplitude a, long-range flag, counter n, score s).
A new sample either matches a candidate (running mean, counter + 1) or replaces one.
Flicker correction keeps the output on one candidate until the other one's score clearly
wins; motion detection resets pixels whose neighbourhood jumped at the same time.

Per frame:
  sigma0 = max(noise_floor_mm, noise_rel * z)
  candidate c matches if n_c > 0 and |z - d_c| <= std_factor_dist * sigma0 * sqrt(1 + 1/n_c)
      (and same long flag if require_same_flag, and |amp - a_c| <= std_factor_amp *
      sqrt(max(a_c, 1)) when amplitude is given); best = smallest normalised distance
  match:    n = min(n+1, max_counter), d += (z-d)/n, a += (amp-a)/n,
            s_match = min(s+1, max_counter), s_other = max(s-1, 0)
  no match: empty slot, else the lower-score slot (tie: the one not shown) <- (z, n=1, s=1)
  motion:   no match while the shown candidate had n >= motion_min_counter = motion
            candidate; >= motion_min_neighbors of the 3x3 (incl. itself) are candidates ->
            clear the pixel, slot 0 = new sample
  output:   flicker on: keep the shown candidate unless the other's score is higher by more
            than flicker_hysteresis (or the shown one is empty); flicker off: the candidate
            updated / created this frame. z = 0 (invalid): state unchanged, output 0.
"""
from dataclasses import dataclass, fields

import numpy as np


@dataclass
class TnrParams:
    tnr_enable: bool = False
    flicker_enable: bool = True
    max_counter: int = 16
    std_factor_dist: float = 3.0
    std_factor_amp: float = 3.0
    noise_floor_mm: float = 2.0
    noise_rel: float = 0.001
    require_same_flag: bool = True
    flicker_hysteresis: int = 2
    motion_min_counter: int = 4
    motion_min_neighbors: int = 5

    @classmethod
    def names(cls):
        return [f.name for f in fields(cls)]


def _count3x3(mask: np.ndarray) -> np.ndarray:
    p = np.pad(mask.astype(np.int16), 1)
    h, w = mask.shape
    return sum(p[i:i + h, j:j + w] for i in range(3) for j in range(3))


class Tnr:

    def __init__(self, params: TnrParams = None):
        self.p = params or TnrParams()
        self.shape = None
        self.stats = {'mean_counter': 0.0, 'frac_at_max': 0.0, 'motion_resets': 0,
                      'valid': 0, 'resets_total': 0}
        self.resets_total = 0

    def reset_memory(self, shape=None):
        shape = shape or self.shape
        self.shape = shape
        if shape is None:
            return
        self.d = np.zeros((2,) + shape, dtype=np.float64)
        self.a = np.full((2,) + shape, np.nan, dtype=np.float64)
        self.flag = np.zeros((2,) + shape, dtype=bool)
        self.n = np.zeros((2,) + shape, dtype=np.int32)
        self.s = np.zeros((2,) + shape, dtype=np.int32)
        self.out = np.zeros(shape, dtype=np.int64)
        self.resets_total += 1

    def process(self, z, long_flag=None, amp=None):
        """z (mm, 0 = invalid), long_flag (bool) and amp (or None), all (H, W).

        Returns (z_out float32 with 0 = invalid, flag_out bool).
        """
        z = np.asarray(z, dtype=np.float64)
        flag = (np.zeros(z.shape, dtype=bool) if long_flag is None
                else np.asarray(long_flag, dtype=bool))
        p = self.p
        if not p.tnr_enable:
            self.stats = {'mean_counter': 0.0, 'frac_at_max': 0.0, 'motion_resets': 0,
                          'valid': int((z > 0).sum()), 'resets_total': self.resets_total}
            return z.astype(np.float32), flag
        if self.shape != z.shape:
            self.reset_memory(z.shape)
        if amp is not None:
            amp = np.asarray(amp, dtype=np.float64)
            if amp.shape != z.shape:
                amp = None
        maxc = max(int(p.max_counter), 1)
        d, a, fl, n, s = self.d, self.a, self.flag, self.n, self.s
        valid = z > 0
        rows, cols = np.indices(z.shape)

        # ---- matching
        sigma0 = np.maximum(p.noise_floor_mm, p.noise_rel * z)
        thr = p.std_factor_dist * sigma0[None] * np.sqrt(1.0 + 1.0 / np.maximum(n, 1))
        diff = np.abs(z[None] - d)
        match = (n > 0) & (diff <= thr) & valid[None]
        if p.require_same_flag:
            match &= fl == flag[None]
        if amp is not None:
            amp_ok = np.abs(amp[None] - a) <= p.std_factor_amp * np.sqrt(np.maximum(a, 1.0))
            match &= amp_ok | np.isnan(a)
        norm = np.where(match, diff / np.maximum(thr, 1e-9), np.inf)
        best = np.argmin(norm, axis=0)
        matched = match.any(axis=0)

        # motion candidates (state before the update)
        shown_n = n[self.out, rows, cols]
        motion_cand = valid & ~matched & (shown_n >= p.motion_min_counter)

        # ---- update matched
        mi = np.nonzero(matched)
        bi = best[mi]
        oi = 1 - bi
        nn = np.minimum(n[bi, *mi] + 1, maxc)
        n[bi, *mi] = nn
        d[bi, *mi] += (z[mi] - d[bi, *mi]) / nn
        fl[bi, *mi] = flag[mi]
        if amp is not None:
            old = a[bi, *mi]
            a[bi, *mi] = np.where(np.isnan(old), amp[mi], old + (amp[mi] - old) / nn)
        s[bi, *mi] = np.minimum(s[bi, *mi] + 1, maxc)
        s[oi, *mi] = np.maximum(s[oi, *mi] - 1, 0)

        # ---- replace / create for unmatched valid samples
        new = valid & ~matched
        ui = np.nonzero(new)
        n0, n1 = n[0][ui], n[1][ui]
        s0, s1 = s[0][ui], s[1][ui]
        shown = self.out[ui]
        slot = np.where(n0 == 0, 0,
               np.where(n1 == 0, 1,
               np.where(s0 < s1, 0,
               np.where(s1 < s0, 1, 1 - shown))))
        self._set(slot, ui, z, flag, amp)

        # ---- motion reset
        reset = motion_cand & (_count3x3(motion_cand) >= p.motion_min_neighbors)
        ri = np.nonzero(reset)
        if ri[0].size:
            for arr, v in ((d, 0.0), (a, np.nan), (fl, False), (n, 0), (s, 0)):
                arr[:, ri[0], ri[1]] = v
            self._set(np.zeros(ri[0].size, dtype=np.int64), ri, z, flag, amp)
            self.out[ri] = 0

        # ---- output candidate
        cur = np.where(matched, best, 0)
        cur[ui] = slot
        if ri[0].size:
            cur[ri] = 0
        if p.flicker_enable:
            o = self.out
            so, sx = s[o, rows, cols], s[1 - o, rows, cols]
            switch = (sx - so > p.flicker_hysteresis) & (n[1 - o, rows, cols] > 0)
            o = np.where(switch, 1 - o, o)
            o = np.where(n[o, rows, cols] == 0, cur, o)   # shown slot empty -> the new one
            o = np.where(reset, 0, o)
            self.out = np.where(valid, o, self.out)
        else:
            self.out = np.where(valid, cur, self.out)

        o = self.out
        z_out = np.where(valid, d[o, rows, cols], 0.0).astype(np.float32)
        f_out = np.where(valid, fl[o, rows, cols], flag)

        nv = int(valid.sum())
        no = n[o, rows, cols][valid]
        self.stats = {
            'mean_counter': round(float(no.mean()), 2) if nv else 0.0,
            'frac_at_max': round(float((no >= maxc).mean()), 4) if nv else 0.0,
            'motion_resets': int(ri[0].size),
            'valid': nv,
            'resets_total': self.resets_total,
        }
        return z_out, f_out

    def _set(self, slot, idx, z, flag, amp):
        self.d[slot, *idx] = z[idx]
        self.a[slot, *idx] = np.nan if amp is None else amp[idx]
        self.flag[slot, *idx] = flag[idx]
        self.n[slot, *idx] = 1
        self.s[slot, *idx] = 1
