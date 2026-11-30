"""Robust plane fitting (RANSAC + least-squares refinement), no ROS imports."""
from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class Plane:
    normal: np.ndarray      # unit normal (3,), oriented towards the sensor origin
    d: float                # plane: normal . p + d = 0  -> d = distance origin-plane (m)
    centroid: np.ndarray    # centroid of the inliers (3,)
    axes: np.ndarray        # (3, 3) rows: in-plane major axis, in-plane minor axis, normal
    extent: np.ndarray      # (2,) inlier extent along the two in-plane axes (m)
    inliers: np.ndarray     # bool mask over the input points
    rms: float              # RMS point-to-plane distance of the inliers (m)


def fit_lsq(pts: np.ndarray):
    """Least-squares plane through pts (N, 3) via SVD -> (normal, centroid, axes)."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    return vt[2], c, vt


def fit_plane(pts: np.ndarray, threshold: float = 0.02, iterations: int = 200,
              min_inliers: int = 10, rng: Optional[np.random.Generator] = None) -> Optional[Plane]:
    """RANSAC plane fit on finite points (N, 3). Returns None if no plane is supported."""
    pts = np.asarray(pts, dtype=np.float64)
    n = pts.shape[0]
    if n < max(3, min_inliers):
        return None
    rng = rng or np.random.default_rng()

    best_mask, best_count = None, 0
    for _ in range(iterations):
        a, b, c = pts[rng.choice(n, 3, replace=False)]
        nrm = np.cross(b - a, c - a)
        ln = np.linalg.norm(nrm)
        if ln < 1e-9:
            continue
        nrm /= ln
        mask = np.abs((pts - a) @ nrm) < threshold
        cnt = int(mask.sum())
        if cnt > best_count:
            best_mask, best_count = mask, cnt
            if cnt == n:
                break
    if best_mask is None or best_count < min_inliers:
        return None

    # refine: least squares on inliers, re-select inliers once, refine again
    for _ in range(2):
        nrm, cen, vt = fit_lsq(pts[best_mask])
        mask = np.abs((pts - cen) @ nrm) < threshold
        if mask.sum() < min_inliers:
            break
        best_mask = mask
    nrm, cen, vt = fit_lsq(pts[best_mask])

    if nrm @ cen > 0:           # normal points back to the sensor
        nrm = -nrm
    major = vt[0]
    minor = np.cross(nrm, major)  # right-handed (major, minor, normal)
    axes = np.stack([major, minor, nrm])
    local = (pts[best_mask] - cen) @ axes[:2].T
    extent = local.max(axis=0) - local.min(axis=0)
    dist = (pts[best_mask] - cen) @ nrm
    return Plane(normal=nrm, d=float(-nrm @ cen), centroid=cen, axes=axes, extent=extent,
                 inliers=best_mask, rms=float(np.sqrt(np.mean(dist ** 2))))


def rot_to_quat(r: np.ndarray):
    """Rotation matrix (columns = new axes) -> quaternion (x, y, z, w)."""
    m = r
    t = np.trace(m)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x = (m[2, 1] - m[1, 2]) / s, 0.25 * s
        y, z = (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s
        y, z = 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s
        y, z = (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return float(x), float(y), float(z), float(w)
