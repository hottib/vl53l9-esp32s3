"""Radial to perpendicular block (TN1641 sec. 6), our lens model.

ST uses the calibrated optical centre, effective focal length, crop, binning and a distortion
model that is not documented (only the optical-centre residual is in the OTP). Our model:

  angular grid (as before):  u = tan(((col + 0.5 - W/2 - cx) / W) * fov_h)
                             v = tan(((row + 0.5 - H/2 - cy) / H) * fov_v)    (image order)
  radial distortion (Brown):  f = 1 + k1 r^2 + k2 r^4,  r^2 = u^2 + v^2;  (u, v) *= f
  ray = (u, v, 1) / |(u, v, 1)|,   xyz = radial * ray,   z = radial * ray_z

cx, cy in zones (image order: + = right / down); with use_otp_center the OTP residual offset
(SPAD) / SPADs-per-zone is added. With k1 = k2 = cx = cy = 0 the rays are identical to the
old protocol.zone_rays().

Disabled (bypass, ST debug behaviour): the raw radial distance is kept as depth along the
optical axis: xyz = radial * (u, v, 1), z = radial.
Validity (both modes): min_range_m <= radial <= max_range_m (node parameters); enabled also
z <= r2p.max_distance_m.
"""
import numpy as np

from vl53l9_ros.calibration import residual_offset
from vl53l9_ros.pipeline.base import Block, FrameState
from vl53l9_ros.protocol import to_image_order


def lens_rays(width, height, fov_h_deg, fov_v_deg, cx=0.0, cy=0.0, k1=0.0, k2=0.0,
              unit=True) -> np.ndarray:
    """(H, W, 3) rays in image order (row 0 = top), optical frame (x right, y down, z fwd)."""
    ax = (np.arange(width) + 0.5 - width / 2.0 - cx) / width
    ay = (np.arange(height) + 0.5 - height / 2.0 - cy) / height
    u = np.tan(ax * np.radians(fov_h_deg))
    v = np.tan(ay * np.radians(fov_v_deg))
    gu, gv = np.meshgrid(u, v)
    if k1 or k2:
        r2 = gu * gu + gv * gv
        f = 1.0 + k1 * r2 + k2 * r2 * r2
        gu, gv = gu * f, gv * f
    d = np.stack([gu, gv, np.ones_like(gu)], axis=-1)
    if unit:
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
    return d.astype(np.float32)


class R2PBlock(Block):
    NAME = 'r2p'
    TITLE = 'Radial to perpendicular'
    STATUS_KEY = 'r2p'
    PARAMS = {
        'enable': (True, 'radial -> perpendicular with the lens model (false = bypass: the '
                         'value is used as depth along the optical axis)', None),
        'fov_h_deg': (55.0, 'horizontal FOV (effective focal length)', ('float', 1, 179)),
        'fov_v_deg': (42.0, 'vertical FOV (effective focal length)', ('float', 1, 179)),
        'center_x_zones': (0.0, 'optical centre offset, image x (+ = right), zones',
                           ('float', -20, 20)),
        'center_y_zones': (0.0, 'optical centre offset, image y (+ = down), zones',
                           ('float', -20, 20)),
        'use_otp_center': (False, 'add the OTP residual offset (SPAD / SPADs per zone)', None),
        'k1': (0.0, 'radial distortion coefficient k1', ('float', -10, 10)),
        'k2': (0.0, 'radial distortion coefficient k2', ('float', -10, 10)),
        'max_distance_m': (8.8, 'perpendicular distances beyond are invalid',
                           ('float', 0.01, 100)),
    }

    def __init__(self, pipe=None, **values):
        super().__init__(pipe, **values)
        self._cache = {}

    def on_change(self, key, value):
        self._cache = {}

    def center(self, s: FrameState):
        cx, cy = self.p['center_x_zones'], self.p['center_y_zones']
        otp = None
        if self.p['use_otp_center'] and self.pipe is not None and 'calib' in self.pipe.by_name:
            otp = self.pipe['calib'].otp
        if otp is not None:
            # SPAD in sensor axes (assumption: x = sensor column, y = sensor row, row 0 at the
            # bottom). Image order flips rows when flip_v, so the sign of y changes there.
            ox, oy = residual_offset(otp.data)
            ox, oy = ox / s.binning, oy / s.binning
            cx += -ox if s.flip_h else ox
            cy += -oy if s.flip_v else oy
        return cx, cy

    def rays_for(self, s: FrameState, radial=True) -> np.ndarray:
        """Rays in SENSOR order for this frame (cached)."""
        cx, cy = self.center(s)
        p = self.p
        key = (s.width, s.height, p['fov_h_deg'], p['fov_v_deg'], cx, cy, p['k1'], p['k2'],
               radial, s.flip_v, s.flip_h)
        if key not in self._cache:
            img = lens_rays(s.width, s.height, p['fov_h_deg'], p['fov_v_deg'], cx, cy,
                            p['k1'], p['k2'], unit=radial)
            self._cache = {key: to_image_order(img, s.flip_v, s.flip_h)}
        return self._cache[key]

    def _project(self, s: FrameState, radial: bool):
        rays = self.rays_for(s, radial)
        r = s.radial
        valid = s.valid & (r > 0) & (r >= s.min_range_mm) & (r <= s.max_range_mm)
        xyz = rays * r[..., None]
        z = xyz[..., 2].copy()
        if radial:
            valid &= z <= self.p['max_distance_m'] * 1000.0
        xyz[~valid] = np.nan
        z[~valid] = np.nan
        s.rays = rays if radial else rays / np.linalg.norm(rays, axis=-1, keepdims=True)
        s.xyz, s.z, s.valid = xyz.astype(np.float32), z.astype(np.float32), valid
        n = int(valid.sum())
        self.stats = {'valid': n, 'mode': 'perpendicular' if radial else 'bypass (radial = z)',
                      'center_zones': [round(float(c), 3) for c in self.center(s)],
                      'z_median_mm': round(float(np.median(z[valid])), 1) if n else None}
        return s

    def process(self, s):
        return self._project(s, True)

    def bypass(self, s):
        return self._project(s, False)
