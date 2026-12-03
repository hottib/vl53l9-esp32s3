import json

import numpy as np
import pytest

from vl53l9_ros.calibration import CALIB_BASE, CALIB_SIZE, LENS_CAL_ADDR, RESIDUAL_OFFSET_ADDR
from vl53l9_ros.pipeline import FrameState, build_pipeline, lens_rays
from vl53l9_ros.pipeline.reflectance import incidence_cos
from vl53l9_ros.pipeline.rate import reference_from_capture, upsample_bilinear
from vl53l9_ros.protocol import Frame, project, to_image_order, zone_rays

H, W = 42, 54


def _pipe(tmp_path, **values):
    v = {'calib.file': str(tmp_path / 'otp.bin'), 'calib.flatfield_file': str(tmp_path / 'ff.npy'),
         'rate.ref_file': str(tmp_path / 'ref.npy'), 'refl.cal_file': str(tmp_path / 'refl.json')}
    v.update(values)
    logs = []
    p = build_pipeline(log=lambda lvl, m: logs.append(m), values=v)
    p.logs = logs
    return p


def _frame(mm, k=0, flag=None):
    mm = np.asarray(mm, dtype=np.uint16)
    return Frame(k, mm.shape[1], mm.shape[0], 30, mm,
                 np.zeros(mm.shape, bool) if flag is None else flag)


def _state(mm, amp=None, k=0):
    return FrameState.from_frame(_frame(mm, k), amp)


def _plane_mm(dist=2000.0):
    """Radial mm (sensor order) of a wall facing the sensor at distance dist."""
    rays = to_image_order(lens_rays(W, H, 55, 42), True, False)
    return np.round(dist / rays[..., 2]).astype(np.uint16), rays


def _otp_bytes():
    d = bytearray(CALIB_SIZE)
    i = RESIDUAL_OFFSET_ADDR - CALIB_BASE
    d[i] = (-2) & 0xFF                     # S7.1: -1.0 SPAD in x
    yy, xx = np.indices((5, 7))
    m = 170 - 10 * np.abs(yy - 2) - 10 * np.abs(xx - 3)       # peak in the centre
    d[LENS_CAL_ADDR - CALIB_BASE:LENS_CAL_ADDR - CALIB_BASE + 35] = m.T.astype(np.uint8).tobytes()
    return bytes(d)


def test_block_order_and_status(tmp_path):
    p = _pipe(tmp_path)
    assert p.order == ['calib', 'tnr', 'r2p', 'rate', 'conf', 'refl']
    st = p.status()
    assert st['order'] == ['calibration', 'tnr', 'r2p', 'rate', 'confidence', 'reflectance']
    assert all('enable' in st[k] and 'ms' in st[k] for k in st['order'])
    assert [b.enabled for b in p.blocks] == [False, False, True, False, False, False]


def test_default_pipeline_equals_old_projection(tmp_path):
    p = _pipe(tmp_path)
    mm = np.random.default_rng(0).integers(0, 9000, (H, W)).astype(np.uint16)
    s = p.run(FrameState.from_frame(_frame(mm), min_range_mm=50, max_range_mm=8000))
    old_xyz, _ = project(to_image_order(mm, True, False), zone_rays(W, H, 55, 42, True), 0.05, 8.0)
    new_xyz = to_image_order(s.xyz, True, False) * 1e-3
    assert np.allclose(new_xyz, old_xyz, equal_nan=True, atol=1e-6)
    assert np.array_equal(np.isfinite(new_xyz[..., 0]), to_image_order(s.valid, True, False))


def test_r2p_bypass_perpendicular_and_lens(tmp_path):
    p = _pipe(tmp_path)
    mm, rays = _plane_mm(2000)
    s = p.run(_state(mm))
    assert np.nanmax(np.abs(s.z - 2000)) < 1.0                       # flat wall: constant z
    p['r2p'].set_param('enable', False)
    s = p.run(_state(mm))
    assert np.allclose(s.z, mm, equal_nan=True)                      # bypass: radial = z
    p['r2p'].set_param('enable', True)
    p['r2p'].set_param('max_distance_m', 1.5)
    assert not p.run(_state(mm)).valid.any()
    p['r2p'].set_param('max_distance_m', 8.8)
    r0 = lens_rays(W, H, 55, 42)
    r1 = lens_rays(W, H, 55, 42, k1=0.2)
    assert np.allclose(r0[21, 27], r1[21, 27], atol=1e-3) and not np.allclose(r0[0, 0], r1[0, 0])
    r2 = lens_rays(W, H, 55, 42, cx=1.0)
    assert np.allclose(r2[:, 1:], r0[:, :-1], atol=1e-6)            # centre shift = 1 zone


def test_r2p_otp_center(tmp_path):
    p = _pipe(tmp_path, **{'r2p.use_otp_center': True})
    p['calib'].set_otp(_otp_bytes(), 'test')
    s = FrameState.from_frame(_frame(np.full((H, W), 1000)))
    assert p['r2p'].center(s) == (-0.5, 0.0)                         # -1 SPAD / 2 SPAD per zone


def test_rate_normalization(tmp_path):
    p = _pipe(tmp_path, **{'rate.enable': True, 'rate.exposure_ms': 4.0})
    mm, _ = _plane_mm(2000)
    amp = np.full((H, W), 400.0)
    s = p.run(_state(mm, amp))
    assert s.signal_rate is None and 'OTP' in p['rate'].stats['reason']
    s = p.run(_state(mm, None))
    assert s.signal_rate is None and p['rate'].stats['active'] is False
    p['calib'].set_otp(_otp_bytes(), 'test')
    s = p.run(_state(mm, amp))
    ref = p['rate'].ref_map(H, W)[0]
    assert abs(ref.mean() - 1) < 0.05 and ref[21, 27] > ref[0, 0]
    assert np.allclose(s.signal_rate, 400 / (4 * ref), rtol=1e-4)
    # own capture: vignetted amplitude -> reference; rate becomes flat
    vign = 300 + 200 * upsample_bilinear(np.array([[0, 1, 0], [1, 2, 1], [0, 1, 0]], float), H, W)
    d = mm.astype(float)
    vign = vign * (d.mean() / d) ** 2                                 # physical 1/d^2 fall-off
    p['rate'].set_param('source', 'capture')
    p['rate'].set_param('ref_frames', 3)
    p['rate'].set_param('capture_reference', True)
    for k in range(3):
        p.run(_state(mm, vign, k))
    assert ('rate.capture_reference', False) in p.pending
    assert (tmp_path / 'ref.npy').exists() and json.load(open(tmp_path / 'ref.json'))['frames'] == 3
    s = p.run(_state(mm, vign))
    v = (s.signal_rate * d * d)[s.valid]
    assert v.std() / v.mean() < 0.01                                   # vignetting removed


def test_reference_from_capture_removes_distance():
    d = np.where(np.indices((H, W))[1] < W // 2, 1000.0, 2000.0)
    amp = 1e6 / d ** 2
    ref, info = reference_from_capture([amp] * 3, [d] * 3)
    assert np.allclose(ref, 1.0, atol=1e-6) and info['frames'] == 3


def test_confidence_uses_rate_and_scaler(tmp_path):
    p = _pipe(tmp_path, **{'conf.enable': True, 'conf.temporal_sigma_mm': 1000.0,
                           'conf.spatial_mm': 1000.0, 'conf.amp_ref': 400.0})
    mm, _ = _plane_mm(2000)
    amp = np.full((H, W), 200.0)
    for k in range(3):
        s = p.run(_state(mm, amp, k))
    assert p['conf'].stats['signal'] == 'amplitude'
    c1 = np.median(s.confidence[s.valid])
    p['conf'].set_param('threshold_scaler', 2.0)                      # tighter -> lower
    s = p.run(_state(mm, amp, 9))
    assert np.median(s.confidence[s.valid]) < c1
    p['conf'].set_param('threshold_scaler', 1.0)
    p['conf'].set_param('min_confidence', 0.99)
    s = p.run(_state(mm, amp, 10))
    assert not s.valid.any() and p['conf'].stats['frac_below_min'] == 1.0
    p['conf'].set_param('min_confidence', 0.0)
    p['calib'].set_otp(_otp_bytes(), 'test')
    p['rate'].set_param('enable', True)
    p.run(_state(mm, amp, 11))
    assert p['conf'].stats['signal'] == 'rate'
    p['conf'].set_param('enable', False)
    s = p.run(_state(mm, amp, 12))
    assert np.all(s.confidence[s.valid] == 1.0)


def test_incidence_cos_on_tilted_plane():
    rays = lens_rays(W, H, 55, 42)
    n = np.array([np.sin(0.5), 0, -np.cos(0.5)])
    t = (np.array([0, 0, 2000.0]) @ n) / (rays @ n)
    xyz = rays * t[..., None]
    c = incidence_cos(xyz, rays, 0.01)
    expect = np.abs(rays @ n)
    assert np.allclose(c[2:-2, 2:-2], expect[2:-2, 2:-2], atol=1e-3)


def test_reflectance_calibration_and_flags(tmp_path):
    p = _pipe(tmp_path, **{'rate.enable': True, 'refl.enable': True, 'refl.cal_frames': 2,
                           'refl.ref_reflectance': 0.5})
    p['calib'].set_otp(_otp_bytes(), 'test')
    def lambertian(dist, scale=1.0):
        # uniform Lambertian wall: amplitude ~ ref * cos(incidence) / d^2
        mm, rays = _plane_mm(dist)
        d = mm / 1000.0
        return mm, scale * 400 * p['rate'].ref_map(H, W)[0] * rays[..., 2] / (d * d)
    mm, amp = lambertian(2000)
    s = p.run(_state(mm, None))
    assert s.reflectance is None and p['refl'].stats['active'] is False
    s = p.run(_state(mm, amp))
    assert p['refl'].stats['calibrated'] is False
    p['refl'].set_param('capture_calibration', True)
    for k in range(2):
        p.run(_state(mm, amp, k))
    assert p['refl'].k is not None and (tmp_path / 'refl.json').exists()
    s = p.run(_state(mm, amp))
    assert abs(np.median(s.reflectance[s.valid]) - 0.5) < 0.01
    # half the signal -> half the reflectance; min limit flags and drops it
    p['refl'].set_param('min_reflectance', 0.3)
    s = p.run(_state(mm, amp / 2))
    assert np.all(s.refl_flags[s.reflectance < 0.3] == -1) and not s.valid.any()
    # same target twice as far: d^2 compensates the 1/d^2 amplitude
    p['refl'].set_param('min_reflectance', 0.0)
    mm2, amp2 = lambertian(4000)
    s = p.run(_state(mm2, amp2))
    assert abs(np.median(s.reflectance[s.valid]) - 0.5) < 0.02


def test_calibration_block_flatfield_and_triggers(tmp_path):
    p = _pipe(tmp_path, **{'calib.flatfield_frames': 3, 'calib.enable': True})
    mm, _ = _plane_mm(2000)
    bump = mm.astype(np.int32)
    bump[10:20, 10:20] += 30
    bump = bump.astype(np.uint16)
    p['calib'].set_param('capture_flatfield', True)
    for k in range(3):
        p.run(_state(bump, None, k))
    assert ('calib.capture_flatfield', False) in p.pending
    s = p.run(_state(bump))
    assert np.nanmax(np.abs(s.z - 2000)) < 3                           # bump removed
    p['tnr'].set_param('reset_memory', True)
    assert ('tnr.reset_memory', False) in p.pending


@pytest.mark.parametrize('name', ['calib', 'tnr', 'r2p', 'rate', 'conf', 'refl'])
def test_every_block_validates_choices(tmp_path, name):
    p = _pipe(tmp_path)
    b = p[name]
    assert b.validate('enable', True) is None
    assert b.validate('no_such_param', 1)
    for k, (_, _, rng) in b.PARAMS.items():
        if rng and rng[0] == 'choice':
            assert b.validate(k, 'bogus') and b.validate(k, rng[1][0]) is None
