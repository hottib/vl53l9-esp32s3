import numpy as np

from vl53l9_ros.flatfield import Capture, FlatField, compute_flatfield
from vl53l9_ros.protocol import to_image_order, zone_rays

H, W = 42, 54


def _rays():
    return to_image_order(zone_rays(W, H, 55.0, 42.0, True), True, False)


def _plane_ranges(rays, dist=2300.0, tilt=0.2):
    n = np.array([np.sin(tilt), 0.0, -np.cos(tilt)])
    c = np.array([0.0, 0.0, dist])
    return (c @ n) / (rays @ n)


def _fit_rms(rays, r):
    P = rays * r[..., None]
    Q = P[np.isfinite(r)]
    c = Q.mean(0)
    n = np.linalg.svd(Q - c)[2][2]
    return float(np.sqrt(np.mean(((Q - c) @ n) ** 2)))


def test_capture_removes_systematic_error():
    rays = _rays()
    truth = _plane_ranges(rays)
    rng = np.random.default_rng(0)
    rr, cc = np.indices((H, W))
    bias = 15 * ((cc - W / 2) / W) ** 2 * 4 + rng.normal(0, 3, (H, W))   # bowl + zone offsets
    frames = [np.round(truth + bias + rng.normal(0, 7, (H, W))).astype(np.uint16)
              for _ in range(30)]
    corr, info = compute_flatfield(np.array(frames), rays)
    assert info['valid_zones'] == H * W and info['rms_after_mm'] < info['rms_before_mm']
    ff = FlatField(corr, info)
    test = np.median([truth + bias + rng.normal(0, 7, (H, W)) for _ in range(30)], axis=0)
    assert _fit_rms(rays, ff.apply(test)) < 0.5 * _fit_rms(rays, test)


def test_apply_invalid_shape_and_file(tmp_path):
    corr = np.full((H, W), 5.0, np.float32)
    corr[0, 0] = np.nan
    ff = FlatField(corr, {'frames': 3})
    z = np.full((H, W), 1000, np.uint16)
    z[1, 1] = 0
    out = ff.apply(z)
    assert out[0, 0] == 1000 and out[0, 1] == 1005 and out[1, 1] == 0
    assert np.all(ff.apply(np.ones((10, 12))) == 1) and ff.warning
    p = str(tmp_path / 'x' / 'ff.npy')
    ff.save(p)
    ff2 = FlatField.load(p)
    assert np.array_equal(np.isnan(ff2.corr), np.isnan(corr)) and ff2.info == {'frames': 3}
    assert FlatField.load(str(tmp_path / 'none.npy')) is None


def test_capture_counter_restarts_on_size_change():
    c = Capture(3)
    assert not c.add(np.ones((2, 2)))
    assert not c.add(np.ones((3, 3)))
    assert c.progress == (1, 3)
    assert not c.add(np.ones((3, 3))) and c.add(np.ones((3, 3)))
