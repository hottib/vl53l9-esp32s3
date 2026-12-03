import numpy as np

from vl53l9_ros.confidence import (Confidence, ConfidenceParams, colormap, range_colormap,
                                   spatial_factor)

H, W = 42, 54


def _run(sigma, n=40, **kw):
    rng = np.random.default_rng(0)
    c = Confidence(ConfidenceParams(**kw))
    for _ in range(n):
        out = c.update(1000.0 + rng.normal(0, sigma, (H, W)))
    return c, out


def test_temporal_factor_follows_noise():
    _, quiet = _run(1.0, spatial_mm=1e6)
    _, noisy = _run(8.0, spatial_mm=1e6)
    assert np.median(quiet) > 0.9
    assert np.median(noisy) < 0.2
    # steady-state EMA variance ~ sigma^2 -> factor ~ exp(-(sigma/5)^2)
    _, mid = _run(5.0, n=200, spatial_mm=1e6, temporal_alpha=0.05)
    assert abs(np.median(mid) - np.exp(-1)) < 0.1


def test_jump_restarts_zone():
    c, _ = _run(0.5, spatial_mm=1e6)
    z = np.full((H, W), 1000.0)
    z[5, 5] = 1200.0
    out = c.update(z)
    assert abs(out[5, 5] - np.exp(-1)) < 1e-3          # restarted: variance = sigma_ref^2
    assert out[6, 6] > 0.9


def test_spatial_outlier_and_few_neighbours():
    z = np.full((H, W), 1000.0)
    z[10, 10] = 1030.0                                   # 2 x spatial_mm off the median
    f = spatial_factor(z, 15.0)
    assert abs(f[10, 10] - np.exp(-4)) < 1e-6 and f[10, 11] == 1.0
    z2 = np.zeros((H, W))
    z2[20, 20] = z2[20, 21] = z2[21, 20] = 1000.0       # only 2 valid neighbours
    f2 = spatial_factor(z2, 15.0)
    assert f2[20, 20] == 0.5 and f2[0, 0] == 0.0


def test_invalid_amplitude_and_flag():
    c = Confidence(ConfidenceParams(temporal_sigma_mm=1e6, spatial_mm=1e6, amp_ref=400,
                                    long_flag_factor=0.5))
    z = np.full((6, 6), 800.0)
    z[0, 0] = 0
    flag = np.zeros((6, 6), bool)
    flag[1, 1] = True
    amp = np.full((6, 6), 800.0)
    amp[2, 2] = 100.0
    out = c.update(z, flag, amp)
    assert out[0, 0] == 0
    ref = out[3, 3]                                      # first frame: temporal factor e^-1
    assert abs(ref - np.exp(-1)) < 1e-3
    assert abs(out[1, 1] / ref - 0.5) < 1e-3 and abs(out[2, 2] / ref - 0.25) < 1e-3
    assert 0 < c.mean_conf < 1
    c.update(np.full((5, 5), 800.0))                     # size change resets
    assert c.mean.shape == (5, 5)


def test_colormaps():
    rgb = colormap(np.array([0.0, 0.5, 1.0, np.nan]))
    assert rgb.tolist() == [0xFF0000, 0xFFFF00, 0x00FF00, 0xFF0000]
    r = range_colormap(np.array([1.0, 2.0, np.nan]))
    assert r[2] == 0x808080 and r[0] != r[1]
