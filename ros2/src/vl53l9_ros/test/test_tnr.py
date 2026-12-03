import numpy as np

from vl53l9_ros.tnr import Tnr, TnrParams

H, W = 42, 54


def _tnr(**kw):
    return Tnr(TnrParams(tnr_enable=True, **kw))


def test_bypass_is_identity():
    t = Tnr(TnrParams(tnr_enable=False))
    z = np.random.default_rng(0).integers(0, 3000, (H, W)).astype(np.float32)
    flag = z > 1500
    zo, fo = t.process(z, flag)
    assert np.array_equal(zo, z) and np.array_equal(fo, flag)


def test_static_noise_shrinks_like_sqrt_n():
    rng = np.random.default_rng(1)
    t = _tnr(max_counter=16)
    sigma = 2.0
    std = {}
    for k in range(1, 41):
        zo, _ = t.process(1000.0 + rng.normal(0, sigma, (H, W)))
        std[k] = float(np.std(zo - 1000.0))
    assert abs(std[1] - sigma) < 0.2
    for k in (4, 9, 16):
        assert abs(std[k] - sigma / np.sqrt(k)) < 0.25 * sigma / np.sqrt(k), (k, std[k])
    # capped counter: running average with weight 1/16, does not keep shrinking
    assert sigma / np.sqrt(16) * 0.6 < std[40] < sigma / np.sqrt(16) * 1.1
    assert t.stats['frac_at_max'] > 0.9 and t.stats['mean_counter'] > 15


def test_step_triggers_motion_reset_and_follows():
    rng = np.random.default_rng(2)
    t = _tnr()
    base = np.full((H, W), 1000.0)
    for _ in range(10):
        t.process(base + rng.normal(0, 2, (H, W)))
    step = base.copy()
    step[10:20, 10:30] += 100.0
    zo, _ = t.process(step + rng.normal(0, 2, (H, W)))
    assert t.stats['motion_resets'] >= (10 * 20 - 4)
    region = np.zeros((H, W), bool)
    region[10:20, 10:30] = True
    corners = np.zeros((H, W), bool)
    for r in (10, 19):
        for c in (10, 29):
            corners[r, c] = True
    inner = region & ~corners
    assert np.all(np.abs(zo[inner] - 1100.0) < 10)            # frame 1 after the step
    assert np.all(np.abs(zo[~region] - 1000.0) < 10)          # rest untouched
    zo, _ = t.process(step + rng.normal(0, 2, (H, W)))
    assert np.all(np.abs(zo[inner] - 1100.0) < 6)


def test_flicker_keeps_one_candidate():
    t = _tnr(flicker_enable=True)
    a, b = np.full((H, W), 1000.0), np.full((H, W), 1300.0)
    outs = [t.process(a if k % 2 == 0 else b)[0] for k in range(20)]
    assert all(np.all(o == 1000.0) for o in outs)
    t = _tnr(flicker_enable=False)
    outs = [t.process(a if k % 2 == 0 else b)[0] for k in range(6)]
    assert np.all(outs[4] == 1000.0) and np.all(outs[5] == 1300.0)


def test_invalid_input_and_flag_separation():
    t = _tnr()
    z = np.full((H, W), 800.0)
    t.process(z)
    t.process(z)
    z0 = z.copy()
    z0[0, 0] = 0
    zo, _ = t.process(z0)
    assert zo[0, 0] == 0 and t.n[t.out[0, 0], 0, 0] == 2
    # same depth but other long flag does not merge into the candidate
    flag = np.zeros((H, W), bool)
    flag[5, 5] = True
    t.process(z, flag)
    assert t.n[:, 5, 5].tolist().count(1) == 1


def test_amplitude_gate_and_reset():
    t = _tnr()
    z = np.full((4, 4), 500.0)
    amp = np.full((4, 4), 400.0)
    t.process(z, None, amp)
    t.process(z, None, amp)
    assert np.all(t.n.max(axis=0) == 2)
    t.process(z, None, amp * 3)                     # same depth, very different amplitude
    assert np.all(t.n.min(axis=0) == 1)
    t.reset_memory()
    assert np.all(t.n == 0)
    t.process(np.full((5, 5), 1.0))                  # size change resets automatically
    assert t.n.shape == (2, 5, 5)
