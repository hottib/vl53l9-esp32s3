import numpy as np
import pytest

from vl53l9_ros.calibration import (CALIB_BASE, CALIB_SIZE, GLOBAL_ADDR, PARTS, ZONE_COLS,
                                    ZONE_ROWS, OtpCalibration, block_mean, load_calib_file,
                                    pack_s6, save_calib_file, unpack_s6)


def _smooth_map():
    r, c = np.indices((ZONE_ROWS, ZONE_COLS))
    m = np.round(12 * np.sin(r / 9.0) + 8 * np.cos(c / 11.0)).astype(np.int16)
    return np.clip(m, -32, 31)


def _otp(zone_map, glob, packing):
    buf = bytearray(np.random.default_rng(1).integers(0, 256, CALIB_SIZE, dtype=np.uint8))
    i = GLOBAL_ADDR - CALIB_BASE
    buf[i:i + 2] = int(glob).to_bytes(2, 'little', signed=True)
    vals = zone_map.ravel()
    k = 0
    for a, b in PARTS:
        nbytes = b - a + 1
        nv = nbytes * 8 // 6
        buf[a - CALIB_BASE:b - CALIB_BASE + 1] = pack_s6(vals[k:k + nv], packing)
        k += nv
    assert k == ZONE_ROWS * ZONE_COLS
    return bytes(buf)


@pytest.mark.parametrize('packing', ['lsb', 'msb'])
def test_s6_roundtrip(packing):
    v = np.arange(-32, 32, dtype=np.int16).repeat(2)   # 128 values, 96 bytes
    assert np.array_equal(unpack_s6(np.frombuffer(pack_s6(v, packing), np.uint8), packing), v)


@pytest.mark.parametrize('packing', ['lsb', 'msb'])
def test_decode_and_auto_packing(packing):
    m = _smooth_map()
    cal = OtpCalibration(_otp(m, -17, packing), packing='auto')
    assert cal.global_mm == -17
    assert cal.packing == packing
    assert np.array_equal(cal.zone_map, m)
    s = cal.summary()
    assert s['global_mm'] == -17 and s['zone_min_mm'] == int(m.min())
    assert s['packing'] == packing
    other = 'msb' if packing == 'lsb' else 'lsb'
    assert cal.rough[packing] < cal.rough[other]
    cal.set_packing(other)
    assert cal.packing == other and not np.array_equal(cal.zone_map, m)


def test_apply_sign_and_flags():
    m = np.zeros((ZONE_ROWS, ZONE_COLS), np.int16)
    m[0, 0] = 5
    cal = OtpCalibration(_otp(m, 10, 'lsb'), packing='lsb')
    z = np.full((ZONE_ROWS, ZONE_COLS), 1000, np.uint16)
    z[1, 1] = 0
    out = cal.apply(z, sign=-1)
    assert out[0, 0] == 1000 - 15 and out[0, 1] == 990 and out[1, 1] == 0
    out = cal.apply(z, sign=+1, use_zone=False)
    assert out[0, 0] == 1010
    out = cal.apply(z, sign=-1, use_global=False)
    assert out[0, 0] == 995 and out[0, 1] == 1000
    # a correction below zero makes the zone invalid, not negative
    assert cal.apply(np.full((ZONE_ROWS, ZONE_COLS), 5, np.uint16))[0, 1] == 0


def test_binning_block_mean_and_global_only():
    m = _smooth_map()
    cal = OtpCalibration(_otp(m, 3, 'msb'), packing='msb')
    z = np.full((14, 18), 500, np.uint16)                  # binning 6
    out = cal.apply(z)
    assert np.allclose(out, 500 - 3 - block_mean(m, 14, 18))
    assert cal.warning == ''
    out = cal.apply(np.full((10, 12), 500, np.uint16))   # binning 8: 54 % 12 != 0
    assert np.all(out == 497) and cal.warning


def test_file_roundtrip(tmp_path):
    data = _otp(_smooth_map(), 1, 'lsb')
    p = str(tmp_path / 'sub' / 'otp.bin')
    save_calib_file(p, data)
    assert load_calib_file(p) == data
    assert load_calib_file(str(tmp_path / 'missing.bin')) is None
