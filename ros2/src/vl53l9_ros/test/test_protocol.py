import numpy as np

from vl53l9_ros.protocol import (CALIB_DATA_SIZE, parse_amp_line, parse_calib_line, parse_line,
                                 project, to_image_order, zone_rays)


def _line(w, h, vals):
    return '#F,7,%d,%d,30,%s\n' % (w, h, ''.join('%04x' % v for v in vals))


def test_parse_roundtrip():
    vals = list(range(1, 13))
    f = parse_line('I (123) junk ' + _line(4, 3, vals))
    assert (f.frame, f.width, f.height, f.temp_c) == (7, 4, 3, 30)
    assert f.mm.shape == (3, 4) and f.mm[0, 0] == 1 and f.mm[2, 3] == 12


def test_parse_rejects_bad():
    assert parse_line('I (1) vl53l9: hello') is None
    assert parse_line('#F,1,4,3,30,00ff') is None


def test_center_ray_forward_and_corners():
    rays = zone_rays(54, 42, 55.0, 42.0)
    assert np.allclose(np.linalg.norm(rays, axis=-1), 1.0)
    # top-left zone points left (x<0) and up (y<0) in the optical frame
    assert rays[0, 0, 0] < 0 and rays[0, 0, 1] < 0
    assert rays[-1, -1, 0] > 0 and rays[-1, -1, 1] > 0
    # horizontal span of zone centres is just under the FOV
    span = np.degrees(np.arctan2(rays[21, -1, 0], rays[21, -1, 2]) * 2)
    assert 53.0 < span < 55.0


def test_project_invalid_is_nan():
    mm = np.array([[0, 1000], [9000, 500]], dtype=np.uint16)
    img = to_image_order(mm, True, False)
    xyz, r = project(img, zone_rays(2, 2, 55, 42), 0.05, 8.0)
    assert np.isnan(r[1, 0]) and np.isnan(r[0, 0])  # 0 mm and 9 m
    assert np.isclose(np.linalg.norm(xyz[0, 1]), 0.5)


def test_bit15_is_long_flag_not_distance():
    f = parse_line(_line(2, 1, [0x8000 | 1234, 567]))
    assert f.mm.tolist() == [[1234, 567]]
    assert f.long_flag.tolist() == [[True, False]]
    assert f.mm.dtype == np.uint16 and f.long_flag.dtype == bool


def test_parse_calib():
    data = bytes(range(256)) * 9 + bytes(CALIB_DATA_SIZE - 256 * 9)
    assert parse_calib_line('#C,' + data.hex() + '\r\n') == data
    assert parse_calib_line('#C,00ff') is None
    assert parse_calib_line('#C,zz') is None
    assert parse_line('#C,' + data.hex()) is None


def test_parse_amp():
    a = parse_amp_line('#A,9,2,2,0001000200030fff\n')
    assert (a.frame, a.width, a.height) == (9, 2, 2)
    assert a.amp.tolist() == [[1, 2], [3, 0xFFF]]
    assert parse_amp_line('#A,9,2,2,0001') is None
    assert parse_line('#A,9,2,2,0001000200030fff') is None
