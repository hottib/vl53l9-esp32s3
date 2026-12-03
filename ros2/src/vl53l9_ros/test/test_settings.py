import pytest
from rcl_interfaces.msg import ParameterType as T

from vl53l9_ros.stats_window import parse_value, pipeline_text


def test_parse_value_types():
    assert parse_value(T.PARAMETER_INTEGER, ' 8 ') == 8
    assert parse_value(T.PARAMETER_DOUBLE, '0.5') == 0.5
    assert parse_value(T.PARAMETER_STRING, 'auto') == 'auto'
    assert parse_value(T.PARAMETER_DOUBLE_ARRAY, '0.1, 0.2,1') == [0.1, 0.2, 1.0]
    assert parse_value(T.PARAMETER_INTEGER_ARRAY, '') == []
    assert parse_value(T.PARAMETER_STRING_ARRAY, '/a, /b') == ['/a', '/b']
    with pytest.raises(ValueError):
        parse_value(T.PARAMETER_INTEGER, '1.5')


def test_pipeline_text():
    lines = pipeline_text({'calibration': {'loaded': False}, 'tnr': {'enable': False}})
    l1, l2 = lines[:2]
    assert 'no OTP' in l1 and 'TNR off' in l2 and 'Confidence off' in lines[-1]
    l1, l2 = pipeline_text({
        'calibration': {'loaded': True, 'enable': True, 'source': 'file', 'packing': 'lsb',
                        'global_mm': -3, 'zone_min_mm': -5, 'zone_max_mm': 7},
        'tnr': {'enable': True, 'flicker_enable': True, 'mean_counter': 12.5,
                'max_counter': 16, 'frac_at_max': 0.5, 'motion_resets': 3}})[:2]
    assert 'global -3 mm' in l1 and '-5..7' in l1 and '50 %' in l2 and '3 motion' in l2


def test_pipeline_text_flatfield():
    l1, _ = pipeline_text({'calibration': {'mode': 'flat_field', 'enable': True, 'flatfield': {
        'loaded': True, 'time': 't', 'rms_before_mm': 4.5, 'rms_after_mm': 1.2,
        'plane_dist_mm': 2300, 'corr_min_mm': -9, 'corr_max_mm': 8}}, 'tnr': {}})[:2]
    assert 'ON' in l1 and '4.5 -> 1.2' in l1
    l1, _ = pipeline_text({'calibration': {'mode': 'flat_field', 'flatfield': {
        'capturing': [3, 30]}}, 'tnr': {}})[:2]
    assert '3 / 30' in l1


def test_pipeline_text_all_blocks_in_order():
    d = {'calibration': {'enable': False}, 'tnr': {'enable': True, 'ms': 0.5},
         'r2p': {'enable': True, 'center_zones': [0, 0], 'z_median_mm': 2214, 'ms': 0.1},
         'rate': {'enable': True, 'active': False, 'reason': 'no amplitude frames (#A)'},
         'confidence': {'enable': True, 'mean': 0.5, 'signal': 'rate'},
         'reflectance': {'enable': True, 'active': True, 'calibrated': False, 'median': 3.0}}
    lines = pipeline_text(d)
    assert [ln[:2] for ln in lines] == ['1.', '2.', '3.', '4.', '5.', '6.']
    assert 'inactive' in lines[3] and 'NOT calibrated' in lines[5] and '0.5 ms' in lines[1]
