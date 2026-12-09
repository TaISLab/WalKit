import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from walker_loads.handle_calibration import HandleCalibration, load_table  # noqa: E402


def cal(warnings, **kw):
    return HandleCalibration([0.0, 10.0, 20.0], [1.0, 101.0, 301.0], [0.0, 100.0, 200.0], warn=warnings.append, **kw)


def test_piecewise_linear_inside_the_table():
    w = []
    c = cal(w)
    assert c.kg('left', 51.0) == pytest.approx(5.0)
    assert c.kg('left', 201.0) == pytest.approx(15.0)                  # second segment, not a straight line through the ends
    assert c.kg('right', 150.0) == pytest.approx(15.0)
    assert w == []


def test_beyond_the_top_the_last_segment_goes_on_with_a_warning():
    w = []
    assert cal(w).kg('left', 401.0) == pytest.approx(25.0)
    assert len(w) == 1 and 'fuera de la tabla' in w[0]


def test_a_negative_weight_is_forced_to_zero_and_asks_for_a_re_tare():
    w = []
    c = cal(w)
    assert c.kg('left', -9.0) == 0.0                                    # -1 kg
    assert len(w) == 1 and 're-tarar' in w[0] and 'left' in w[0]


def test_the_noise_of_an_unloaded_handle_is_forced_to_zero_silently():
    w = []
    assert cal(w).kg('left', 0.5) == 0.0                                # -0.05 kg
    assert w == []


def test_warnings_are_throttled():
    w = []
    c = cal(w)
    for _ in range(250):
        c.kg('right', -50.0)
    assert len(w) == 22                                                 # 20 first, then the 100th and the 200th


def test_both_yaml_layouts_are_read(tmp_path):
    nested = tmp_path / 'a.yaml'
    nested.write_text('---\npartial_loads:\n  ros__parameters:\n    weight_points: [0, 2]\n'
                      '    left_handle_points: [0, 4]\n    right_handle_points: [0, 8]\n')
    flat = tmp_path / 'b.yaml'
    flat.write_text('weight_points: [0, 2]\nleft_handle_points: [0, 4]\nright_handle_points: [0, 8]\n')
    assert load_table(str(nested)) == load_table(str(flat))
    assert HandleCalibration.from_yaml(str(nested)).kg('right', 4.0) == pytest.approx(1.0)
    with pytest.raises(ValueError):
        HandleCalibration([0.0, 1.0], [0.0, 0.0], [0.0, 1.0])


def test_the_package_table_is_valid():
    real = os.path.join(os.path.dirname(__file__), '..', 'config', 'handle_calib.yaml')
    c = HandleCalibration.from_yaml(real)
    assert c.kg('left', 0.0) == 0.0 and c.kg('right', 0.0) == 0.0
