import os
import sys

import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import generate_handle_calib as gen  # noqa: E402


def write(path, mass, value, n=20):
    path.write_text('mass_kg,reading,pose\n' + ''.join('%s,%s,rest\n' % (mass, value) for _ in range(n)))


def test_the_side_comes_from_the_file_name():
    assert gen.side_of('cal_left_10kg.csv') == 'left'
    assert gen.side_of('/x/cal_right_29kg_3.csv') == 'right'
    assert gen.side_of('Right-5kg.csv') == 'right'
    assert gen.side_of('cal_10kg.csv') is None
    assert gen.side_of('cal_left_right.csv') is None
    assert gen.side_of('cal_leftover_1kg.csv') is None             # 'left' must be a word of its own


def test_repetitions_are_averaged_and_only_common_masses_kept(tmp_path):
    for side, m, v in (('left', 0, 0), ('left', 10, 100), ('left', 10, 110), ('left', 20, 200), ('left', 30, 300),
                       ('right', 0, 0), ('right', 10, 120), ('right', 20, 240)):
        write(tmp_path / ('cal_%s_%skg_%d.csv' % (side, m, v)), m, v)
    write(tmp_path / 'cal_10kg.csv', 10, 999)                     # no side: ignored
    warnings = []
    data = gen.collect([str(p) for p in tmp_path.iterdir()], warn=warnings.append)
    masses, values, ranges = gen.build_tables(data, warn=warnings.append)
    assert masses == [0.0, 10.0, 20.0]
    assert values['left'] == [0.0, 105.0, 200.0] and values['right'] == [0.0, 120.0, 240.0]
    assert ranges['left'][10.0] == 10.0
    assert any('cal_10kg.csv' in w for w in warnings) and any('30 kg' in w for w in warnings)


def test_a_table_that_does_not_grow_is_refused(tmp_path):
    for side, m, v in (('left', 0, 0), ('left', 10, 100), ('left', 20, 90), ('right', 0, 0), ('right', 10, 1), ('right', 20, 2)):
        write(tmp_path / ('cal_%s_%skg.csv' % (side, m)), m, v)
    with pytest.raises(ValueError, match='left'):
        gen.build_tables(gen.collect([str(p) for p in tmp_path.iterdir()], warn=lambda m: None))


def test_the_yaml_has_the_keys_partial_loads_reads(tmp_path):
    for side, k in (('left', 10), ('right', 12)):
        for m in (0, 5, 10):
            write(tmp_path / ('cal_%s_%skg.csv' % (side, m)), m, m * k)
    out = tmp_path / 'handle_calib.yaml'
    gen.main(['--data-dir', str(tmp_path), '--output', str(out)])
    params = yaml.safe_load(out.read_text())['partial_loads']['ros__parameters']
    assert params['weight_points'] == [0.0, 5.0, 10.0]
    assert params['left_handle_points'] == [0.0, 50.0, 100.0]
    assert params['right_handle_points'] == [0.0, 60.0, 120.0]
