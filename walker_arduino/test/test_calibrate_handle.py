import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import calibrate_handle as ch  # noqa: E402


def readings(value, n=20, noise=0.0):
    return [value + noise * ((-1) ** i) for i in range(n)]


def test_the_first_readings_are_dropped_and_the_median_ignores_outliers():
    value, spread = ch.summarize([500.0] * 4 + [100.0] * 15 + [9999.0])
    assert value == pytest.approx(100.0) and spread < 1.0


def test_too_few_readings_are_refused():
    with pytest.raises(ValueError):
        ch.summarize([1.0, 2.0])


def test_the_table_is_sorted_by_mass_and_must_grow():
    masses, values, _ = ch.build_table({10.0: readings(334.6), 0.0: readings(2.7), 5.0: readings(190.0)})
    assert masses == [0.0, 5.0, 10.0] and values == [2.7, 190.0, 334.6]
    with pytest.raises(ValueError):
        ch.build_table({0.0: readings(2.7), 5.0: readings(190.0), 10.0: readings(150.0)})


def test_linearity_finds_the_slope_and_flags_a_kink():
    masses = [0.0, 10.0, 20.0, 30.0, 40.0]
    slope, offset, worst = ch.linearity(masses, [3.0 + 33.4 * m for m in masses])
    assert slope == pytest.approx(33.4) and offset == pytest.approx(3.0) and worst == pytest.approx(0.0, abs=1e-9)
    assert ch.linearity(masses, [3.0 + 33.4 * m for m in masses[:3]] + [900.0, 1000.0])[2] > 1.0


def test_the_yaml_lines_have_the_keys_partial_loads_reads():
    lines = ch.yaml_lines('left', [0.0, 1.0], [2.7, 46.7])
    assert lines[0].startswith('weight_points:') and lines[1].startswith('left_handle_points:') and '[2.7, 46.7]' in lines[1]


def test_build_steps_rest_then_push_and_no_push_at_zero():
    steps = ch.build_steps([0, 5], 'both')
    assert steps == [ch.Step(0, 'rest'), ch.Step(5, 'rest'), ch.Step(5, 'push')]
    assert ch.build_steps([0, 5], 'rest') == [ch.Step(0, 'rest'), ch.Step(5, 'rest')]
    assert ch.build_steps([5], 'push') == [ch.Step(5, 'push')]


def test_csv_with_a_header_comments_and_optional_pose(tmp_path):
    f = tmp_path / 'c.csv'
    f.write_text('mass_kg,reading,pose\n# a comment\n0,2.7,rest\n0,2.8,rest\n5,190.0,rest\n5,200.0,push\n')
    assert ch.read_csv(str(f)) == {(0.0, 'rest'): [2.7, 2.8], (5.0, 'rest'): [190.0], (5.0, 'push'): [200.0]}


def test_csv_without_pose_column_is_rest(tmp_path):
    f = tmp_path / 'old.csv'
    f.write_text('mass_kg,reading\n0,2.7\n5,190.0\n')
    assert ch.read_csv(str(f)) == {(0.0, 'rest'): [2.7], (5.0, 'rest'): [190.0]}


def test_session_asks_before_measuring_and_repeats_on_r():
    steps = ch.build_steps([0, 5], 'both')
    answers = iter([
        '',        # step 1 (0 kg REPOSO): start measuring
        '',        # accept
        '',        # step 2 (5 kg REPOSO): start measuring
        'r',       # repeat it
        '',        # measure again
        '',        # accept
        's',       # step 3 (5 kg EMPUJANDO): skip
    ])
    shown, measured = [], []
    values = {0.0: 2.7, 5.0: 190.0}

    def ask(prompt):
        shown.append(prompt)
        return next(answers)

    def sample(seconds, tick):
        measured.append(seconds)
        mass = [s.mass for s in steps][len(measured) - 1]
        return readings(values[mass])

    results = ch.run_session(steps, sample, 6.0, ask=ask, out=lambda *a: None)
    assert len(measured) == 3              # 0 kg, 5 kg, and the 5 kg repeated; the skipped step is not measured
    assert sorted(results) == [(0.0, 'rest'), (5.0, 'rest')]
    assert results[(5.0, 'rest')] == readings(190.0)
    assert len(shown) == 7                 # every step waited for Enter before measuring


def test_session_quit_keeps_what_was_accepted_and_logs_it():
    steps = ch.build_steps([0, 5], 'rest')
    answers = iter(['', '', 'q'])
    logged = []
    results = ch.run_session(steps, lambda seconds, tick: readings(2.7), 6.0,
                             ask=lambda p: next(answers), out=lambda *a: None,
                             log=lambda step, r: logged.append((step, len(r))))
    assert list(results) == [(0.0, 'rest')]
    assert logged == [(ch.Step(0, 'rest'), 20)]


def test_session_shows_the_step_and_the_posture_before_asking(capsys):
    steps = ch.build_steps([10], 'both')
    answers = iter(['q'])
    ch.run_session(steps, lambda seconds, tick: [], 6.0, ask=lambda p: next(answers), out=print)
    text = capsys.readouterr().out
    assert '10 kg' in text and 'REPOSO' in text
