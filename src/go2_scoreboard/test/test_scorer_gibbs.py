import json
import math

import numpy as np
import pytest

from go2_scoreboard import scorer_gibbs as sg


def made_up_data(n=500, seed=3):
    """Goals where the unknown cells in the goal's direction truly have no effect."""
    rng = np.random.default_rng(seed)
    u = rng.uniform(0, 900, n)
    f = rng.uniform(0.5, 6, n)
    d = rng.uniform(0.5, 8, n)
    gu = rng.uniform(0, 2000, n)
    cells = np.maximum(0.8 * gu + 200 * f + rng.normal(0, 50, n), 0)
    y = cells / (5 + 4 * d + sg.SCAN_S)
    x = np.column_stack([u, f, d, gu, np.log1p(d), np.log1p(gu)])
    return x, y


def logged_goal(**over):
    goal = {'robot': [0.0, 0.0], 'target': [3.0, 4.0], 'map_score': -495.0,
            'result': 'reached', 'revealed_cells': 340, 'seconds': 8.0,
            'directions': {'goal_direction': 1, 'goal_distance_m': 5.0,
                           'facts': [{'unknown_cells': 1, 'free_m': 1.0},
                                     {'unknown_cells': 120, 'free_m': 4.5}]}}
    goal.update(over)
    return goal


def test_sampler_switches_off_an_input_with_no_effect():
    weights, inclusion = sg.gibbs(*made_up_data())
    assert inclusion[0] < 0.5
    assert inclusion[1] > 0.9 and inclusion[3] > 0.9
    lo, hi = np.percentile(weights[:, 3], [2.5, 97.5])
    assert 0 < lo < hi


def test_posterior_mean_ranks_goals_like_least_squares():
    x, y = made_up_data()
    weights, _ = sg.gibbs(x, y)
    design = np.column_stack([x, np.ones(len(y))])
    least_squares = design @ np.linalg.lstsq(design, y, rcond=None)[0]
    assert np.corrcoef(design @ weights.mean(axis=0), least_squares)[0, 1] > 0.99


def test_same_seed_gives_the_same_draws_and_other_seeds_agree():
    x, y = made_up_data()
    a, _ = sg.gibbs(x, y, sweeps=600, burn=200, seed=1)
    b, _ = sg.gibbs(x, y, sweeps=600, burn=200, seed=1)
    c, _ = sg.gibbs(x, y, sweeps=600, burn=200, seed=2)
    assert np.array_equal(a, b)
    # Distance and log distance overlap, so single weights trade off between
    # chains; the goal scores they give must still agree.
    design = np.column_stack([x, np.ones(len(y))])
    assert np.corrcoef(design @ a.mean(axis=0), design @ c.mean(axis=0))[0, 1] > 0.99


def test_example_reads_the_goal_direction_and_goal_spot():
    x, rate = sg.example(logged_goal())
    # goal-spot unknown = -map_score + 100 cells per metre * 5 m = 995
    assert x[:4] == [120, 4.5, 5.0, 995.0]
    assert x[4] == pytest.approx(math.log1p(5.0))
    assert rate == pytest.approx(340 / (8.0 + sg.SCAN_S))


def test_example_skips_blocked_unscanned_and_unfinished_goals():
    assert sg.example(logged_goal(map_score=-5.0)) is None
    assert sg.example(logged_goal(directions=None)) is None
    assert sg.example(logged_goal(seconds=None)) is None
    no_lidar = logged_goal()
    no_lidar['directions']['facts'][1]['free_m'] = None
    assert sg.example(no_lidar) is None


def test_load_skips_broken_lines(tmp_path):
    path = tmp_path / 'goals.jsonl'
    path.write_text(json.dumps(logged_goal()) + '\nnot json\n{}\n')
    x, y = sg.load([str(path)])
    assert x.shape == (1, 6) and y.shape == (1,)


def test_report_ends_with_pasteable_weights():
    weights, inclusion = sg.gibbs(*made_up_data(), sweeps=300, burn=100)
    last = sg.report(weights, inclusion).splitlines()[-1]
    numbers = last.split(': ')[1].split(',')
    assert len(numbers) == 7
    assert all(math.isfinite(float(v)) for v in numbers)


def test_main_refuses_too_few_goals(tmp_path, capsys):
    path = tmp_path / 'goals.jsonl'
    path.write_text(json.dumps(logged_goal()) + '\n')
    with pytest.raises(SystemExit):
        sg.main([str(path)])
    assert 'only 1 usable goals' in capsys.readouterr().err
