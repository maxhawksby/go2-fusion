import numpy as np

from go2_scoreboard.map_metrics import Grid, read_map, score_completeness, write_map


def test_known_area_and_map_round_trip(tmp_path):
    grid = Grid(np.array([[0, -1], [100, 0]], dtype=np.int16), 0.5, -1.0, 2.0)
    assert grid.known_area_m2 == 0.75
    path = tmp_path / 'map.yaml'
    write_map(grid, str(path))
    restored = read_map(str(path))
    np.testing.assert_array_equal(restored.data, grid.data)
    assert restored.resolution == grid.resolution
    assert restored.origin_x == grid.origin_x
    assert restored.origin_y == grid.origin_y


def test_completeness_is_nullable_by_caller_and_geometrically_scored():
    truth = Grid(np.zeros((4, 4), dtype=np.int16), 1.0, 0.0, 0.0)
    slam = Grid(np.full((4, 4), -1, dtype=np.int16), 1.0, 0.0, 0.0)
    slam.data[:2, :] = 0
    assert score_completeness(truth, slam, (0.0, 0.0, 0.0), wall_margin=0.0) == 50.0


def test_completeness_ignores_larger_free_space_outside_building():
    truth_data = np.full((8, 8), 0, dtype=np.int16)
    truth_data[1:7, 1] = 100
    truth_data[1:7, 6] = 100
    truth_data[1, 1:7] = 100
    truth_data[6, 1:7] = 100
    truth = Grid(truth_data, 1.0, 0.0, 0.0)
    slam = Grid(np.full((8, 8), -1, dtype=np.int16), 1.0, 0.0, 0.0)
    slam.data[2:6, 2:4] = 0

    assert score_completeness(
        truth, slam, (0.0, 0.0, 0.0), wall_margin=0.0) == 50.0


def test_prepared_scorer_reuses_truth_but_samples_changed_slam_geometry(monkeypatch):
    from go2_scoreboard import map_metrics

    truth = Grid(np.zeros((2, 2), dtype=np.int16), 1.0, 0.0, 0.0)
    scorer = map_metrics.CompletenessScorer(truth, (0.0, 0.0, 0.0), wall_margin=0)

    def unexpected_rebuild(_grid):
        raise AssertionError('fixed answer key was rebuilt during a map callback')

    monkeypatch.setattr(map_metrics, '_interior_mask', unexpected_rebuild)
    maps = [
        (Grid(np.zeros((2, 2), dtype=np.int16), 1.0, 0.0, 0.0), 100.0),
        (Grid(np.array([[0, -1], [0, -1]]), 1.0, 0.0, 0.0), 50.0),
        (Grid(np.zeros((2, 1), dtype=np.int16), 1.0, 1.0, 0.0), 50.0),
        (Grid(np.zeros((4, 4), dtype=np.int16), 0.5, 0.0, 0.0), 100.0),
        (Grid(np.zeros((2, 2), dtype=np.int16), 1.0, 10.0, 0.0), 0.0),
    ]
    for slam, expected in maps:
        assert scorer.score(slam) == expected


def test_prepared_scorer_rotates_translates_and_excludes_unknown():
    import math
    from go2_scoreboard.map_metrics import CompletenessScorer

    truth = Grid(np.zeros((2, 2), dtype=np.int16), 1.0, 2.0, 3.0)
    scorer = CompletenessScorer(truth, (2.0, 3.0, math.pi / 2), wall_margin=0)
    slam = Grid(np.array([[-1, -1], [0, -1]]), 1.0, 0.0, -2.0)
    assert scorer.score(slam) == 25.0


def _wall_box():
    """A 1.4 m grid holding a room (walls on cells 2 and 11) and a short inner wall."""
    data = np.zeros((14, 14), dtype=np.int16)
    data[2, 2:12] = data[11, 2:12] = data[2:12, 2] = data[2:12, 11] = 100
    data[5, 4:7] = 100
    return Grid(data, 0.1, 0.0, 0.0)


def test_accuracy_is_zero_when_the_slam_walls_match_the_real_walls():
    from go2_scoreboard.map_metrics import AccuracyScorer

    truth = _wall_box()
    assert AccuracyScorer(truth, (0.0, 0.0, 0.0)).score_cm(truth) == 0.0


def test_accuracy_reports_how_far_slam_walls_sit_from_real_walls():
    from go2_scoreboard.map_metrics import AccuracyScorer

    truth = _wall_box()
    shifted = Grid(truth.data.copy(), 0.1, 0.2, 0.0)  # whole map 20 cm too far right
    error = AccuracyScorer(truth, (0.0, 0.0, 0.0)).score_cm(shifted)
    # Walls running along the shift stay on a real wall; the rest are 20 cm off.
    assert 0.0 < error <= 20.0 + 1e-9


def test_accuracy_places_the_slam_map_with_the_start_pose():
    import math
    from go2_scoreboard.map_metrics import AccuracyScorer

    truth = _wall_box()
    # Oak started in the middle facing +y: the SLAM map is the room turned
    # -90 degrees about the start, so rotating it back must give zero error.
    start = (0.7, 0.7, math.pi / 2)
    scorer = AccuracyScorer(truth, start)
    rotated = Grid(np.rot90(truth.data, k=1), 0.1, -0.7, -0.7)
    assert scorer.score_cm(rotated) < 1e-9
    turned_the_wrong_way = Grid(np.rot90(truth.data, k=-1), 0.1, -0.7, -0.7)
    assert scorer.score_cm(turned_the_wrong_way) > 1.0


def test_accuracy_caps_each_wall_cell_at_one_metre():
    from go2_scoreboard.map_metrics import AccuracyScorer

    truth = _wall_box()
    far = Grid(np.full((2, 2), 100, dtype=np.int16), 0.1, 50.0, 50.0)
    assert AccuracyScorer(truth, (0.0, 0.0, 0.0)).score_cm(far) == 100.0


def test_wall_distance_field_matches_brute_force():
    from go2_scoreboard.map_metrics import _wall_distance_field

    walls = np.random.default_rng(7).random((30, 40)) < 0.02
    field = _wall_distance_field(walls, 0.1, 1.0)
    wall_rows, wall_cols = np.nonzero(walls)
    for row in range(30):
        for col in range(40):
            nearest = np.hypot(wall_rows - row, wall_cols - col).min() * 0.1
            assert abs(field[row, col] - min(nearest, 1.0)) < 1e-9


def test_accuracy_is_null_without_walls_to_compare():
    from go2_scoreboard.map_metrics import AccuracyScorer

    truth = _wall_box()
    open_floor = Grid(np.zeros((4, 4), dtype=np.int16), 0.1, 0.0, 0.0)
    assert AccuracyScorer(truth, (0.0, 0.0, 0.0)).score_cm(open_floor) is None
    no_walls = Grid(np.zeros((4, 4), dtype=np.int16), 0.1, 0.0, 0.0)
    assert AccuracyScorer(no_walls, (0.0, 0.0, 0.0)).score_cm(truth) is None


def test_prepared_scorer_empty_answer_key_stays_zero():
    from go2_scoreboard.map_metrics import CompletenessScorer

    truth = Grid(np.full((2, 2), 100), 1.0, 0.0, 0.0)
    scorer = CompletenessScorer(truth, (0.0, 0.0, 0.0))
    assert scorer.score(truth) == 0.0
