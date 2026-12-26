"""
fast_frontier_choice picks the same goal as the cell-by-cell code, faster.

The wall mask and the numpy rays must match the cell-by-cell checks exactly,
and choose_frontier must pick the same goal with the flag on and off.
"""

import math
import random
from types import SimpleNamespace

from go2_auto_mapper.explorer import FrontierExplorer
from go2_auto_mapper.frontier_scoring import (
    OCCUPIED_THRESHOLD,
    count_revealed_unknown,
    count_revealed_unknown_grid,
    grid_array,
    near_wall_mask,
    ray_steps,
)

FREE, WALL, UNKNOWN = 0, 100, -1


def random_map(width, height, seed):
    rng = random.Random(seed)
    return [rng.choice((FREE, FREE, FREE, UNKNOWN, UNKNOWN, WALL))
            for _ in range(width * height)]


def wall_within(data, width, height, gx, gy, radius):
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            x, y = gx + dx, gy + dy
            if (dx * dx + dy * dy <= radius * radius
                    and 0 <= x < width and 0 <= y < height
                    and data[y * width + x] >= OCCUPIED_THRESHOLD):
                return True
    return False


def test_wall_mask_matches_the_cell_by_cell_check():
    width, height = 37, 23
    for seed, radius in ((1, 1), (2, 3), (3, 10)):
        data = random_map(width, height, seed)
        mask = near_wall_mask(grid_array(data, width, height), radius)
        for gy in range(height):
            for gx in range(width):
                assert mask[gy, gx] == wall_within(data, width, height, gx, gy, radius)


def test_numpy_rays_count_the_same_unknown_cells():
    width, height = 60, 45
    data = random_map(width, height, 7)
    # Mostly free, so rays travel far before a wall stops them.
    data = [FREE if v == WALL and (i % 5) else v for i, v in enumerate(data)]
    grid = grid_array(data, width, height)
    for range_cells, rays in ((10, 72), (80, 48)):
        steps = ray_steps(range_cells, rays)
        for gx, gy in ((0, 0), (59, 44), (30, 22), (3, 40), (57, 2), (12, 31)):
            assert count_revealed_unknown_grid(grid, gx, gy, steps) == \
                count_revealed_unknown(data, width, height, gx, gy, range_cells, rays)


def rooms_map(seed, size=120):
    """
    Build known rooms in the middle of a 6 m square, unknown around them.

    Seeded wall pieces make the goals land in different places.
    """
    rng = random.Random(seed)
    data = [UNKNOWN] * (size * size)
    lo, hi = size // 4, 3 * size // 4
    for y in range(lo, hi):
        for x in range(lo, hi):
            data[y * size + x] = FREE
    for _ in range(12):
        x0, y0 = rng.randrange(lo, hi), rng.randrange(lo, hi)
        for k in range(rng.randrange(4, 20)):
            x, y = (x0 + k, y0) if rng.random() < 0.5 else (x0, y0 + k)
            if x < size and y < size:
                data[y * size + x] = WALL
    info = SimpleNamespace(width=size, height=size, resolution=0.05,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-3.0, y=-3.0)))
    return SimpleNamespace(info=info, data=data)


def explorer(grid, fast):
    node = FrontierExplorer.__new__(FrontierExplorer)
    node.map = grid
    node.min_frontier_size = 5
    node.goal_distance = 0.8
    node.min_goal_distance = 1.5
    node.wall_clearance = 0.5
    node.info_gain_range = 4.0
    node.info_gain_rays = 48
    node.info_gain_cells_per_meter = 100.0
    node.failed_goals = []
    node.failed_goal_cooldown_sec = 60.0
    node.failed_goal_radius = 0.5
    node.dead_frontiers = []
    node.avoid_people = False
    node.blocked_heading = None
    node.vlm_client = None
    node.fast_frontier_choice = fast
    node.ray_table = None
    node.local_view = lambda: None
    node.recently_blocked = lambda: False
    return node


def test_choose_frontier_picks_the_same_goal_with_the_flag_on():
    picked = 0
    for seed in range(8):
        grid = rooms_map(seed)
        choices = []
        for fast in (False, True):
            node = explorer(grid, fast)
            choices.append(node.choose_frontier(node.find_frontiers(), 0.0, 0.0))
        slow, fast = choices
        assert (slow is None) == (fast is None)
        if slow is not None:
            picked += 1
            assert all(math.isclose(a, b) for a, b in zip(slow[:4], fast[:4]))
    assert picked >= 4, 'too few maps gave a goal to compare'
