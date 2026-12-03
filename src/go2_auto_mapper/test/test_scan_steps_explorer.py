"""
ROS-dependent tests of the stepped scan in the explorer; run in the Humble container.

A scan with scan_steps > 1 goes out as quarter turns, turns the other way after
a refused step, and is handled as one scan once its steps are over.
"""

import math
from types import SimpleNamespace

from go2_auto_mapper.explorer import FrontierExplorer

QUARTER = math.pi / 2


def explorer_stub():
    messages, sent = [], []
    node = SimpleNamespace(
        scan_steps=4, scan_yaw=2.0 * math.pi, scan_time_allowance=30.0,
        scan_plan=None, scan_plan_started=None, scan_full_turn=True, scan_pending=True,
        spin_client=object(), messages=messages, sent=sent, scans_started=0,
    )
    logger = SimpleNamespace(
        info=lambda m, **k: messages.append(m), warn=lambda m, **k: messages.append(m))
    node.get_logger = lambda: logger

    def start_maneuver(client, goal, name, allowance):
        sent.append((name, goal.target_yaw, allowance))
        return True

    def scene_scan_started():
        node.scans_started += 1

    node.start_maneuver = start_maneuver
    node.scene_scan_started = scene_scan_started
    return node


def step(node, status):
    """Send the next step, then report how Nav2 ended it."""
    FrontierExplorer.start_scan_step(node)
    return FrontierExplorer.scan_step_result(node, status)


def test_a_scan_goes_out_as_quarter_turns_and_ends_as_one_scan():
    node = explorer_stub()
    results = [step(node, 4) for _ in range(4)]
    assert [yaw for _, yaw, _ in node.sent] == [QUARTER] * 4
    assert results == [None, None, None, 4]
    assert node.scans_started == 1          # one scan, four steps
    assert node.scan_plan is None and node.scan_full_turn
    # Each step gets its share of the scan's time, with room to spare.
    assert all(math.isclose(a, 30.0 / 4 * 1.5) for _, _, a in node.sent)


def test_a_refused_step_makes_the_next_one_turn_the_other_way():
    node = explorer_stub()
    assert step(node, 4) is None
    assert step(node, 6) is None            # refused: not over yet
    assert node.scan_pending                # the loop sends the next step
    FrontierExplorer.start_scan_step(node)
    assert node.sent[-1][1] == -QUARTER
    assert any('other way round' in m for m in node.messages)


def test_refused_both_ways_right_away_counts_as_an_aborted_scan():
    node = explorer_stub()
    assert step(node, 6) is None
    assert step(node, 6) == 6               # under half a turn: handled as aborted
    assert not node.scan_full_turn
    assert node.scan_plan is None


def test_half_a_turn_with_gaps_counts_as_a_scan_but_not_a_full_look_around():
    node = explorer_stub()
    outcomes = [4, 4, 6, 6]
    results = [step(node, s) for s in outcomes]
    assert results[-1] == 4
    assert not node.scan_full_turn          # spot memory won't trust it
