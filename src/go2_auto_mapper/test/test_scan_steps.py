import math

from go2_auto_mapper.scan_steps import ScanPlan

QUARTER = math.pi / 2
FULL = 2 * math.pi


def run(plan, outcomes):
    """
    Feed step outcomes (True = Nav2 finished the turn) until the plan ends.

    Returns the turns asked for, in order.
    """
    asked = []
    outcomes = iter(outcomes)
    while not plan.done():
        turn = plan.next_turn()
        asked.append(turn)
        plan.record(next(outcomes))
    return asked


def test_four_quarter_turns_make_a_full_scan():
    plan = ScanPlan(FULL, steps=4)
    asked = run(plan, [True] * 4)
    assert asked == [QUARTER] * 4
    assert math.isclose(plan.coverage(), FULL)
    assert plan.full_turn() and plan.finished_enough()
    assert plan.refusals == 0


def test_a_refused_step_turns_the_other_way():
    # Two quarters left, then a wall: go back round to the right.
    plan = ScanPlan(FULL, steps=4)
    asked = run(plan, [True, True, False, True, True, True, True])
    assert asked[:3] == [QUARTER, QUARTER, QUARTER]
    assert all(turn == -QUARTER for turn in asked[3:])
    # Back over the two covered quarters, then two new ones on the other side.
    assert math.isclose(plan.coverage(), FULL)
    assert plan.full_turn()
    assert plan.refusals == 1


def test_refused_both_ways_ends_the_scan_with_what_it_has():
    plan = ScanPlan(FULL, steps=4)
    asked = run(plan, [True, False, False])
    assert asked == [QUARTER, QUARTER, -QUARTER]
    assert math.isclose(plan.coverage(), QUARTER)
    assert not plan.finished_enough()          # under half a turn: aborted
    assert plan.refusals == 2


def test_half_a_turn_counts_as_finished_with_gaps():
    plan = ScanPlan(FULL, steps=4)
    run(plan, [True, True, False, False])
    assert math.isclose(plan.coverage(), math.pi)
    assert plan.finished_enough() and not plan.full_turn()


def test_a_refusal_at_the_start_still_tries_the_other_way():
    plan = ScanPlan(FULL, steps=4)
    asked = run(plan, [False, True, True, True, True])
    assert asked == [QUARTER, -QUARTER, -QUARTER, -QUARTER, -QUARTER]
    assert plan.full_turn()


def test_the_number_of_steps_is_capped():
    # Turning back over covered headings costs steps; the plan never asks
    # for more than twice the planned number.
    plan = ScanPlan(FULL, steps=4)
    asked = run(plan, [True, True, True, False] + [True] * 10)
    assert len(asked) <= 8


def test_one_step_is_the_old_single_turn():
    plan = ScanPlan(FULL, steps=1)
    assert run(plan, [True]) == [FULL]
    assert plan.full_turn()
