"""Why did a mapping run stop? The scorecard must say.

Plain pytest, no ROS: only go2_scoreboard.accumulator and .artifacts are used.
`end_run` makes the same two calls ScoreboardRecorder._on_event makes when the
explorer shuts down (recorder.py imports rclpy, so it is not imported here).
The bag replay cases run the real replay_bag() on an in-memory bag.
"""

import csv
import sys
from types import ModuleType, SimpleNamespace

from go2_scoreboard.accumulator import RunAccumulator
from go2_scoreboard.artifacts import write_artifacts
from go2_scoreboard import replay

NO_SAFE_DIRECTION = (
    'no safe direction: rear and both sides lack clearance '
    'for the footprint plus margin'
)
STALE = 'stale or missing scan, costmap, or transform'


def end_run(run, event_type, detail, stamp):
    run.handle_event(event_type, 0, stamp, detail)
    run.finalize(detail or event_type)


def started_run():
    run = RunAccumulator('run')
    run.handle_event('exploration_started', 0, 0.0, 'frontier explorer started')
    run.handle_event('goal_sent', 1, 1.0, 'exploration goal')
    return run


def test_runner_stop_after_no_safe_direction_names_the_latch():
    run = started_run()
    run.handle_event('stop_latched', 1, 5.0, NO_SAFE_DIRECTION)
    end_run(run, 'exploration_stopped', 'explorer stopped', 185.0)

    assert 'no safe direction' in run.summary()['end_reason']


def test_runner_stop_after_stale_sensing_names_the_latch():
    run = started_run()
    run.handle_event('sensor_stale', 1, 5.0, STALE)
    run.handle_event('stop_latched', 1, 5.0, STALE)
    end_run(run, 'exploration_stopped', 'explorer stopped', 185.0)

    assert 'stale' in run.summary()['end_reason']


def test_scorecard_files_show_the_latch(tmp_path):
    run = started_run()
    run.handle_event('stop_latched', 1, 5.0, NO_SAFE_DIRECTION)
    end_run(run, 'exploration_stopped', 'explorer stopped', 185.0)
    write_artifacts(str(tmp_path / 'run'), run, append_index=False)

    with open(tmp_path / 'run' / 'scorecard.csv', newline='') as stream:
        row = next(csv.DictReader(stream))
    report = (tmp_path / 'run' / 'report.md').read_text()
    assert 'no safe direction' in row['end_reason']
    assert 'no safe direction' in report


def test_bag_replay_names_the_latch_once():
    run = started_run()
    run.handle_event('stop_latched', 1, 5.0, NO_SAFE_DIRECTION)
    run.handle_event('exploration_stopped', 0, 185.0, 'explorer stopped')
    run.finalize(run.end_reason or 'bag replay complete')

    assert run.summary()['end_reason'].count('no safe direction') == 1


def test_cleared_latch_is_not_blamed_for_the_stop():
    run = started_run()
    run.handle_event('stop_latched', 1, 5.0, NO_SAFE_DIRECTION)
    run.handle_event('stop_cleared', 1, 9.0, 'forward is clear')
    end_run(run, 'exploration_stopped', 'explorer stopped', 185.0)

    assert run.summary()['end_reason'] == 'explorer stopped'


def test_finished_run_keeps_its_completion_reason():
    run = started_run()
    end_run(run, 'exploration_completed',
            'No frontiers found. Exploration complete.', 120.0)

    assert run.summary()['end_reason'] == 'No frontiers found. Exploration complete.'


def test_latch_events_do_not_change_safety_stop_count():
    run = started_run()
    run.handle_event('sensor_stale', 1, 5.0, STALE)
    run.handle_event('stop_latched', 1, 5.0, STALE)
    run.handle_event('stop_latched', 1, 30.0, NO_SAFE_DIRECTION)

    assert run.summary()['safety_stops'] == 1


COMPLETE = 'No frontiers found. Exploration complete.'


class FakeBagReader:
    def __init__(self, records):
        self._records = list(records)

    def has_next(self):
        return bool(self._records)

    def read_next(self):
        return self._records.pop(0)


def bag_event(event_type, seconds, detail=''):
    message = SimpleNamespace(event_type=event_type, goal_sequence=1, detail=detail,
                              stamp=SimpleNamespace(sec=seconds, nanosec=0))
    return ('/auto_mapper/events', message, seconds * 1_000_000_000)


def finalizing_row(seconds):
    message = SimpleNamespace(run_id='', state='FINALIZING', cpu_pct=0.0, memory_mb=0.0,
                              stamp=SimpleNamespace(sec=seconds, nanosec=0))
    return ('/scoreboard/status', message, seconds * 1_000_000_000)


def replay_end_reason(tmp_path, monkeypatch, records):
    """Replay `records` as a bag; messages pass through deserialization as-is."""
    topics = {topic: object for topic, _message, _ns in records}
    monkeypatch.setattr(
        replay, 'open_bag', lambda _path: (FakeBagReader(records), topics, []))
    serialization = ModuleType('rclpy.serialization')
    serialization.deserialize_message = lambda message, _type: message
    monkeypatch.setitem(sys.modules, 'rclpy', ModuleType('rclpy'))
    monkeypatch.setitem(sys.modules, 'rclpy.serialization', serialization)
    summary, _ = replay.replay_bag('bag', str(tmp_path))
    return summary['end_reason']


def test_replay_ignores_a_latch_after_completion_before_finalizing(tmp_path, monkeypatch):
    end_reason = replay_end_reason(tmp_path, monkeypatch, [
        bag_event('exploration_started', 0),
        bag_event('exploration_completed', 120, COMPLETE),
        bag_event('stop_latched', 120, NO_SAFE_DIRECTION),
        finalizing_row(121),
    ])

    assert end_reason == COMPLETE


def test_replay_without_status_ignores_a_latch_after_completion(tmp_path, monkeypatch):
    end_reason = replay_end_reason(tmp_path, monkeypatch, [
        bag_event('exploration_started', 0),
        bag_event('exploration_completed', 120, COMPLETE),
        bag_event('stop_latched', 130, NO_SAFE_DIRECTION),
    ])

    assert end_reason == COMPLETE


def test_replay_keeps_the_latch_cleared_after_the_stop(tmp_path, monkeypatch):
    end_reason = replay_end_reason(tmp_path, monkeypatch, [
        bag_event('exploration_started', 0),
        bag_event('stop_latched', 5, NO_SAFE_DIRECTION),
        bag_event('exploration_stopped', 185, 'explorer stopped'),
        bag_event('stop_cleared', 185, 'forward is clear'),
        finalizing_row(186),
    ])

    assert end_reason == f'explorer stopped (stop latched: {NO_SAFE_DIRECTION})'
