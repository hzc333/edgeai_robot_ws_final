# Copyright 2026 EdgeAI Robotics Challenge Team
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Post-exploration goals: coverage rounds, time reserve and the way home."""

from types import SimpleNamespace
from unittest.mock import Mock

from edgeai_exploration.coordinator import ExplorationCoordinator

HOME = ('home', 'midterm_robot_1', 0.5, 0.5, None)


def _coordinator(goal, retries=3, cancelling=False):
    parameters = {'return_retries': retries, 'viewpoint_dwell_s': 2.0}
    return SimpleNamespace(
        extra_goal=goal, extra=[], home_retries=0, cancelling=cancelling, goal_handle=object(),
        dwell_until=None, get_logger=Mock,
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]))


def _end(coordinator, success):
    future = SimpleNamespace(result=lambda: SimpleNamespace(
        result=SimpleNamespace(success=success)))
    ExplorationCoordinator.completed(coordinator, future)


def test_failed_return_home_is_queued_again_until_the_retries_run_out():
    coordinator = _coordinator(HOME, retries=2)
    for attempt in (1, 2):
        _end(coordinator, False)
        assert coordinator.extra == [HOME] and coordinator.home_retries == attempt
        assert coordinator.goal_handle is None
        coordinator.extra.pop(0)            # after_exploration sends it again
    _end(coordinator, False)
    assert coordinator.extra == []          # given up: Task 1 ends as before


def test_reached_home_and_cancelled_home_are_not_retried():
    coordinator = _coordinator(HOME)
    _end(coordinator, True)
    assert coordinator.extra == [] and coordinator.home_retries == 0
    cancelled = _coordinator(HOME, cancelling=True)
    _end(cancelled, False)
    assert cancelled.extra == [] and not cancelled.cancelling


def test_failed_viewpoint_is_not_retried():
    coordinator = _coordinator(('view', 'S1', 1.6, 3.76, 2.62))
    _end(coordinator, False)
    assert coordinator.extra == [] and coordinator.dwell_until is None


def test_coverage_viewpoints_are_dropped_when_task1_time_runs_short():
    view = ('view', 'coverage-1.1', 2.0, 2.0, 0.0)
    parameters = {'coverage_reserve_s': 90.0, 'coverage_rounds': 4,
                  'return_pose_id': 'midterm_robot_1'}

    def coordinator(elapsed_s, extra=(view, HOME)):
        return SimpleNamespace(
            reason='no_reachable_frontiers', extra=list(extra), pending=False,
            coverage_rounds=1, coverage_views=Mock(return_value=[]),
            goal_handle=None, dwell_until=None, detected=set(), start_ns=0,
            progress=SimpleNamespace(time_limit=600.0), robot=None, publish=Mock(),
            contract={'timeouts_s': {'robot_state_stale': 1.0}}, get_logger=Mock,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=int(elapsed_s * 1e9))),
            get_parameter=lambda name: SimpleNamespace(value=parameters[name]))

    early = coordinator(400.0)
    assert ExplorationCoordinator.after_exploration(early)
    assert early.extra == [view, HOME]          # still waiting for localization
    late = coordinator(520.0)
    assert ExplorationCoordinator.after_exploration(late)
    assert late.extra == [HOME]                 # time left only for the way home
    assert not late.coverage_views.called       # and no further coverage round
    # Without a way home (final rules: stop in place) coverage runs up to the time limit.
    parameters['return_pose_id'] = ''
    in_place = coordinator(520.0, extra=[view])
    assert ExplorationCoordinator.after_exploration(in_place)
    assert in_place.extra == [view]


def test_coverage_is_replanned_after_each_batch_while_time_remains():
    view = ('view', 'coverage-2.1', 2.0, 2.0, 0.0)
    parameters = {'coverage_reserve_s': 90.0, 'coverage_rounds': 3,
                  'return_pose_id': 'midterm_robot_1'}
    coordinator = SimpleNamespace(
        reason='no_reachable_frontiers', extra=[HOME], pending=False, goal_handle=None,
        dwell_until=None, detected=set(), start_ns=0, coverage_rounds=1,
        coverage_views=Mock(return_value=[view]),
        progress=SimpleNamespace(time_limit=600.0), robot=None, publish=Mock(),
        contract={'timeouts_s': {'robot_state_stale': 1.0}}, get_logger=Mock,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(200e9))),
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]))
    assert ExplorationCoordinator.after_exploration(coordinator)
    assert coordinator.extra == [view, HOME] and coordinator.coverage_rounds == 2
    ExplorationCoordinator.after_exploration(coordinator)     # the batch is not done yet
    assert coordinator.coverage_views.call_count == 1
    coordinator.extra = [HOME]                                # batch done: round 3
    ExplorationCoordinator.after_exploration(coordinator)
    assert coordinator.extra == [view, HOME] and coordinator.coverage_rounds == 3
    coordinator.extra = [HOME]                                # coverage_rounds reached
    ExplorationCoordinator.after_exploration(coordinator)
    assert coordinator.extra == [HOME] and coordinator.coverage_views.call_count == 2
    coordinator.coverage_rounds = 1                           # a round without views ends it
    coordinator.coverage_views.return_value = []
    ExplorationCoordinator.after_exploration(coordinator)
    assert coordinator.extra == [HOME] and coordinator.coverage_rounds == 3
