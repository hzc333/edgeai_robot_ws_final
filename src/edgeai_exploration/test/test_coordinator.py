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

import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

from edgeai_exploration.coordinator import ExplorationCoordinator
from edgeai_robot_interfaces.msg import ExplorationStatus

HOME = ('home', 'midterm_robot_1', 0.5, 0.5, None)


def _coordinator(goal, retries=3, cancelling=False):
    parameters = {'return_retries': retries, 'viewpoint_dwell_s': 2.0}
    return SimpleNamespace(
        extra_goal=goal, extra=[], home_retries=0, cancelling=cancelling, goal_handle=object(),
        dwell_until=None, get_logger=Mock, publish_goal=Mock(),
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


def test_a_partners_goal_and_position_are_avoided_only_while_fresh():
    now = time.monotonic()
    node = SimpleNamespace(partner_goals={'robot_2': (1.0, 2.0, now)},
                           partner_poses={'robot_2': (0.5, 0.5, now - 10.0)},
                           get_parameter=lambda name: SimpleNamespace(value=1.0))
    assert ExplorationCoordinator.partner_discs(node) == [(1.0, 2.0, 1.0)]
    node.partner_goals['robot_2'] = (math.nan, math.nan, now)      # no goal now
    assert ExplorationCoordinator.partner_discs(node) == []


def test_frontiers_near_the_partner_are_left_to_it_unless_nothing_else_remains():
    searches = []

    def candidates(avoid):
        searches.append(list(avoid))
        return [] if (0, 0, 1.0) in avoid else ['near the partner']
    node = SimpleNamespace(partner_discs=lambda: [(0, 0, 1.0)], candidates=candidates)
    assert ExplorationCoordinator.frontier_candidates(node, [(5, 5, 0.3)]) == [
        'near the partner']
    assert searches == [[(5, 5, 0.3), (0, 0, 1.0)], [(5, 5, 0.3)]]
    node.candidates = lambda avoid: ['away from the partner']
    assert ExplorationCoordinator.frontier_candidates(node, []) == ['away from the partner']


def test_only_robot_1_ends_task1_and_only_once_its_partner_is_done():
    requests = []

    def coordinator(robot_id, partner_busy):
        return SimpleNamespace(
            robot_id=robot_id, cancel=Mock(), pending=False, goal_handle=None,
            end_future=None, partners_exploring=lambda: partner_busy,
            state=SimpleNamespace(run_id='run'), reason='no_frontiers',
            phase_client=SimpleNamespace(service_is_ready=lambda: True,
                                         call_async=lambda r: requests.append(r) or Mock()))
    ExplorationCoordinator.finish(coordinator('robot_2', False))
    ExplorationCoordinator.finish(coordinator('robot_1', True))
    assert not requests
    ExplorationCoordinator.finish(coordinator('robot_1', False))
    assert [r.requested_phase for r in requests] == [2]


def test_a_partner_counts_as_exploring_while_its_fresh_status_says_so():
    now = time.monotonic()
    node = SimpleNamespace(partner_states={'robot_2': (ExplorationStatus.STATE_RUNNING, now)})
    assert ExplorationCoordinator.partners_exploring(node)
    node.partner_states['robot_2'] = (ExplorationStatus.STATE_COMPLETED, now)
    assert not ExplorationCoordinator.partners_exploring(node)
    node.partner_states['robot_2'] = (ExplorationStatus.STATE_RUNNING, now - 10.0)
    assert not ExplorationCoordinator.partners_exploring(node)      # silent: not waited for
