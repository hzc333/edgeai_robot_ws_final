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

"""Exercise the real allocator, scheduler and robot actions with a test verifier."""

import csv
import json
import math
from pathlib import Path
import re
from threading import Event
import time

from edgeai_common.config import load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_mission_interpreter.ros_node import MissionInterpreter
from edgeai_rescue_coordinator.validator_node import MissionValidator
from edgeai_robot_interfaces.action import ExecuteRescueTask
from edgeai_robot_interfaces.msg import (
    CompetitionState, EmergencyStop, MissionExecutionState, MissionIntakeResult,
    MissionPlan, MissionStep,
    MissionStepState, RescueEvent, RescueTask, RobotState, Target, TargetArray, TaskReason,
)
from edgeai_robot_interfaces.srv import SubmitMission, SubmitRescueUpdate
from edgeai_system_tests.mocks.mock_robot_agent import MockRobotAgent
from edgeai_task_coordinator import mission_execution
from edgeai_task_coordinator.planning import GridCost
from edgeai_task_coordinator.stage3 import PROVISIONAL_DWELL_DETAIL, StepUpdate, VirtualTarget
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger
from test_ros import Harness, wait_for


REPO = Path(__file__).resolve().parents[3]
TARGETS = (REPO / 'src/edgeai_rescue_coordinator/test/fixtures'
           / 'task1_targets.complete.example.json')


class ScriptedRobot(MockRobotAgent):
    """Return specified action failures before using the usual Mock execution."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.rescue_failures = {}
        self.rescue_failure_state = ExecuteRescueTask.Result.TERMINAL_FAILED
        self.rescue_starts = []
        self.navigation_goals = []
        self.rescue_goals = []
        self.yield_ends = []
        self.navigation_delay = 0.0

    def _execute_navigation(self, goal_handle):
        self.navigation_goals.append(goal_handle.request)
        time.sleep(self.navigation_delay)
        try:
            return super()._execute_navigation(goal_handle)
        finally:
            self.yield_ends.append(time.monotonic())

    def _execute_rescue(self, goal_handle):
        self.rescue_starts.append((time.monotonic(), self.robot_id))
        self.rescue_goals.append(goal_handle.request)
        failures = self.rescue_failures.get(goal_handle.request.target_id)
        if failures:
            result = ExecuteRescueTask.Result(terminal_state=self.rescue_failure_state)
            return self._finish(goal_handle, result, 'failed',
                                TaskReason.NAVIGATION_FAILED, failures.pop(0))
        return super()._execute_rescue(goal_handle)


class MissionHarness(Harness):
    def __init__(self, tmp_path, targets_path, timeout, *, robot_count=2, inject=True,
                 accept_freeze=False, backoff=None, step_retries=None,
                 initial_phase=CompetitionState.PHASE_TASK2B):
        targets = json.loads(targets_path.read_text())
        context = {'run_id': targets['run_id'], 'map_id': targets['map']['map_id'],
                   'map_revision': targets['map']['revision'],
                   'target_revision': targets['revision']}
        self.accept_freeze = accept_freeze
        self.targets_path = targets_path
        super().__init__(tmp_path, phase=initial_phase, context=context,
                         robot_count=robot_count, agent_type=ScriptedRobot, extra_overrides=[
                             Parameter('frozen_targets', value=str(targets_path)),
                             Parameter('rescue_step_timeout_s', value=float(timeout)),
                             Parameter('test_inject_rescue_outcomes', value=inject),
                             Parameter('robot_ids', value=','.join(
                                 f'robot_{i + 1}' for i in range(robot_count))),
                             *([] if backoff is None else [
                                 Parameter('rescue_retry_backoff_s', value=float(backoff))]),
                             *([] if step_retries is None else [
                                 Parameter('rescue_step_retries', value=step_retries)]),
                         ])
        contract = load_runtime_contract()
        snapshot = qos_from_contract(contract, 'snapshot')
        self.plans = self.control.create_publisher(MissionPlan, '/edge/mission_plan', snapshot)
        self.events = self.control.create_publisher(
            RescueEvent, '/edge/rescue_events', qos_from_contract(contract, 'event_stream'))
        self.states = []
        self.intakes = []
        self.tasks = {}
        self.assignments = []
        self.verifier_events = []
        self.rescue_status = []
        self.virtual_targets = []
        self.upstream = []
        self.control.create_subscription(
            MissionExecutionState, '/edge/mission_state', self.states.append, snapshot)
        assignment_qos = qos_from_contract(contract, 'snapshot')
        assignment_qos.depth = len(self.mocks)
        self.control.create_subscription(
            RescueTask, '/edge/rescue_tasks', self.record_task, assignment_qos)
        self.control.create_subscription(
            RescueEvent, '/edge/rescue_events', self.verifier_events.append,
            qos_from_contract(contract, 'event_stream'))
        self.control.create_subscription(
            MissionIntakeResult, '/edge/mission_intake', self.intakes.append,
            qos_from_contract(contract, 'event_stream'))
        self.control.create_subscription(
            String, '/edge/rescue/status',
            lambda msg: self.rescue_status.append(json.loads(msg.data)), snapshot)
        self.control.create_subscription(
            TargetArray, '/edge/virtual_targets', self.virtual_targets.append, snapshot)

    def _set_phase(self, request, response):
        if not self.accept_freeze:
            return super()._set_phase(request, response)
        self.finish_requests.append(request)
        response.accepted = (request.requested_phase == CompetitionState.PHASE_FROZEN
                             and not self.coordinator.mission.has_goals)
        if response.accepted:
            self.phase = request.requested_phase
            self.phase_sequence += 1
            self._publish_phase()
        response.current_phase = self.phase
        response.phase_sequence = self.phase_sequence
        return response

    def start_upstream(self):
        # These integration cases exercise dispatch without launching a model server.
        with pytest.MonkeyPatch.context() as environment:
            environment.setenv('EDGEAI_MODEL_MODE', 'rule')
            interpreter = MissionInterpreter()
        self.upstream = [interpreter, MissionValidator()]
        for node in self.upstream:
            self.executor.add_node(node)
        self.submit_client = self.control.create_client(SubmitMission, '/edge/submit_mission')
        assert self.submit_client.wait_for_service(timeout_sec=5)
        validator = self.upstream[1]

        # Count robots as the validator does: a mock's first state may predate the run state.
        def available():
            state, robots = validator.state, validator.robots
            return state is not None and robots is not None and len({
                r.robot_id for r in robots.robots if r.run_id == state.run_id
                and r.localized and r.navigation_available and not r.faults}) == len(self.mocks)
        assert wait_for(available)

    def record_task(self, task):
        self.assignments.append(task)
        self.tasks[task.target_id] = task

    def submit_instruction(self, instruction):
        future = self.submit_client.call_async(SubmitMission.Request(
            run_id=self.context['run_id'], original_instruction=instruction))
        assert wait_for(future.done, timeout=5)
        response = future.result()
        assert response.accepted
        assert wait_for(lambda: any(
            msg.mission_id == response.mission_id for msg in self.intakes), timeout=8)
        return next(msg for msg in self.intakes if msg.mission_id == response.mission_id)

    def close(self):
        try:
            super().close()
        finally:
            for node in self.upstream:
                node.destroy_node()

    def submit(self, steps, mission_id='test-mission', **context):
        plan = MissionPlan(**{**self.context, **context}, mission_id=mission_id, valid=True,
                           steps=[MissionStep(step_id=s, target_id=s,
                                              action_type=MissionStep.ACTION_RESCUE,
                                              predecessor_step_ids=p) for s, p in steps])
        plan.header.frame_id = 'map'
        self.plans.publish(plan)

    def outcome(self, step, event_type=RescueEvent.EVENT_COMPLETED, **fields):
        task = self.tasks[step]
        values = {'run_id': task.run_id, 'mission_id': task.mission_id, 'step_id': task.step_id,
                  'task_id': task.task_id, 'target_id': task.target_id,
                  'scoring_stage': RescueEvent.STAGE_TASK2B, 'event_type': event_type,
                  'robot_ids': list(task.assigned_robot_ids)}
        self.events.publish(RescueEvent(**{**values, **fields}))

    def holding(self, step):
        task = self.tasks.get(step)
        return task is not None and all(
            (r := self.coordinator.raw_states.get(rid)) is not None
            and r.mode == RobotState.MODE_HOLDING and r.active_task_id == task.task_id
            and math.hypot(r.pose.pose.position.x - goal.pose.position.x,
                           r.pose.pose.position.y - goal.pose.position.y) <= task.zone_tolerance_m
            for rid, goal in zip(task.assigned_robot_ids, task.goal_poses))

    def wait_state(self, state, timeout=8):
        assert wait_for(lambda: self.states and self.states[-1].state == state, timeout=timeout)
        return self.states[-1]

    def wait_released(self):
        assert wait_for(lambda: not self.coordinator.mission.has_goals
                        and all(m.active_goal is None for m in self.mocks), timeout=5)


@pytest.fixture
def mission_harness(tmp_path, request):
    # The upstream validator fixture gives all normal targets the same coordinates.
    # Separate their poses here so a concurrent physical assignment is possible.
    targets = json.loads(TARGETS.read_text())
    for target in targets['targets']:
        dx, dy = {'T2': (-0.4, -0.8), 'T3': (0.9, 0.1)}.get(target['target_id'], (0, 0))
        positions = [target['marker_pose']['position'],
                     *(z['pose']['position'] for z in target['rescue_zones'])]
        for p in positions:
            p['x'] += dx
            p['y'] += dy
    options = getattr(request, 'param', {})
    if isinstance(options, (int, float)):
        options = {'timeout': options}
    options = dict(options)
    keep = options.pop('targets', None)
    if keep:
        targets['targets'] = [t for t in targets['targets'] if t['target_id'] in keep]
    for target in targets['targets']:
        for zone, (x, y) in zip(target['rescue_zones'],
                                options.get('zones', {}).get(target['target_id'], ())):
            zone['pose']['position'].update(x=x, y=y)
    options.pop('zones', None)
    targets_path = tmp_path / 'targets.json'
    targets_path.write_text(json.dumps(targets))
    rclpy.init(args=['--ros-args', '-p', f'frozen_targets:={targets_path}'])
    h = MissionHarness(tmp_path, targets_path, **{'timeout': 12, **options})
    try:
        yield h
    finally:
        try:
            h.close()
        finally:
            rclpy.shutdown()


def test_rulebook_dependencies_dispatch_independent_steps_in_parallel(mission_harness):
    h = mission_harness
    steps = [('T2', []), ('T1', ['T2']), ('T3', ['T2']), ('TC1', ['T1', 'T3'])]
    h.submit(steps, mission_id='wrong-context', target_revision=h.context['target_revision'] + 1)
    h.start_upstream()
    rulebook = (REPO / 'docs/reference/Edge_AI_Robotics_Challenge_Rulebook_V0.md').read_text()
    instruction = re.search(r'Example instruction: “(.*?)”', rulebook).group(1)
    intake = h.submit_instruction(instruction)
    assert intake.outcome == MissionIntakeResult.OUTCOME_ACCEPTED
    assert wait_for(lambda: h.holding('T2'), timeout=8)
    assert set(h.tasks) == {'T2'}
    assert all(state.mission_id == intake.mission_id for state in h.states)
    h.outcome('T2', scoring_stage=RescueEvent.STAGE_TASK2A)
    h.outcome('T2', task_id='old-task')
    assert not wait_for(lambda: len(h.tasks) > 1, timeout=0.4)

    h.outcome('T2')
    assert wait_for(lambda: h.holding('T1') and h.holding('T3'), timeout=8)
    assert set(h.tasks['T1'].assigned_robot_ids).isdisjoint(h.tasks['T3'].assigned_robot_ids)
    h.outcome('T1')
    assert not wait_for(lambda: 'TC1' in h.tasks, timeout=0.4)
    h.outcome('T3')
    assert wait_for(lambda: h.holding('TC1'), timeout=8)
    assert len(set(h.tasks['TC1'].assigned_robot_ids)) == 2
    h.outcome('TC1', robot_ids=list(reversed(h.tasks['TC1'].assigned_robot_ids)))
    assert not wait_for(lambda: h.states[-1].state == MissionExecutionState.STATE_COMPLETED,
                        timeout=0.4)
    h.outcome('TC1')
    assert all(step.state == MissionStepState.STATE_COMPLETED
               for step in h.wait_state(MissionExecutionState.STATE_COMPLETED).steps)
    h.wait_released()
    h.submit(steps, mission_id=intake.mission_id)
    assert not wait_for(lambda: h.states[-1].state != MissionExecutionState.STATE_COMPLETED,
                        timeout=0.4)
    invalid = h.submit_instruction('Rescue T999.')
    assert invalid.outcome == MissionIntakeResult.OUTCOME_REJECTED_BY_VALIDATOR
    assert any(issue.code == 102 and issue.target_id == 'T999' for issue in invalid.issues)
    assert not wait_for(lambda: any(
        state.mission_id == invalid.mission_id for state in h.states), timeout=0.5)
    publishers = h.control.get_publishers_info_by_topic('/edge/mission_state')
    assert [(p.node_namespace, p.node_name) for p in publishers] == [('/edge', 'task_allocator')]


def apply_stage3_update(h, update_id, revision, steps, virtual_targets=()):
    execution = h.coordinator.mission

    def apply():
        try:
            return execution.apply_stage3_update(
                run_context=execution.context, mission_id='test-mission',
                update_id=update_id, base_revision=revision, steps=steps,
                virtual_targets=virtual_targets)
        except ValueError as error:
            return error

    callback = h.executor.create_task(apply)
    assert wait_for(callback.done)
    result = callback.result()
    if isinstance(result, ValueError):
        raise result
    return result


@pytest.mark.parametrize('mission_harness', [{'robot_count': 4, 'timeout': 25}], indirect=True)
def test_stage3_increases_active_rescue_and_appends_pinned_virtual_target(mission_harness):
    h = mission_harness
    frozen = h.targets_path.read_bytes()
    grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, h.coordinator, 'grid', grid)
    h.submit([('T2', [])])
    assert wait_for(lambda: h.holding('T2'))
    independent_id = h.tasks['T2'].task_id
    assert apply_stage3_update(h, 'add-c1', 0, [StepUpdate('ADD', 'c1', 'TC1', 1)]) == 1
    assert wait_for(lambda: h.holding('TC1'))
    old = h.tasks['TC1']
    assert len(old.assigned_robot_ids) == 1
    assert apply_stage3_update(h, 'more-help', 1, [StepUpdate('MODIFY', 'c1', 'TC1', 2)]) == 2
    assert apply_stage3_update(h, 'more-help', 1, [StepUpdate('MODIFY', 'c1', 'TC1', 2)]) == 2
    with pytest.raises(ValueError, match='stale mission revision'):
        apply_stage3_update(h, 'old-revision', 1, [StepUpdate('ADD', 'never', 'T1', 1)])
    assert wait_for(lambda: h.tasks['TC1'].task_id != old.task_id and h.holding('TC1'), timeout=13)
    assert h.tasks['T2'].task_id == independent_id and h.holding('T2')
    assert len(h.tasks['TC1'].assigned_robot_ids) == 2
    assert any(e.task_id == old.task_id and e.event_type == RescueEvent.EVENT_CANCELLED
               for e in h.verifier_events)
    h.outcome('T2')
    h.outcome('TC1')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()

    virtual = VirtualTarget('virtual-1', (2.5, 3.0))
    with pytest.raises(ValueError, match='outside the shared map'):
        apply_stage3_update(h, 'bad-location', 2,
                            [StepUpdate('ADD', 'outside', 'outside', 1)],
                            [VirtualTarget('outside', (200.0, 3.0))])
    with pytest.raises(ValueError, match='unsupported robot count'):
        apply_stage3_update(h, 'unknown-rules', 2, [StepUpdate('ADD', 'extra', 'TC1', 4)])
    assert apply_stage3_update(h, 'hold-r2', 2, [
        StepUpdate('ADD', 'hold', 'T1', 1, ('robot_2',)),
    ]) == 3
    assert wait_for(lambda: h.holding('T1'))
    with pytest.raises(ValueError, match='disagree on the virtual target robot count'):
        apply_stage3_update(h, 'mixed-counts', 3, [
            StepUpdate('ADD', 'v-normal', virtual.target_id, 1),
            StepUpdate('ADD', 'v-coop', virtual.target_id, 2),
        ], [virtual])
    assert apply_stage3_update(h, 'new-target', 3, [
        StepUpdate('ADD', 'virtual-step', virtual.target_id, 1, ('robot_2',), ('c1',)),
    ], [virtual]) == 4
    assert wait_for(lambda: h.virtual_targets and h.virtual_targets[-1].revision == 4)
    published = h.virtual_targets[-1]
    assert [(t.target_id, t.target_type, t.marker_pose.pose.position.x)
            for t in published.targets] == [(virtual.target_id, 1, 2.5)]
    assert wait_for(lambda: any(
        s.get('waiting_steps', {}).get('virtual-step') == 'required robot unavailable'
        for s in h.rescue_status))
    assert virtual.target_id not in h.tasks
    h.outcome('T1')
    assert wait_for(lambda: h.holding(virtual.target_id))
    assert list(h.tasks[virtual.target_id].assigned_robot_ids) == ['robot_2']
    assert all(s.state == MissionStepState.STATE_COMPLETED for s in h.states[-1].steps
               if s.step_id in ('T2', 'c1'))
    h.executor.create_task(setattr, h.coordinator.mission, 'inject_outcomes', False)
    h.wait_state(MissionExecutionState.STATE_COMPLETED, timeout=16)
    h.wait_released()
    scored = next(e for e in h.verifier_events if e.target_id == virtual.target_id
                  and e.event_type == RescueEvent.EVENT_COMPLETED)
    assert scored.dwell_elapsed.sec >= 10
    assert h.targets_path.read_bytes() == frozen


@pytest.mark.parametrize('mission_harness', [{'robot_count': 4, 'timeout': 28}], indirect=True)
@pytest.mark.parametrize('scenario', ['clear', 'blocked', 'no_spare'])
def test_stage3_third_robot_joins_parked_pair(mission_harness, monkeypatch, scenario):
    h = mission_harness
    allocator = h.coordinator
    assert wait_for(lambda: allocator.mission.journal is not None)
    open_grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, allocator, 'grid', open_grid)
    h.submit([('TC1', [])])
    assert wait_for(lambda: h.holding('TC1'))
    old = h.tasks['TC1']
    if scenario == 'blocked':
        walls = [100 if i % 80 == 42 else 0 for i in range(6400)]
        grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), walls)
        h.executor.create_task(setattr, allocator, 'grid', grid)
        assert wait_for(lambda: allocator.grid is grid)
    if scenario == 'no_spare':
        monkeypatch.setattr(allocator, 'hardware_robot_ready',
                            lambda rid, _now: rid in old.assigned_robot_ids)

    client = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    assert client.wait_for_service(timeout_sec=5)
    request = SubmitRescueUpdate.Request(
        **h.context, mission_id='test-mission', update_id='assist-c1',
        update_json=json.dumps({'version': 1, 'steps': [{
            'operation': 'MODIFY', 'step_id': 'TC1', 'target_id': 'TC1', 'robot_count': 3,
        }]}))
    future = client.call_async(request)
    assert wait_for(future.done)
    response = future.result()
    if scenario != 'clear':
        assert not response.accepted and response.revision == 0
        reason = ('no safe parking layout for 3 robots' if scenario == 'blocked'
                  else 'no available robot for assistance')
        assert reason in response.message
        assert h.tasks['TC1'].task_id == old.task_id and h.holding('TC1')
        h.outcome('TC1')
        h.wait_state(MissionExecutionState.STATE_COMPLETED)
        return

    assert response.accepted and response.revision == 1, response.message
    h.executor.create_task(setattr, allocator.mission, 'inject_outcomes', False)
    assert wait_for(lambda: h.tasks['TC1'].task_id != old.task_id and h.holding('TC1'), timeout=15)
    new = h.tasks['TC1']
    assert len(set(new.assigned_robot_ids)) == 3
    positions = dict(zip(new.assigned_robot_ids, new.goal_poses))
    assert all(positions[rid].pose.position == goal.pose.position
               for rid, goal in zip(old.assigned_robot_ids, old.goal_poses))
    state = h.wait_state(MissionExecutionState.STATE_COMPLETED, timeout=16)
    assert state.steps[0].reason.detail == PROVISIONAL_DWELL_DETAIL
    h.wait_released()
    assert all(e.event_type != RescueEvent.EVENT_COMPLETED for e in h.verifier_events)
    journal = allocator.mission.journal
    receipt = (RescueTask.STAGE_TASK2B, 'test-mission', 'TC1')
    assert receipt in journal.provisional_completed and receipt not in journal.completed
    event_log = journal.directory / 'events.jsonl'
    events = [json.loads(line) for line in event_log.read_text().splitlines()]
    evidence = next(e for e in events if e['type'] == 'PROVISIONAL_DWELL_MET')
    assert evidence['dwell_elapsed_s'] >= 10 and evidence['scoring_radius_m'] == 0.7
    assert all(math.dist((pose['position']['x'], pose['position']['y']), (3.0, 0.4)) <= 0.7
               for pose in evidence['robot_poses'])

    h.phase = CompetitionState.PHASE_FINISHED
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: allocator.phase.phase == CompetitionState.PHASE_FINISHED)
    exporter = h.control.create_client(Trigger, '/edge/export_rescue_results')
    assert exporter.wait_for_service(timeout_sec=5)
    future = exporter.call_async(Trigger.Request())
    assert wait_for(future.done)
    export = future.result()
    assert export.success, export.message
    with (Path(export.message) / 'rescue_results.csv').open() as stream:
        [result] = csv.DictReader(stream)
    assert result['status'] == 'provisional'
    official = {'robot_1': 'R3_dopey', 'robot_2': 'R2_bashful',
                'robot_3': 'R1_grumpy', 'robot_4': 'R4_happy_wheels'}
    assert result['robot_ids'].split(';') == [official[r] for r in new.assigned_robot_ids]
    updates = json.loads((Path(export.message) / 'task_updates.json').read_text())
    assert updates[-1]['task_id'] == result['task_id']
    assert updates[-1]['robot_ids'] == result['robot_ids'].split(';')
    assert updates[-1]['action'] == 'MODIFY' and updates[-1]['requirements']['robot_count'] == 3


@pytest.mark.parametrize('mission_harness', [{'robot_count': 4, 'timeout': 20}], indirect=True)
def test_stage3_virtual_target_uses_cooperative_type_for_three_robots(mission_harness):
    h = mission_harness
    assert wait_for(lambda: h.coordinator.mission.journal is not None)
    grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, h.coordinator, 'grid', grid)
    assert wait_for(lambda: h.coordinator.grid is grid)
    virtual = VirtualTarget('virtual-c1', (2.5, 3.0))
    step = StepUpdate('ADD', 'assist', virtual.target_id, 3, ('robot_2',),
                      excluded_robot_ids=('robot_1',))
    assert apply_stage3_update(h, 'virtual-assist', 0, [step], [virtual]) == 1
    assert wait_for(lambda: h.virtual_targets)
    [target] = h.virtual_targets[-1].targets
    assert target.target_type == Target.TYPE_COOPERATIVE
    assert wait_for(lambda: virtual.target_id in h.tasks)
    assert set(h.tasks[virtual.target_id].assigned_robot_ids) == {'robot_2', 'robot_3', 'robot_4'}


@pytest.mark.parametrize('mission_harness', [{'robot_count': 3, 'timeout': 25}], indirect=True)
def test_stage3_ros_reassigns_explicit_source_and_exports_frozen_stage(mission_harness):
    h = mission_harness
    update = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    exporter = h.control.create_client(Trigger, '/edge/export_rescue_results')
    assert update.wait_for_service(timeout_sec=5) and exporter.wait_for_service(timeout_sec=5)
    grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, h.coordinator, 'grid', grid)
    assert wait_for(lambda: h.coordinator.mission.journal is not None)

    def call(client, request):
        future = client.call_async(request)
        assert wait_for(future.done, timeout=5)
        return future.result()

    first = {'version': 1, 'steps': [{
        'operation': 'ADD', 'step_id': 'source', 'target_id': 'T1', 'robot_count': 1,
    }]}
    response = call(update, SubmitRescueUpdate.Request(
        **h.context, mission_id='wire-test', update_id='first', update_json=json.dumps(first)))
    assert response.accepted and response.revision == 1, response.message
    assert wait_for(lambda: h.holding('T1'))
    old = h.tasks['T1']
    transferred = list(old.assigned_robot_ids)
    assert not call(exporter, Trigger.Request()).success

    append = {'version': 1, 'virtual_targets': [
        {'target_id': 'virtual-1', 'position': [2.5, 3.0]},
    ], 'steps': [{
        'operation': 'ADD', 'step_id': 'destination', 'target_id': 'virtual-1',
        'robot_count': 1, 'required_robot_ids': transferred, 'release_step_ids': ['missing'],
    }]}
    request = SubmitRescueUpdate.Request(**h.context, mission_id='wire-test',
                                         update_id='transfer', base_revision=1)
    request.update_json = json.dumps(append)
    response = call(update, request)
    assert not response.accepted and response.revision == 1
    assert h.holding('T1') and h.tasks['T1'].task_id == old.task_id

    append['steps'][0]['release_step_ids'] = ['source']
    request.update_json = json.dumps(append)
    response = call(update, request)
    assert response.accepted and response.revision == 2, response.message
    assert call(update, request).revision == 2
    assert wait_for(lambda: h.holding('virtual-1') and h.tasks['T1'].task_id != old.task_id)
    assert list(h.tasks['virtual-1'].assigned_robot_ids) == transferred
    assert list(h.tasks['T1'].assigned_robot_ids) != transferred
    assert wait_for(lambda: any(
        e.task_id == old.task_id and e.event_type == RescueEvent.EVENT_CANCELLED
        for e in h.verifier_events))
    assert wait_for(lambda: h.holding('T1'))
    h.outcome('T1')
    h.outcome('virtual-1')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()
    h.phase = CompetitionState.PHASE_FINISHED
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FINISHED)
    report = call(exporter, Trigger.Request())
    assert report.success, report.message
    directory = Path(report.message)
    updates = json.loads((directory / 'task_updates.json').read_text())
    fields = {'instruction_id', 'task_id', 'time_s', 'action', 'requirements', 'robot_ids'}
    assert len(updates) == 3 and all(set(row) == fields for row in updates)
    by_task = {row['task_id']: row for row in updates}
    assert by_task[old.task_id]['instruction_id'] == 'first'
    destination = by_task[h.tasks['virtual-1'].task_id]
    assert destination['instruction_id'] == 'transfer'
    assert destination['requirements']['position'] == [2.5, 3.0]
    assert destination['requirements']['required_robot_ids'] == destination['robot_ids']
    assert destination['robot_ids'] == by_task[old.task_id]['robot_ids']
    replacement = by_task[h.tasks['T1'].task_id]
    assert replacement['instruction_id'] == 'transfer' and replacement['action'] == 'MODIFY'
    assert replacement['robot_ids'] != destination['robot_ids']
    assert 'robot_' not in ' '.join(rid for row in updates for rid in row['robot_ids'])
    with (directory / 'rescue_results.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert {row['target_id'] for row in rows if row['status'] == 'completed'} == {
        'virtual-1', 'T1'}
    assert all(float(row['completed_at_s']) >= 0 for row in rows)
    with (directory / 'robots.csv').open() as stream:
        assert len(list(csv.DictReader(stream))) == 3


def wire_update(h, client, update_id, revision, steps):
    future = client.call_async(SubmitRescueUpdate.Request(
        **h.context, mission_id='constraints', update_id=update_id, base_revision=revision,
        update_json=json.dumps({'version': 1, 'steps': steps})))
    assert wait_for(future.done, timeout=5)
    return future.result()


def stage3_client(h):
    client = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    assert client.wait_for_service(timeout_sec=5)
    assert wait_for(lambda: h.coordinator.mission.journal is not None)
    grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, h.coordinator, 'grid', grid)
    assert wait_for(lambda: h.coordinator.grid is grid)
    return client


def update_payload(h, client, uid, revision, **payload):
    future = client.call_async(SubmitRescueUpdate.Request(
        **h.context, mission_id='constraints', update_id=uid, base_revision=revision,
        update_json=json.dumps({'version': 1, **payload})))
    assert wait_for(future.done, timeout=5)
    return future.result()


@pytest.mark.parametrize('mission_harness', [{'timeout': 25, 'inject': False}], indirect=True)
def test_stage3_waypoints_before_new_dwell(mission_harness):
    h = mission_harness
    client = stage3_client(h)
    step = {'operation': 'ADD', 'step_id': 'route', 'target_id': 'T1', 'robot_count': 1,
            'required_robot_ids': ['robot_1']}
    for bad in ([[100, 1]], [[True, 1]], [[1]], [[float('nan'), 1]], 'x'):
        reply = wire_update(h, client, 'bad', 0, [dict(step, waypoints=bad)])
        assert not reply.accepted and reply.revision == 0
    points = [[0.5, 1.2], [0.8, 1.6]]
    reply = wire_update(h, client, 'route', 0, [dict(step, waypoints=points)])
    assert reply.accepted, reply.message
    h.wait_state(MissionExecutionState.STATE_COMPLETED, timeout=20)
    h.wait_released()
    robot = h.mocks[0]
    assert [[g.goal_pose.pose.position.x, g.goal_pose.pose.position.y]
            for g in robot.navigation_goals] == points
    assert len(robot.rescue_goals) == 1
    log = h.coordinator.mission.journal.directory / 'events.jsonl'
    events = [json.loads(line) for line in log.read_text().splitlines()]
    reached = [e for e in events if e['type'] == 'WAYPOINT_REACHED']
    assert [e['position'] for e in reached] == points
    start = next(e for e in events if e['type'] == 'DWELL_STARTED')
    done = next(e for e in events if e['type'] == 'COMPLETED')
    assert reached[-1]['seq'] < start['seq'] and done['dwell_elapsed_s'] >= 10


@pytest.mark.parametrize('mission_harness', [{'step_retries': 0}], indirect=True)
@pytest.mark.parametrize('scenario', ['failure', 'cancel', 'disable'])
def test_stage3_interrupt_waypoint(mission_harness, scenario):
    h = mission_harness
    client = stage3_client(h)
    for robot in h.mocks:
        robot.navigation_delay = 0.4
        if scenario == 'failure':
            robot.fail_navigation_after_s = 0.05
    step = {'operation': 'ADD', 'step_id': 'route', 'target_id': 'T1', 'robot_count': 1,
            'waypoints': [[0.5, 1.4]]}
    assert wire_update(h, client, 'route', 0, [step]).accepted
    assert wait_for(lambda: any(r.navigation_goals for r in h.mocks))
    first = next(r for r in h.mocks if r.navigation_goals)
    if scenario == 'cancel':
        assert wire_update(h, client, 'stop', 1, [
            {'operation': 'CANCEL', 'step_id': 'route'}]).accepted
    if scenario == 'disable':
        response = update_payload(h, client, 'offline', 1, unavailable_robot_ids=[first.robot_id])
        assert response.accepted, response.message
        assert wait_for(lambda: h.holding('T1'), timeout=12)
        assert first.robot_id not in h.tasks['T1'].assigned_robot_ids
        assert all(r.navigation_goals for r in h.mocks)
        h.outcome('T1')
        h.wait_state(MissionExecutionState.STATE_COMPLETED)
    else:
        h.wait_state(MissionExecutionState.STATE_FAILED)
    h.wait_released()
    assert not first.rescue_goals
    if scenario == 'disable':
        h.phase = CompetitionState.PHASE_FINISHED
        h.phase_sequence += 1
        h._publish_phase()
        assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FINISHED)
        exporter = h.control.create_client(Trigger, '/edge/export_rescue_results')
        assert exporter.wait_for_service(timeout_sec=5)
        future = exporter.call_async(Trigger.Request())
        assert wait_for(future.done)
        report = future.result()
        assert report.success, report.message
        path = Path(report.message) / 'task_updates.json'
        original, offline, replacement = json.loads(path.read_text())
        assert offline['requirements']['unavailable_robot_ids'] == original['robot_ids']
        assert replacement['robot_ids'] != original['robot_ids']
        assert replacement['instruction_id'] == offline['instruction_id'] == 'offline'
        assert replacement['requirements']['waypoints'] == step['waypoints']


def test_stage3_global_unavailability_before_plan_and_during_hold(mission_harness):
    h = mission_harness
    client = stage3_client(h)
    for invalid in (['unknown'], ['robot_1', 'robot_1'], 'robot_1'):
        assert not update_payload(h, client, 'bad', 0, unavailable_robot_ids=invalid).accepted
    for _ in range(2):
        response = update_payload(h, client, 'offline', 0, unavailable_robot_ids=['robot_2'])
        assert response.accepted and response.revision == 1, response.message
    step = {'operation': 'ADD', 'step_id': 'first', 'target_id': 'T1', 'robot_count': 1}
    reply = wire_update(h, client, 'pin', 1, [dict(step, required_robot_ids=['robot_2'])])
    assert not reply.accepted and reply.revision == 1
    assert wire_update(h, client, 'start', 1, [step]).accepted
    assert wait_for(lambda: h.holding('T1'))
    assert list(h.tasks['T1'].assigned_robot_ids) == ['robot_1']
    assert update_payload(h, client, 'offline-2', 2, unavailable_robot_ids=['robot_1']).accepted
    h.wait_released()
    assert wait_for(lambda: any(s.get('unavailable_robot_ids') == ['robot_1', 'robot_2']
                                for s in h.rescue_status))
    assert not h.mocks[1].rescue_goals
    assert not any(e.event_type == RescueEvent.EVENT_COMPLETED for e in h.verifier_events)
    assert wire_update(h, client, 'cancel', 3, [
        {'operation': 'CANCEL', 'step_id': 'first'}]).accepted


def test_stage3_exclusions_reject_conflicts_and_wait_for_allowed_robot(mission_harness):
    h = mission_harness
    update = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    assert update.wait_for_service(timeout_sec=5)
    assert wait_for(lambda: h.coordinator.mission.journal is not None)
    first = {'operation': 'ADD', 'step_id': 'first', 'target_id': 'T1', 'robot_count': 1,
             'priority': 10, 'excluded_robot_ids': ['robot_1']}
    conflict = wire_update(h, update, 'overlap', 0, [
        {**first, 'required_robot_ids': ['robot_1']},
    ])
    assert not conflict.accepted and 'overlap' in conflict.message
    insufficient = wire_update(h, update, 'shortage', 0, [
        {**first, 'target_id': 'TC1', 'robot_count': 2},
    ])
    assert not insufficient.accepted and 'not enough configured robots' in insufficient.message
    unknown = wire_update(h, update, 'unknown', 0, [
        {**first, 'excluded_robot_ids': ['robot_9']},
    ])
    assert not unknown.accepted and 'invalid excluded_robot_ids' in unknown.message
    accepted = wire_update(h, update, 'accepted', 0, [
        first, {**first, 'step_id': 'waiting', 'target_id': 'T2', 'priority': 0},
    ])
    assert accepted.accepted and accepted.revision == 1, accepted.message
    assert wait_for(lambda: h.holding('T1'))
    assert list(h.tasks['T1'].assigned_robot_ids) == ['robot_2']
    assert wait_for(lambda: any(
        state.get('waiting_steps', {}).get('waiting') == 'insufficient available robots'
        for state in h.rescue_status))
    assert 'T2' not in h.tasks
    h.outcome('T1')
    assert wait_for(lambda: h.holding('T2'))
    assert list(h.tasks['T2'].assigned_robot_ids) == ['robot_2']
    h.outcome('T2')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


def test_stage3_cancel_releases_before_reuse_and_blocks_dependants(mission_harness, monkeypatch):
    h = mission_harness
    update = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    assert update.wait_for_service(timeout_sec=5)
    assert wait_for(lambda: h.coordinator.mission.journal is not None)
    first = wire_update(h, update, 'start', 0, [
        {'operation': 'ADD', 'step_id': 'active', 'target_id': 'T1', 'robot_count': 1,
         'required_robot_ids': ['robot_1']},
        {'operation': 'ADD', 'step_id': 'dependent', 'target_id': 'TC1', 'robot_count': 2,
         'predecessor_step_ids': ['active']},
        {'operation': 'ADD', 'step_id': 'independent', 'target_id': 'T2', 'robot_count': 1,
         'required_robot_ids': ['robot_2']},
        {'operation': 'ADD', 'step_id': 'pending', 'target_id': 'T3', 'robot_count': 1,
         'predecessor_step_ids': ['independent']},
    ])
    assert first.accepted, first.message
    assert wait_for(lambda: h.holding('T1') and h.holding('T2'))
    release = Event()
    executor = h.coordinator.mission
    poll = executor._poll_goals
    monkeypatch.setattr(executor, '_poll_goals',
                        lambda goals, wall: poll(goals, wall) if release.is_set() else False)

    def states():
        return {step.step_id: step.state for step in h.states[-1].steps}

    steps = [
        {'operation': 'CANCEL', 'step_id': 'active'},
        {'operation': 'CANCEL', 'step_id': 'pending'},
        {'operation': 'ADD', 'step_id': 'reuse', 'target_id': 'T3', 'robot_count': 1,
         'required_robot_ids': ['robot_1']},
    ]
    try:
        response = wire_update(h, update, 'cancel', 1, steps)
        assert response.accepted and response.revision == 2, response.message
        assert wire_update(h, update, 'cancel', 1, steps).revision == 2
        assert wait_for(lambda: states()['pending'] == MissionStepState.STATE_CANCELLED)
        assert states()['active'] == MissionStepState.STATE_IN_PROGRESS
        assert states()['dependent'] == MissionStepState.STATE_WAITING_FOR_PREDECESSORS
        assert h.holding('T2') and 'T3' not in h.tasks
    finally:
        release.set()
    assert wait_for(lambda: states()['active'] == MissionStepState.STATE_CANCELLED)
    assert states()['dependent'] == MissionStepState.STATE_BLOCKED
    assert 'TC1' not in h.tasks
    assert wait_for(lambda: h.holding('T3'))
    assert h.tasks['T3'].step_id == 'reuse'
    assert list(h.tasks['T3'].assigned_robot_ids) == ['robot_1']
    h.outcome('T2')
    assert wait_for(lambda: states()['independent'] == MissionStepState.STATE_COMPLETED)
    response = wire_update(h, update, 'after-score', 2, [
        {'operation': 'CANCEL', 'step_id': 'independent'},
    ])
    assert not response.accepted and response.revision == 2
    assert states()['independent'] == MissionStepState.STATE_COMPLETED
    h.outcome('T3')
    h.wait_state(MissionExecutionState.STATE_FAILED)
    h.wait_released()
    h.phase = CompetitionState.PHASE_FINISHED
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FINISHED)
    exporter = h.control.create_client(Trigger, '/edge/export_rescue_results')
    assert exporter.wait_for_service(timeout_sec=5)
    future = exporter.call_async(Trigger.Request())
    assert wait_for(future.done, timeout=5)
    report = future.result()
    assert report.success, report.message
    with (Path(report.message) / 'rescue_results.csv').open() as stream:
        rows = {r['step_id']: r['status'] for r in csv.DictReader(stream)}
    updates = json.loads((Path(report.message) / 'task_updates.json').read_text())
    cancelled = [row for row in updates if row['action'] == 'CANCEL']
    assert len(cancelled) == 2
    assert {row['task_id'] for row in cancelled} == {h.tasks['T1'].task_id, 'pending'}
    assert all(row['instruction_id'] != 'after-score' for row in updates)
    assert rows == {'active': 'cancelled', 'pending': 'cancelled', 'dependent': 'blocked',
                    'independent': 'completed', 'reuse': 'completed'}


@pytest.mark.parametrize('mission_harness', [{'timeout': 12, 'step_retries': 0}],
                         indirect=True)
def test_stage3_export_retains_earlier_missions_blocked_steps(mission_harness):
    h = mission_harness
    h.submit([('T1', []), ('TC1', ['T1'])], mission_id='first')
    assert wait_for(lambda: h.holding('T1'))
    h.outcome('T1', RescueEvent.EVENT_FAILED, reason=TaskReason(code=TaskReason.NAVIGATION_FAILED))
    state = h.wait_state(MissionExecutionState.STATE_FAILED)
    assert state.mission_id == 'first'
    assert state.steps[1].state == MissionStepState.STATE_BLOCKED
    assert 'TC1' not in h.tasks
    h.wait_released()

    h.submit([('T2', [])], mission_id='second')
    assert wait_for(lambda: h.holding('T2'))
    h.outcome('T2')
    assert h.wait_state(MissionExecutionState.STATE_COMPLETED).mission_id == 'second'
    h.wait_released()
    h.phase = CompetitionState.PHASE_FINISHED
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FINISHED)

    exporter = h.control.create_client(Trigger, '/edge/export_rescue_results')
    assert exporter.wait_for_service(timeout_sec=5)
    future = exporter.call_async(Trigger.Request())
    assert wait_for(future.done)
    report = future.result()
    assert report.success, report.message
    with (Path(report.message) / 'rescue_results.csv').open() as stream:
        rows = {(row['mission_id'], row['step_id']): row for row in csv.DictReader(stream)}
    assert rows[('first', 'T1')]['status'] == 'failed'
    blocked = rows[('first', 'TC1')]
    assert blocked['status'] == 'blocked'
    assert blocked['task_id'] == blocked['robot_ids'] == blocked['completed_at_s'] == ''
    completed = rows[('second', 'T2')]
    assert completed['status'] == 'completed'
    assert float(completed['completed_at_s']) >= 0


@pytest.mark.parametrize('repeat_count', [1, 2])
@pytest.mark.parametrize('mission_harness', [{
    'robot_count': 4, 'timeout': 28, 'inject': False, 'accept_freeze': True,
    'initial_phase': CompetitionState.PHASE_TASK2A, 'targets': ['T1'],
}], indirect=True)
def test_final_rules_preserve_stage2_score_through_stage3_update_and_export(
        mission_harness, repeat_count):
    h = mission_harness
    grid = GridCost(80, 80, 0.1, (-2, -2, 0.0), [0] * 6400)
    h.executor.create_task(setattr, h.coordinator, 'grid', grid)
    update = h.control.create_client(SubmitRescueUpdate, '/edge/submit_rescue_update')
    export = h.control.create_client(Trigger, '/edge/export_rescue_results')
    assert update.wait_for_service(timeout_sec=5) and export.wait_for_service(timeout_sec=5)

    def call(client, request):
        future = client.call_async(request)
        assert wait_for(future.done, timeout=5)
        return future.result()

    assert wait_for(lambda: h.phase == CompetitionState.PHASE_FROZEN, timeout=30)
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FROZEN)
    stage2 = call(export, Trigger.Request())
    assert stage2.success, stage2.message
    stage2_path = Path(stage2.message)
    frozen_results = (stage2_path / 'rescue_results.csv').read_bytes()
    with (stage2_path / 'robots.csv').open() as stream:
        assert len(list(csv.DictReader(stream))) == 4
    assert b'T1,completed' in frozen_results
    h.phase = CompetitionState.PHASE_TASK2B
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_TASK2B)
    payload = {'version': 1, 'steps': [{
        'operation': 'ADD', 'step_id': 'more-help', 'target_id': 'T1', 'robot_count': repeat_count,
    }]}
    response = call(update, SubmitRescueUpdate.Request(
        **h.context, mission_id='new-stage', update_id='help', update_json=json.dumps(payload)))
    assert response.accepted, response.message
    h.wait_state(MissionExecutionState.STATE_COMPLETED, timeout=26)
    h.wait_released()
    stages = {e.scoring_stage: e for e in h.verifier_events if
              e.target_id == 'T1' and e.event_type == RescueEvent.EVENT_COMPLETED}
    assert len(stages[RescueEvent.STAGE_TASK2A].robot_ids) == 1
    assert len(set(stages[RescueEvent.STAGE_TASK2B].robot_ids)) == repeat_count
    assert stages[RescueEvent.STAGE_TASK2A].task_id != stages[RescueEvent.STAGE_TASK2B].task_id
    if repeat_count == 1:
        previous = stages[RescueEvent.STAGE_TASK2A]
        assert previous.robot_ids == stages[RescueEvent.STAGE_TASK2B].robot_ids
    assert all(e.dwell_elapsed.sec >= 10 for e in stages.values())
    h.phase = CompetitionState.PHASE_FINISHED
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.coordinator.phase.phase == CompetitionState.PHASE_FINISHED)
    stage3 = call(export, Trigger.Request())
    assert stage3.success, stage3.message
    assert b'T1,completed' in (Path(stage3.message) / 'rescue_results.csv').read_bytes()
    assert (stage2_path / 'rescue_results.csv').read_bytes() == frozen_results


def test_mission_nodes_started_before_finalize_wait_for_the_frozen_targets(mission_harness):
    # In the system launch the interpreter and validator start before finalize_task1
    # writes the target list: they reject with a reason until it exists.
    h = mission_harness
    assert wait_for(lambda: h.coordinator.mission.journal is not None)
    hidden = h.targets_path.with_suffix('.pending')
    h.targets_path.rename(hidden)
    h.start_upstream()
    intake = h.submit_instruction('Rescue T1.')
    assert intake.outcome == MissionIntakeResult.OUTCOME_INTERPRETATION_FAILED
    assert [(i.code, i.detail) for i in intake.issues] == [
        (110, 'Task 1 targets are not frozen yet')]
    hidden.rename(h.targets_path)
    intake = h.submit_instruction('Rescue T1.')
    assert intake.outcome == MissionIntakeResult.OUTCOME_ACCEPTED
    assert wait_for(lambda: h.holding('T1'), timeout=8)


@pytest.mark.parametrize('mission_harness', [{'timeout': 2.5, 'step_retries': 0}],
                         indirect=True)
def test_timeout_fails_step_and_blocks_its_dependency(mission_harness):
    h = mission_harness
    h.submit([('T2', []), ('T1', ['T2'])])
    assert wait_for(lambda: h.holding('T2'), timeout=2.5)
    steps = h.wait_state(MissionExecutionState.STATE_FAILED).steps
    assert [(s.state, s.reason.code) for s in steps] == [
        (MissionStepState.STATE_FAILED, TaskReason.NAVIGATION_TIMEOUT),
        (MissionStepState.STATE_BLOCKED, TaskReason.DEPENDENCY_FAILED),
    ]
    assert set(h.tasks) == {'T2'}
    h.wait_released()


def test_cooperative_departure_waits_for_first_robot_to_park(mission_harness):
    h = mission_harness
    for robot in h.mocks:
        robot.linear_speed = 1.0
    h.submit([('TC1', [])])
    assert wait_for(lambda: sum(bool(m.active_goal) for m in h.mocks) == 1)
    leader, follower = sorted(h.mocks, key=lambda m: m.active_goal is None)
    assert wait_for(lambda: (
        (msg := h.coordinator.raw_states.get(leader.robot_id)) is not None
        and msg.mode == RobotState.MODE_NAVIGATING))
    assert follower.active_goal is None
    assert wait_for(lambda: h.holding('TC1'), timeout=10)
    h.outcome('TC1')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


@pytest.mark.parametrize(('detail', 'terminal_state'), [
    ('blocked: Nav2 error 104', ExecuteRescueTask.Result.TERMINAL_FAILED),
    ('Nav2 status 6 error 208', ExecuteRescueTask.Result.TERMINAL_FAILED),
    ('blocked: collision monitor stopped the robot', ExecuteRescueTask.Result.TERMINAL_BLOCKED),
])
def test_peer_obstruction_delays_retry_without_losing_the_assignment(
        mission_harness, detail, terminal_state):
    h = mission_harness
    for robot in h.mocks:
        robot.rescue_failures['T2'] = [detail]
        robot.rescue_failure_state = terminal_state
    h.submit([('T2', [])])
    assert wait_for(lambda: any(e.event_type == RescueEvent.EVENT_BLOCKED
                                for e in h.verifier_events))
    task = h.tasks['T2']
    assert h.states[-1].state == MissionExecutionState.STATE_EXECUTING
    assert wait_for(lambda: h.holding('T2'), timeout=8)
    attempts = [stamp for robot in h.mocks for stamp, _ in robot.rescue_starts]
    assert len(attempts) == 2 and max(attempts) - min(attempts) >= 5.0
    assert [a.task_id for a in h.assignments] == [task.task_id]
    h.outcome('T2')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


def open_arena(settings):
    """Build a 6 m x 5 m walled arena with its origin at (-1, -1)."""
    width, height = 120, 100
    data = [100 if x in (0, width - 1) or y in (0, height - 1) else 0
            for y in range(height) for x in range(width)]
    return GridCost(width, height, 0.05, (-1.0, -1.0, 0.0), data,
                    settings.allocation_clearance_m)


# The test needs the first failure to take the peer-wait path, which needs fresh peer
# states. On a loaded machine (CI) they can arrive late: the attempt then fails outright and
# the Task 2B step retry assigns it again, correctly but not what this test checks.
@pytest.mark.flaky(reruns=2)
@pytest.mark.parametrize('mission_harness', [{'robot_count': 3, 'timeout': 30}], indirect=True)
def test_blocked_robot_gets_idle_peers_moved_off_its_route(mission_harness):
    h = mission_harness
    settings = h.coordinator.config.settings
    grid = h.coordinator.grid = open_arena(settings)
    for robot in h.mocks:
        robot.rescue_failures['T2'] = ['Nav2 status 6 error 208']
        # Making way outlasts the usual retry wait.
        robot.navigation_delay = mission_execution.BLOCKED_RETRY_S + 2.0
    h.submit([('T2', [])])
    assert wait_for(lambda: any(e.event_type == RescueEvent.EVENT_BLOCKED
                                for e in h.verifier_events))
    blocked = h.tasks['T2'].assigned_robot_ids[0]
    starts = {f'robot_{i + 1}': (0.5 + i * 0.7, 0.5) for i in range(len(h.mocks))}
    start = starts[blocked]
    zone = h.tasks['T2'].goal_poses[0].pose.position
    assert wait_for(lambda: h.holding('T2'), timeout=20)
    h.outcome('T2')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()
    # Robots standing within a footprint of the blocked robot without an action move aside;
    # the one further along the row stays (robots start 0.7 m apart).
    reach = 2 * math.hypot(settings.footprint_rear_m, settings.footprint_half_width_m)
    moved = [m for m in h.mocks if m.navigation_goals]
    assert moved and sorted(m.robot_id for m in moved) == sorted(
        rid for rid, xy in starts.items() if rid != blocked and math.dist(xy, start) <= reach)
    route = grid.path(start, (zone.x, zone.y))
    for mock in moved:
        assert [g.purpose for g in mock.navigation_goals] == [
            mission_execution.ExecuteNavigationGoal.Goal.PURPOSE_TRANSIT]
        tolerance = mock.navigation_goals[0].xy_tolerance_m
        assert min(math.dist(mock.pose[:2], p) for p in route) > reach - tolerance
    # The blocked robot retried only after the robots making way had stopped.
    retry = max(stamp for m in h.mocks for stamp, rid in m.rescue_starts if rid == blocked)
    assert all(m.yield_ends and max(m.yield_ends) <= retry for m in moved)
    assert [a.task_id for a in h.assignments] == [h.tasks['T2'].task_id]
    events = (Path(h.coordinator.mission.journal.directory) / 'events.jsonl').read_text()
    yields = [e for e in map(json.loads, events.splitlines()) if e['type'] == 'YIELD']
    assert sorted(e['robot_id'] for e in yields) == sorted(m.robot_id for m in moved)
    assert {e['for_robot_id'] for e in yields} == {blocked}


# robot_1 starts at (0.5, 0.5): 0.09 m from the zone, past the 0.08 m arrival tolerance but
# well inside the 0.15 m zone, as after a relocalization at the Task 2B start.
@pytest.mark.parametrize('mission_harness', [{'targets': ['T2'], 'zones': {'T2': [(0.59, 0.5)]}}],
                         indirect=True)
def test_robot_parked_just_past_the_arrival_tolerance_holds_in_place(mission_harness):
    h = mission_harness
    # T2's zone is beside robot_1's start: dispatch only once both robots' states are in,
    # or a slow machine hands T2 to robot_2, the only robot the coordinator knows yet.
    assert wait_for(lambda: all(m.get_parameter('robot_id').value in h.coordinator.raw_states
                                for m in h.mocks))
    h.submit([('T2', [])])
    assert wait_for(lambda: h.holding('T2'))
    robot = h.mocks[0]
    assert list(h.tasks['T2'].assigned_robot_ids) == ['robot_1']
    rules = h.coordinator.mission.rules
    assert rules.arrival < 0.09 <= rules.tolerance - mission_execution.PARKED_MARGIN_M
    assert robot.rescue_goals[0].arrival_xy_tolerance_m == pytest.approx(
        rules.tolerance - mission_execution.PARKED_MARGIN_M)
    assert robot.pose[:2] == pytest.approx([0.5, 0.5])
    h.outcome('T2')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


def test_blocked_robot_without_a_map_moves_no_peer(mission_harness):
    h = mission_harness
    for robot in h.mocks:
        robot.rescue_failures['T2'] = ['Nav2 status 6 error 208']
    h.submit([('T2', [])])
    assert wait_for(lambda: h.holding('T2'), timeout=12)
    assert not any(m.navigation_goals for m in h.mocks)
    h.outcome('T2')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


def test_blocked_cooperative_robot_lets_its_waiting_partner_leave_first(mission_harness):
    h = mission_harness
    failures = {'TC1': ['Nav2 status 6 error 208']}
    for robot in h.mocks:
        robot.rescue_failures = failures    # shared: only the first departure fails
    h.submit([('TC1', [])])
    assert wait_for(lambda: h.holding('TC1'), timeout=12)
    starts = sorted(s for m in h.mocks for s in m.rescue_starts)
    assert [rid for _, rid in starts][:3] == [starts[0][1], starts[1][1], starts[0][1]]
    assert starts[1][1] != starts[0][1]
    # The partner is not blocked, so it leaves at once instead of after the retry wait.
    assert starts[1][0] - starts[0][0] < mission_execution.BLOCKED_RETRY_S
    assert any(e.event_type == RescueEvent.EVENT_BLOCKED for e in h.verifier_events)
    assert [a.task_id for a in h.assignments] == [h.tasks['TC1'].task_id]
    h.outcome('TC1')
    h.wait_state(MissionExecutionState.STATE_COMPLETED)
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'robot_count': 1, 'step_retries': 0}],
                         indirect=True)
@pytest.mark.parametrize(('detail', 'terminal_state'), [
    ('Nav2 status 6 error 208', ExecuteRescueTask.Result.TERMINAL_FAILED),
    ('blocked: collision monitor stopped the robot', ExecuteRescueTask.Result.TERMINAL_BLOCKED),
])
def test_navigation_failure_without_peer_is_terminal(mission_harness, detail, terminal_state):
    h = mission_harness
    h.mocks[0].rescue_failures['T2'] = [detail]
    h.mocks[0].rescue_failure_state = terminal_state
    h.submit([('T2', []), ('T1', ['T2'])])
    steps = h.wait_state(MissionExecutionState.STATE_FAILED).steps
    assert [(s.state, s.reason.code) for s in steps] == [
        (MissionStepState.STATE_FAILED, TaskReason.NAVIGATION_FAILED),
        (MissionStepState.STATE_BLOCKED, TaskReason.DEPENDENCY_FAILED),
    ]
    assert not any(e.event_type == RescueEvent.EVENT_BLOCKED for e in h.verifier_events)
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'robot_count': 1, 'backoff': 0.2}],
                         indirect=True)
def test_failed_task2b_step_is_retried_and_the_mission_completes(mission_harness):
    # robot_1 fails T2 once (stuck, no peer to wait for): the step goes back to READY and
    # is dispatched again instead of failing the mission and blocking T1.
    h = mission_harness
    h.mocks[0].rescue_failures['T2'] = ['Nav2 status 6 error 208']
    h.submit([('T2', []), ('T1', ['T2'])])
    assert wait_for(lambda: len(h.mocks[0].rescue_goals) == 2 and h.holding('T2'), timeout=8)
    assert any(s.state == MissionStepState.STATE_IN_PROGRESS for s in h.states[-1].steps)
    assert any(e.event_type == RescueEvent.EVENT_FAILED for e in h.verifier_events)
    h.outcome('T2')
    assert wait_for(lambda: h.holding('T1'), timeout=8)
    h.outcome('T1')
    steps = h.wait_state(MissionExecutionState.STATE_COMPLETED).steps
    assert all(s.state == MissionStepState.STATE_COMPLETED for s in steps)
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [
    {'robot_count': 1, 'backoff': 0.2, 'step_retries': 1}], indirect=True)
def test_task2b_step_fails_once_its_retries_are_used(mission_harness):
    h = mission_harness
    h.mocks[0].rescue_failures['T2'] = ['Nav2 status 6 error 208'] * 2
    h.submit([('T2', []), ('T1', ['T2'])])
    steps = h.wait_state(MissionExecutionState.STATE_FAILED).steps
    assert [(s.state, s.reason.code) for s in steps] == [
        (MissionStepState.STATE_FAILED, TaskReason.NAVIGATION_FAILED),
        (MissionStepState.STATE_BLOCKED, TaskReason.DEPENDENCY_FAILED),
    ]
    assert [g.target_id for g in h.mocks[0].rescue_goals] == ['T2', 'T2']
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [
    {'inject': False, 'accept_freeze': True, 'backoff': 0.2},
], indirect=True)
def test_task2a_requests_freeze_after_partial_failure_and_releases(mission_harness):
    h = mission_harness
    attempts = h.coordinator.config.settings.max_attempts + mission_execution.NAVIGATION_RETRIES
    for robot in h.mocks:
        robot.rescue_failures['T2'] = ['fixture hard failure'] * attempts
    h.phase = CompetitionState.PHASE_TASK2A
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: h.phase == CompetitionState.PHASE_FROZEN, timeout=20)
    failed = [e for e in h.verifier_events
              if e.event_type == RescueEvent.EVENT_FAILED and e.target_id == 'T2']
    assert len(failed) == attempts
    assert any(s['status'] == 'TASK2A_FAILED' and s['failed_targets'] == ['T2']
               and set(s['completed_targets']) == {'T1', 'T3', 'TC1'} for s in h.rescue_status)
    assert 'failed targets: T2' in h.finish_requests[-1].reason
    h.wait_released()


def test_task2a_cancellation_does_not_consume_failure_budget(mission_harness):
    h = mission_harness
    h.phase = CompetitionState.PHASE_TASK2A
    h.phase_sequence += 1
    h._publish_phase()
    assert wait_for(lambda: any(m.active_goal for m in h.mocks))
    h.phase = CompetitionState.PHASE_FROZEN
    h.phase_sequence += 1
    h._publish_phase()
    h.wait_released()
    assert wait_for(lambda: any(e.event_type == RescueEvent.EVENT_CANCELLED
                                for e in h.verifier_events))
    snapshot = h.coordinator.mission.journal.read_snapshot()
    assert not snapshot['basic_failures'] and not snapshot['basic_failed']


@pytest.mark.parametrize('mission_harness', [{'inject': False, 'robot_count': 4}],
                         indirect=True)
def test_frozen_targets_use_real_dwell_and_rescore_in_task2b(mission_harness):
    h = mission_harness
    h.phase = CompetitionState.PHASE_TASK2A
    h.phase_sequence += 1
    h._publish_phase()
    ids = {'T1', 'T2', 'T3', 'TC1'}

    def completions(stage):
        return {e.target_id: e for e in h.verifier_events
                if e.event_type == RescueEvent.EVENT_COMPLETED and e.scoring_stage == stage}

    assert wait_for(lambda: len(h.assignments) >= 2, timeout=10)
    first, second = h.assignments[:2]
    assert set(first.assigned_robot_ids).isdisjoint(second.assigned_robot_ids)
    stage_a = RescueEvent.STAGE_TASK2A
    # Development dwell is the rulebook's 10 s: four targets need two rounds of four robots.
    assert wait_for(lambda: set(completions(stage_a)) == ids, timeout=40)
    assert all(e.dwell_elapsed.sec >= 3 and not e.mission_id
               for e in completions(stage_a).values())
    h.wait_released()
    assert not h.states

    h.phase = CompetitionState.PHASE_TASK2B
    h.phase_sequence += 1
    h._publish_phase()
    h.start_upstream()
    rulebook = (REPO / 'docs/reference/Edge_AI_Robotics_Challenge_Rulebook_V0.md').read_text()
    instruction = re.search(r'Example instruction: “(.*?)”', rulebook).group(1)
    intake = h.submit_instruction(instruction)
    assert intake.outcome == MissionIntakeResult.OUTCOME_ACCEPTED
    # Three dependent stages (T2, then T1 and T3, then TC1) of 10 s dwell each.
    terminal = h.wait_state(MissionExecutionState.STATE_COMPLETED, timeout=60)
    assert terminal.mission_id == intake.mission_id
    h.wait_released()
    stage_b = RescueEvent.STAGE_TASK2B
    assert set(completions(stage_b)) == ids
    for tid, event in completions(stage_b).items():
        before = completions(stage_a)[tid]
        assert event.dwell_elapsed.sec >= 3
        assert event.event_id != before.event_id and event.task_id != before.task_id
        assert event.mission_id == intake.mission_id


def stamp_s(state):
    return state.header.stamp.sec + state.header.stamp.nanosec * 1e-9


def start_task2a(h):
    h.phase = CompetitionState.PHASE_TASK2A
    h.phase_sequence += 1
    h._publish_phase()


def task2a_events(h, event_type):
    return [e for e in h.verifier_events
            if e.scoring_stage == RescueEvent.STAGE_TASK2A and e.event_type == event_type]


@pytest.mark.parametrize('mission_harness', [{'inject': False}], indirect=True)
def test_cooperative_robots_enter_one_after_another(mission_harness):
    h = mission_harness
    start_task2a(h)
    seen = {}

    def watch():
        task = h.tasks.get('TC1')
        if task is not None:
            for rid in task.assigned_robot_ids:
                state = h.coordinator.raw_states.get(rid)
                if state is not None and state.active_task_id == task.task_id:
                    seen.setdefault((rid, 'active'), stamp_s(state))
                    if state.mode == RobotState.MODE_HOLDING:
                        seen.setdefault((rid, 'holding'), stamp_s(state))
        return any(e.target_id == 'TC1' for e in task2a_events(h, RescueEvent.EVENT_COMPLETED))

    assert wait_for(watch, timeout=30)
    first, second = sorted(h.tasks['TC1'].assigned_robot_ids,
                           key=lambda rid: seen[(rid, 'active')])
    # The partner leaves only after the first robot has held its slot for holding_stable_s.
    stable = h.coordinator.config.settings.holding_stable_s
    assert seen[(second, 'active')] >= seen[(first, 'holding')] + stable - 0.05
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'inject': False, 'backoff': 0.2}], indirect=True)
def test_blocked_target_is_retried_then_task2a_freezes_without_it(
        mission_harness, monkeypatch):
    # The fixture models a blocked region, independent of the other robot.
    monkeypatch.setattr(mission_execution.MissionExecution, '_near_route', lambda *args: False)
    h = mission_harness
    x, y = 1.3, 2.48   # T1's rescue zone in the fixture
    for mock in h.mocks:
        mock.blocked_region = [(x - 0.3, y - 0.3), (x + 0.3, y - 0.3),
                               (x + 0.3, y + 0.3), (x - 0.3, y + 0.3)]
    start_task2a(h)
    assert wait_for(lambda: h.finish_requests, timeout=60)
    request = h.finish_requests[0]
    assert request.requested_phase == CompetitionState.PHASE_FROZEN
    assert 'T1' in request.reason
    attempts = [e for e in task2a_events(h, RescueEvent.EVENT_ASSIGNED) if e.target_id == 'T1']
    assert len(attempts) == (h.coordinator.config.settings.max_attempts
                             + mission_execution.NAVIGATION_RETRIES)
    completed = {e.target_id for e in task2a_events(h, RescueEvent.EVENT_COMPLETED)}
    assert completed == {'T2', 'T3', 'TC1'}
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'inject': False, 'backoff': 0.2, 'targets': ['T1']}],
                         indirect=True)
def test_retry_prefers_a_robot_that_did_not_just_fail(
        mission_harness, monkeypatch):
    # The fixture models a blocked region, independent of the other robot.
    monkeypatch.setattr(mission_execution.MissionExecution, '_near_route', lambda *args: False)
    h = mission_harness
    x, y = 1.3, 2.48   # T1's rescue zone; robot_2 starts closest to it but gets stuck
    h.mocks[1].blocked_region = [(x - 0.3, y - 0.3), (x + 0.3, y - 0.3),
                                 (x + 0.3, y + 0.3), (x - 0.3, y + 0.3)]
    h.mocks[1].linear_speed = 0.1   # reports the block on its way, not from inside the slot
    start_task2a(h)
    assert wait_for(lambda: any(
        e.target_id == 'T1' for e in task2a_events(h, RescueEvent.EVENT_COMPLETED)), timeout=40)
    done = next(e for e in task2a_events(h, RescueEvent.EVENT_COMPLETED) if e.target_id == 'T1')
    assert list(done.robot_ids) == ['robot_1']
    failed = [e for e in task2a_events(h, RescueEvent.EVENT_FAILED) if e.target_id == 'T1']
    assert [list(e.robot_ids) for e in failed] == [['robot_2']]
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'inject': False, 'targets': ['TC1']}],
                         indirect=True)
def test_robot_parked_on_a_zone_keeps_it(mission_harness):
    h = mission_harness
    # robot_1 still holds TC1's zone 0 from an earlier rescue. robot_2 is nearer zone 0 than
    # zone 1, but moving robot_1 sideways to zone 1 is the harder manoeuvre.
    h.mocks[0].pose[:] = [3.4, 0.1, 0.0]
    h.mocks[1].pose[:] = [2.5, 0.1, 0.0]
    assert wait_for(lambda: all(
        (state := h.coordinator.raw_states.get(rid)) is not None
        and math.dist((state.pose.pose.position.x, state.pose.pose.position.y), expected) < 0.01
        for rid, expected in (('robot_1', (3.4, 0.1)), ('robot_2', (2.5, 0.1)))))
    start_task2a(h)
    first_active = {}

    def watch():
        task = h.tasks.get('TC1')
        if task is not None:
            for rid in task.assigned_robot_ids:
                state = h.coordinator.raw_states.get(rid)
                if state is not None and state.active_task_id == task.task_id:
                    first_active.setdefault(rid, stamp_s(state))
        return any(e.target_id == 'TC1' for e in task2a_events(h, RescueEvent.EVENT_COMPLETED))

    assert wait_for(watch, timeout=20)
    assert list(h.tasks['TC1'].assigned_robot_ids) == ['robot_1', 'robot_2']
    assert first_active['robot_1'] < first_active['robot_2']
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'inject': False, 'targets': ['TC1']}],
                         indirect=True)
def test_follower_without_a_clear_stop_releases_the_assignment(mission_harness, monkeypatch):
    h = mission_harness
    monkeypatch.setattr(mission_execution, 'BLOCKED_WINDOW_S', 1.0)
    execution = h.coordinator.mission
    original = execution._departure_pose

    def no_room_for_the_follower(assignment, index, robot, peers):
        return None if assignment.goals else original(assignment, index, robot, peers)

    monkeypatch.setattr(execution, '_departure_pose', no_room_for_the_follower)
    start_task2a(h)
    assert wait_for(lambda: any(
        e.target_id == 'TC1' and 'no clear stopping point' in e.reason.detail
        for e in task2a_events(h, RescueEvent.EVENT_FAILED)), timeout=15)
    h.wait_released()


@pytest.mark.parametrize('mission_harness', [{'inject': False}], indirect=True)
def test_restart_cancels_exact_goal_and_aborts_cached_plan(mission_harness):
    h = mission_harness
    h.submit([('T2', []), ('T1', ['T2'])])
    assert wait_for(lambda: h.holding('T2'), timeout=8)
    original_task = h.tasks['T2'].task_id
    h.restart_coordinator()
    state = h.wait_state(MissionExecutionState.STATE_ABORTED)
    assert state.reason.code == TaskReason.SAFETY_STOP
    assert [s.state for s in state.steps] == [MissionStepState.STATE_CANCELLED] * 2
    h.wait_released()
    assert [task.task_id for task in h.assignments] == [original_task]


@pytest.mark.parametrize('mission_harness', [{'timeout': 12, 'step_retries': 0}],
                         indirect=True)
def test_verifier_failure_keeps_independent_branch_active(mission_harness):
    h = mission_harness
    h.submit([('T2', []), ('T1', []), ('T3', ['T2'])])
    assert wait_for(lambda: h.holding('T2') and h.holding('T1'), timeout=8)
    h.outcome('T2', RescueEvent.EVENT_FAILED, reason=TaskReason(code=TaskReason.ZONE_EXITED))
    assert wait_for(lambda: any(step.state == MissionStepState.STATE_BLOCKED
                                for step in h.states[-1].steps))
    assert h.states[-1].state == MissionExecutionState.STATE_EXECUTING
    h.outcome('T1')
    steps = {s.target_id: s for s in h.wait_state(MissionExecutionState.STATE_FAILED).steps}
    assert steps['T2'].reason.code == TaskReason.ZONE_EXITED
    assert steps['T3'].reason.code == TaskReason.DEPENDENCY_FAILED
    assert steps['T1'].state == MissionStepState.STATE_COMPLETED
    assert 'T3' not in h.tasks
    h.wait_released()


@pytest.mark.parametrize('reason', [TaskReason.SAFETY_STOP, TaskReason.PHASE_CHANGED])
def test_interrupt_aborts_mission_and_releases_robot(mission_harness, reason):
    h = mission_harness
    h.submit([('T2', []), ('T1', ['T2'])])
    assert wait_for(lambda: h.holding('T2'), timeout=8)
    if reason == TaskReason.SAFETY_STOP:
        h.estop_pub.publish(EmergencyStop(run_id=h.context['run_id'], active=True, generation=1))
    else:
        h.phase = CompetitionState.PHASE_FROZEN
        h.phase_sequence += 1
        h._publish_phase()
    state = h.wait_state(MissionExecutionState.STATE_ABORTED)
    assert state.reason.code == reason
    assert all(s.state == MissionStepState.STATE_CANCELLED for s in state.steps)
    assert set(h.tasks) == {'T2'}
    h.wait_released()
