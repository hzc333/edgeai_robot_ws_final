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

"""Exercise the public system_manager ROS services with mock robot acknowledgements."""

import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

from edgeai_common.config import load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_exploration.ros_grid import from_message
from edgeai_robot_interfaces.msg import (
    CompetitionState, MissionIntakeResult, MissionPlan, MissionStep, RescueEvent, Target,
    TargetArray,
)
from edgeai_robot_interfaces.srv import FinalizeTask1, RequestReset, SetCompetitionPhase
from edgeai_system_manager.event_logger import EventLogger
from edgeai_system_manager.manager import SystemManager
from edgeai_system_tests.mocks.mock_robot_agent import MockRobotAgent
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

ROOT = Path(__file__).resolve().parents[3]
RUN = 'run-20261031T120000Z-12345678'


def wait(predicate, seconds=5):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('timed out')


@pytest.fixture
def rig(tmp_path, request):
    rclpy.init()
    params = [Parameter('run_id', value=RUN), Parameter('runs_root', value=str(tmp_path)),
              Parameter('config_dir', value=str(ROOT / 'config')),
              Parameter('run_mode', value=getattr(request, 'param', 'development'))]
    manager = SystemManager(parameter_overrides=params)
    logger = EventLogger(parameter_overrides=[
        Parameter('run_directory', value=str(tmp_path / RUN)),
        Parameter('config_dir', value=str(ROOT / 'config'))])
    robot = MockRobotAgent(namespace='/robot_1', parameter_overrides=[
        Parameter('config_dir', value=str(ROOT / 'config'))])
    harness = Node('manager_ros_test_harness')
    qos = qos_from_contract(load_runtime_contract(ROOT / 'config'), 'snapshot')
    metadata = {'run_id': RUN, 'map_id': 'map-12345678', 'revision': 1,
                'frozen': False, 'has_map': True, 'slam_running': True}
    meta_pub = harness.create_publisher(String, '/edge/map_metadata', qos)
    map_pub = harness.create_publisher(OccupancyGrid, '/map', qos)
    targets_pub = harness.create_publisher(TargetArray, '/edge/targets', qos)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 3, 3, 0.1
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 9

    def publish():
        meta_pub.publish(String(data=json.dumps(metadata)))
        map_pub.publish(grid)

    def freeze(request, response):
        metadata.update(frozen=True, revision=2, slam_running=False)
        manager.store.write('system/map_snapshot.json', {
            **metadata, 'grid': asdict(from_message(grid))})
        publish()
        response.success = True
        response.message = json.dumps(metadata)
        return response

    def replace(request, response):
        replacement = manager.store.read('system/map_replacement.json')
        grid.info.width, grid.info.height = replacement['width'], replacement['height']
        grid.info.resolution = replacement['resolution']
        grid.data = replacement['data']
        metadata.update(revision=metadata['revision'] + 1)
        publish()
        response.success = True
        response.message = json.dumps(metadata)
        return response

    harness.create_timer(0.1, publish)
    harness.create_service(Trigger, '/edge/map_manager/freeze', freeze)
    harness.create_service(Trigger, '/edge/map_manager/replace', replace)
    executor = MultiThreadedExecutor(num_threads=8)
    for node in (manager, logger, robot, harness):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    wait(lambda: manager.robot_states and manager.metadata and manager.grid
         and manager.logger_status is not None)
    try:
        yield manager, logger, robot, harness, targets_pub
    finally:
        executor.shutdown(timeout_sec=5)
        thread.join(timeout=5)
        for node in (harness, robot, logger, manager):
            node.destroy_node()
        rclpy.shutdown()


def call(harness, service, name, request):
    client = harness.create_client(service, name)
    assert client.wait_for_service(timeout_sec=3)
    future = client.call_async(request)
    wait(future.done, 10)
    result = future.result()
    harness.destroy_client(client)
    return result


def phase(harness, destination, requester=1, run=RUN):
    request = SetCompetitionPhase.Request()
    request.run_id, request.requested_phase, request.requester_type = run, destination, requester
    request.requester_node = '/manager_ros_test_harness'
    request.reason = 'integration test'
    return call(harness, SetCompetitionPhase, '/competition/set_phase', request)


def test_public_phase_permissions_safe_ack_and_event_persistence(rig):
    manager, logger, _, harness, _ = rig
    assert not phase(harness, 1, requester=2).accepted
    assert not phase(harness, 1, run='wrong').accepted
    assert phase(harness, 1).accepted
    sequence = manager.policy.state.sequence
    assert phase(harness, 1).phase_sequence == sequence
    assert phase(harness, 2, requester=2).accepted
    assert manager.safe()
    assert manager.metadata[0]['frozen']
    wait(lambda: any(e['category'] == 'phase' and e['payload']['to_phase'] == 'handover'
                     for e in logger.journal.ids.values()))
    assert manager.store.read('system/state.json')['policy']['phase'] == 2


def test_finalize_requires_frozen_target_versions_and_is_idempotent(rig):
    manager, _, _, harness, publisher = rig
    assert phase(harness, 1).accepted
    assert phase(harness, 2).accepted
    request = FinalizeTask1.Request()
    request.run_id, request.map_id = RUN, 'map-12345678'
    request.expected_map_revision = 2
    response = call(harness, FinalizeTask1, '/edge/finalize_task1', request)
    assert not response.success
    targets = TargetArray()
    targets.header.frame_id, targets.run_id = 'map', RUN
    targets.map_id, targets.map_revision, targets.task1_frozen = 'map-12345678', 2, True
    publisher.publish(targets)
    wait(lambda: manager.targets is not None)
    response = call(harness, FinalizeTask1, '/edge/finalize_task1', request)
    assert response.success, response.message
    # Stage 1 submission next to the map: every robot of the run, unavailable until it reports.
    robots = manager.store.path('task1/robots.csv').read_text().splitlines()
    assert robots[0] == 'robot_id,x_m,y_m,yaw_rad,status'
    assert [row.split(',')[0] for row in robots[1:]] == manager.robots
    assert manager.store.path('task1/targets.csv').read_text().startswith('target_id,marker_id')
    again = call(harness, FinalizeTask1, '/edge/finalize_task1', request)
    assert again.success
    request.expected_map_revision = 1
    assert not call(harness, FinalizeTask1, '/edge/finalize_task1', request).success
    assert phase(harness, 3).accepted
    assert manager.handover_ready
    frozen_manifest = manager.store.read('manifest.json')
    reset = RequestReset.Request()
    reset.run_id, reset.action, reset.approved_by = RUN, 1, 'test-operator'
    assert call(harness, RequestReset, '/competition/request_reset', reset).accepted
    assert manager.policy.state.phase == 7
    reset.action = 2
    response = call(harness, RequestReset, '/competition/request_reset', reset)
    assert response.accepted, response.message
    assert manager.policy.state.phase == 4
    assert not manager.policy.state.resetting_robot_ids
    assert manager.store.read('manifest.json') == frozen_manifest
    assert phase(harness, 3).accepted


def test_target_recovery_adds_a_revision_after_finalize_only(rig):
    manager, _, _, harness, publisher = rig
    recovery = manager.store.path('recovery')

    def apply(table):
        recovery.mkdir(exist_ok=True)
        (recovery / 'incoming.csv').write_text(table)
        (recovery / 'incoming.json').write_text(json.dumps({'approved_by': 'organizer'}))
        return call(harness, Trigger, '/edge/apply_recovery_targets', Trigger.Request())

    table = 'target_id,marker_id,type,x_m,y_m,yaw_rad\nT9,9,cooperative,2.0,3.0,1.57\n'
    assert phase(harness, 1).accepted
    assert not apply(table).success                     # Task 1 still running
    assert phase(harness, 2).accepted
    targets = TargetArray()
    targets.header.frame_id, targets.run_id = 'map', RUN
    targets.map_id, targets.map_revision, targets.task1_frozen = 'map-12345678', 2, True
    publisher.publish(targets)
    wait(lambda: manager.targets is not None)
    request = FinalizeTask1.Request()
    request.run_id, request.map_id = RUN, 'map-12345678'
    request.expected_map_revision = 2
    assert call(harness, FinalizeTask1, '/edge/finalize_task1', request).success
    task1 = manager.store.path('task1/targets.json').read_bytes()
    response = apply(table)
    assert response.success, response.message
    recovered = manager.store.read('recovery/targets.json')
    assert recovered['revision'] == targets.revision + 1 == manager.recovered_revision
    assert [t['target_id'] for t in recovered['targets']] == ['T9']
    assert len(recovered['targets'][0]['rescue_zones']) == 2
    assert manager.store.path('task1/targets.json').read_bytes() == task1    # untouched
    assert not (recovery / 'incoming.csv').exists()
    assert (recovery / f'input-r{recovered["revision"]}.csv').read_text() == table
    assert any(e['category'] == 'target' and e['event_type'] == 'recovery_import'
               for e in manager.control_events)
    states = []
    harness.create_subscription(CompetitionState, '/competition/state', states.append,
                                qos_from_contract(load_runtime_contract(), 'control_state'))
    wait(lambda: states and states[-1].target_revision == recovered['revision'])
    assert not apply('target_id,marker_id,type,x_m,y_m\nT8,9,normal,1,1\n').success  # marker 9
    assert phase(harness, 3).accepted
    assert not apply(table).success                     # Stage 2 started


def test_map_recovery_serves_a_new_map_revision_after_finalize_only(rig, tmp_path):
    manager, _, _, harness, publisher = rig
    recovery = manager.store.path('recovery')
    source = tmp_path / 'organizer'
    source.mkdir()
    (source / 'reference.pgm').write_bytes(b'P5\n4 2\n255\n' + bytes([254] * 4 + [0] * 4))
    (source / 'reference.yaml').write_text(
        'image: reference.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')

    def apply():
        incoming = recovery / 'incoming_map'
        incoming.mkdir(parents=True, exist_ok=True)
        for name in ('reference.yaml', 'reference.pgm'):
            (incoming / name).write_bytes((source / name).read_bytes())
        (recovery / 'incoming_map.json').write_text(json.dumps(
            {'approved_by': 'organizer', 'yaml': 'reference.yaml'}))
        return call(harness, Trigger, '/edge/apply_recovery_map', Trigger.Request())

    assert phase(harness, 1).accepted
    assert not apply().success                          # Task 1 still running
    assert phase(harness, 2).accepted
    targets = TargetArray()
    targets.header.frame_id, targets.run_id = 'map', RUN
    targets.map_id, targets.map_revision, targets.task1_frozen = 'map-12345678', 2, True
    publisher.publish(targets)
    wait(lambda: manager.targets is not None)
    request = FinalizeTask1.Request()
    request.run_id, request.map_id = RUN, 'map-12345678'
    request.expected_map_revision = 2
    assert call(harness, FinalizeTask1, '/edge/finalize_task1', request).success
    task1 = manager.store.path('task1/map.pgm').read_bytes()
    sequence = manager.policy.state.sequence
    response = apply()
    assert response.success, response.message
    recovered = manager.store.read('recovery/targets.json')
    assert recovered['map']['revision'] == 3 and recovered['map']['yaml'] == 'recovery/map-r3.yaml'
    assert (recovered['map']['width_cells'], recovered['map']['height_cells']) == (4, 2)
    assert recovered['revision'] == targets.revision + 1 == manager.recovered_revision
    assert manager.store.path('task1/map.pgm').read_bytes() == task1       # untouched
    assert (recovery / 'input-map-r3/reference.pgm').is_file()
    assert not (recovery / 'incoming_map').exists()
    served = yaml.safe_load(manager.store.path('recovery/map-r3.yaml').read_text())
    assert served['image'] == 'map-r3.pgm'
    assert any(e['category'] == 'map' and e['event_type'] == 'recovery_import'
               for e in manager.control_events)
    # The new map identity reaches the competition state with the matching target revision.
    states = []
    harness.create_subscription(CompetitionState, '/competition/state', states.append,
                                qos_from_contract(load_runtime_contract(), 'control_state'))
    wait(lambda: states and states[-1].map_revision == 3
         and states[-1].target_revision == recovered['revision'])
    assert manager.policy.state.sequence > sequence
    assert phase(harness, 3).accepted
    assert not apply().success                          # Stage 2 started


def frozen_after_task2a(manager, harness, publisher):
    assert phase(harness, 1).accepted
    assert phase(harness, 2).accepted
    targets = TargetArray()
    targets.header.frame_id, targets.run_id = 'map', RUN
    targets.map_id, targets.map_revision, targets.task1_frozen = 'map-12345678', 2, True
    publisher.publish(targets)
    wait(lambda: manager.targets is not None)
    request = FinalizeTask1.Request()
    request.run_id, request.map_id = RUN, 'map-12345678'
    request.expected_map_revision = 2
    assert call(harness, FinalizeTask1, '/edge/finalize_task1', request).success
    assert phase(harness, 3).accepted
    assert phase(harness, 4).accepted


def drive_mock(manager, robot, pose):
    """Put the mock where Task 2A left it and wait until the manager sees that."""
    with robot.lock:
        robot.pose = list(pose)
    wait(lambda: abs(manager.robot_states['robot_1'][0].pose.pose.position.x - pose[0]) < 1e-6)


def test_operator_cli_finalizes_matching_snapshot_and_audits_finish(rig, tmp_path):
    manager, _, _, _, publisher = rig

    def operator(command):
        result = subprocess.run(
            [sys.executable, 'tools/competition_operator.py', command,
             '--run-id', RUN, '--runs-root', str(tmp_path)],
            cwd=ROOT, capture_output=True, text=True, timeout=20)
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)

    assert operator('status')['phase'] == 0
    assert operator('start')['phase'] == 1
    assert operator('handover')['phase'] == 2
    targets = TargetArray()
    targets.header.frame_id, targets.run_id = 'map', RUN
    targets.map_id, targets.map_revision = 'map-12345678', 2
    targets.revision, targets.task1_frozen = 7, True
    publisher.publish(targets)
    assert operator('finalize')['targets'].endswith('task1/targets.json')
    assert manager.store.read('manifest.json')['task1'] is not None
    assert operator('task2a')['phase'] == 3
    assert operator('freeze')['phase'] == 4
    assert operator('task2b')['phase'] == 5
    assert operator('finish')['audit']['task1_frozen']


def test_task2b_relocalizes_a_robot_that_stayed_from_its_estimate(rig):
    manager, _, robot, harness, publisher = rig
    # A Task 2A start pose must not pull the robot back to the start area.
    manager.start_pose_ids = {'robot_1': 'midterm_robot_1'}
    frozen_after_task2a(manager, harness, publisher)
    drive_mock(manager, robot, [2.0, 1.5, 0.3])
    response = phase(harness, 5)
    assert response.accepted, response.message
    assert robot.pose == pytest.approx([2.0, 1.5, 0.3])


def test_task2b_relocalizes_a_repositioned_robot_at_its_task2b_pose(rig):
    manager, _, robot, harness, publisher = rig
    manager.task2b_start_pose_ids = {'robot_1': 'task2b_robot_1'}
    frozen_after_task2a(manager, harness, publisher)
    drive_mock(manager, robot, [2.0, 1.5, 0.3])
    response = phase(harness, 5)
    assert response.accepted, response.message
    pose = manager.resolved.require('localization.task2b_start_poses')['task2b_robot_1']
    assert robot.pose == pytest.approx([pose['x'], pose['y'], pose['yaw']])


def test_short_link_loss_is_tolerated_but_a_long_one_stops_the_run(rig):
    manager, _, _, harness, _ = rig
    assert phase(harness, 1).accepted

    class Frozen(dict):
        """Robot states that the subscription can no longer refresh (the link is down)."""

        def __setitem__(self, key, value):
            pass
    message = manager.robot_states['robot_1'][0]
    grace = manager.contract['timeouts_s']['link_loss_grace_s']
    manager.robot_states = Frozen(robot_1=(message, time.monotonic() - 3.0))
    manager.watch()
    assert manager.policy.state.phase == 1 and manager.link_degraded
    manager.robot_states = Frozen(robot_1=(message, time.monotonic() - 2.0 - grace))
    manager.watch()
    assert manager.policy.state.phase == 7


def test_handover_freeze_is_retried_after_missing_safe_acknowledgements(rig):
    manager, _, _, harness, _ = rig
    assert phase(harness, 1).accepted
    # Entered HANDOVER (e.g. at the Task 1 time limit) but the freeze was skipped because
    # a robot had not acknowledged the safe phase in time.
    manager.change(2, 'system', 'time_limit')
    assert not manager.metadata[0].get('frozen')
    wait(manager.safe)
    manager.watch()
    wait(lambda: manager.metadata[0].get('frozen'))
    assert manager.policy.state.phase == 2


def test_estop_preempts_busy_operation_and_never_auto_resumes(rig):
    manager, _, _, harness, _ = rig
    assert phase(harness, 1).accepted
    manager.operation.acquire()
    try:
        response = phase(harness, 7, requester=2)
        assert response.accepted
        assert manager.policy.state.phase == 7
    finally:
        manager.operation.release()
    assert not phase(harness, 1).accepted
    assert phase(harness, 4).accepted
    assert manager.policy.state.phase == 4
    assert phase(harness, 1).accepted


def test_reset_begin_stops_and_abort_leaves_estop(rig):
    manager, logger, _, harness, _ = rig
    assert phase(harness, 1).accepted
    request = RequestReset.Request()
    request.run_id, request.action, request.approved_by = RUN, 1, 'test-operator'
    response = call(harness, RequestReset, '/competition/request_reset', request)
    assert response.accepted, response.message
    assert manager.policy.state.phase == 7
    assert manager.policy.state.reset_count == 1
    assert call(harness, RequestReset, '/competition/request_reset', request).reset_count == 1
    request.action = 3
    assert call(harness, RequestReset, '/competition/request_reset', request).accepted
    assert manager.policy.state.phase == 7
    wait(lambda: any(e['category'] == 'reset' for e in logger.journal.ids.values()))


@pytest.mark.parametrize('rig', ['competition'], indirect=True)
def test_competition_missing_official_parameters_blocks_motion(rig):
    manager, _, _, harness, _ = rig
    response = phase(harness, 1)
    assert not response.accepted
    assert 'OFFICIAL_PARAMETER_MISSING' in response.message
    assert manager.policy.state.phase == 0


def test_finished_seals_journal_and_registers_hashes(rig):
    manager, logger, _, harness, _ = rig
    assert phase(harness, 1).accepted
    assert phase(harness, 7).accepted
    assert phase(harness, 4).accepted
    assert phase(harness, 6).accepted
    assert logger.sealed
    manifest = manager.store.read('manifest.json')
    assert any(entry['path'] == 'events.jsonl' for entry in manifest['files'])
    size = logger.journal.path.stat().st_size
    time.sleep(0.3)
    assert logger.journal.path.stat().st_size == size
    final_state = manager.store.read('system/final_state.json')
    assert final_state['policy']['phase'] == 6
    assert phase(harness, 7).accepted
    assert manager.store.read('system/state.json')['policy']['phase'] == 7
    assert manager.store.read('system/final_state.json') == final_state
    manager.transaction.verify(manager.store.read('manifest.json'))
    assert phase(harness, 6).accepted
    assert manager.store.read('system/final_state.json') == final_state
    manager.transaction.verify(manager.store.read('manifest.json'))


def test_task_timer_is_not_reset_by_estop_resume(rig):
    manager, _, _, harness, _ = rig
    assert phase(harness, 1).accepted
    time.sleep(0.1)
    assert phase(harness, 7).accepted
    assert manager.elapsed_by_phase['1'] > 0
    accumulated = manager.elapsed_by_phase['1']
    assert phase(harness, 4).accepted
    assert phase(harness, 1).accepted
    assert manager.elapsed_by_phase['1'] == accumulated


def mission_fixture():
    plan = MissionPlan()
    plan.run_id, plan.mission_id, plan.map_id = RUN, 'mission-aabbccdd', 'map-12345678'
    plan.map_revision, plan.target_revision = 2, 1
    plan.original_instruction = '救援 T1。'
    plan.model_name, plan.model_version, plan.prompt_version = 'fixture', 'v1', 'v1'
    plan.valid = True
    step = MissionStep()
    step.step_id, step.target_id, step.action_type = 'step-t1', 'T1', 1
    plan.steps = [step]
    intake = MissionIntakeResult()
    intake.run_id, intake.mission_id = RUN, plan.mission_id
    intake.original_instruction = plan.original_instruction
    intake.model_name, intake.model_version, intake.prompt_version = 'fixture', 'v1', 'v1'
    intake.raw_model_output, intake.outcome = '{"raw":"原文"}', 3
    intake.candidate_plan = copy.deepcopy(plan)
    intake.candidate_plan.valid = False
    return plan, intake


def test_mission_out_of_order_preserves_raw_input_and_deduplicates(rig):
    _, logger, _, _, _ = rig
    plan, intake = mission_fixture()
    logger.plan(plan)
    directory = logger.mission_directory(plan.mission_id)
    assert not (directory / 'mission_plan.json').exists()
    logger.intake(intake)
    assert not logger.health_error
    document = json.loads((directory / 'mission_intake.json').read_text())
    assert document['raw_model_output'] == intake.raw_model_output
    assert (directory / 'original_instruction.txt').read_text() == plan.original_instruction
    before = (directory / 'mission_plan.json').read_bytes()
    logger.intake(intake)
    logger.plan(plan)
    assert (directory / 'mission_plan.json').read_bytes() == before
    records = [json.loads(line) for line in logger.journal.path.read_text().splitlines()]
    assert sum(r['event_id'] == 'mission:' + plan.mission_id for r in records) == 1


def rescue_event(target_id, event_id, stage=RescueEvent.STAGE_TASK2B):
    event = RescueEvent(run_id=RUN, event_id=event_id, task_id='task-' + target_id,
                        target_id=target_id, scoring_stage=stage,
                        event_type=RescueEvent.EVENT_ASSIGNED)
    event.robot_ids = ['robot_1']
    event.rescue_zone_indices = [0]
    event.robot_poses = [Pose()]
    return event


def logged_targets(logger):
    return {r['payload']['target_id']: r['payload']['target_type']
            for line in logger.journal.path.read_text().splitlines()
            if (r := json.loads(line))['category'] == 'rescue'}


def test_virtual_target_event_waits_for_the_coordinator_target_list(rig):
    _, logger, _, _, _ = rig
    logger.targets(TargetArray(run_id=RUN, targets=[Target(target_id='T1', target_type=1)]))
    logger.rescue(rescue_event('virtual-1', 'event-virtual'))
    assert not logger.health_error and 'virtual-1' not in logged_targets(logger)
    logger.virtual_targets(TargetArray(
        run_id=RUN, targets=[Target(target_id='virtual-1', target_type=2)]))
    assert logged_targets(logger)['virtual-1'] == 'cooperative'
    logger.rescue(rescue_event('virtual-1', 'event-stage2', stage=RescueEvent.STAGE_TASK2A))
    assert 'authoritative target type' in logger.health_error


def test_unknown_stage3_target_fails_after_waiting(rig):
    _, logger, _, _, _ = rig
    logger.rescue(rescue_event('virtual-9', 'event-unknown'))
    assert not logger.health_error
    wait(lambda: logger.health_error, seconds=4)
    assert 'authoritative target type' in logger.health_error
    assert 'virtual-9' not in logged_targets(logger)


def test_mission_mismatched_snapshot_is_rejected(rig):
    _, logger, _, _, _ = rig
    plan, intake = mission_fixture()
    intake.candidate_plan.map_revision += 1
    logger.intake(intake)
    logger.plan(plan)
    assert 'validated plan differs from intake' in logger.health_error
    assert not (logger.mission_directory(plan.mission_id) / 'mission_plan.json').exists()


def test_dead_slam_is_not_hidden_by_fresh_metadata(rig):
    manager, _, _, _, _ = rig
    with manager.state_guard:
        metadata, stamp = manager.metadata
        broken = {**metadata, 'slam_running': False}
        manager.metadata = broken, stamp
        with pytest.raises(ValueError, match='SLAM process unavailable'):
            manager.map_metadata()
        manager.metadata = metadata, stamp
