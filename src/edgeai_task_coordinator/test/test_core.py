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

"""Behavioral verification of official geometry and asynchronous failure races."""

import csv
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import time
from types import MethodType, SimpleNamespace

from edgeai_robot_interfaces.msg import CompetitionState, RobotPhaseAck, SystemFault
from edgeai_task_coordinator.coordinator import Coordinator
from edgeai_task_coordinator.engine import Engine
from edgeai_task_coordinator.evidence import Journal
from edgeai_task_coordinator.export import export_stage
from edgeai_task_coordinator.frozen_inputs import load_targets, Rules
from edgeai_task_coordinator.mission_execution import MissionExecution
from edgeai_task_coordinator.model import Configuration, load_configuration, Robot, Settings
from edgeai_task_coordinator.planning import allocate, GridCost
from edgeai_task_coordinator.scheduling import entry_conflict
from edgeai_task_coordinator.verification import DwellVerifier
from geometry_msgs.msg import PoseStamped
import pytest
import yaml


CONFIG = Path(__file__).parents[1] / 'config' / 'midterm.yaml'


@pytest.fixture
def config():
    return load_configuration(CONFIG)


def samples(target, stamp, *, task='', mode=4):
    return [Robot(f'robot_{i + 1}', stamp, *slot[:2], mode=mode, active_task=task)
            for i, slot in enumerate(target.slots)]


def test_real_rescue_requires_current_fleet_acknowledgements():
    ids = tuple(f'robot_{i}' for i in range(1, 5))
    phase = CompetitionState(run_id='real-test', phase=CompetitionState.PHASE_TASK2B,
                             phase_sequence=5, run_mode=CompetitionState.RUN_MODE_COMPETITION)
    node = SimpleNamespace(
        phase=phase, real_hardware=True, _now=lambda: 100.0,
        config=Configuration(ids, ()),
        robots={rid: Robot(rid, 100.0, 0.0, 0.0) for rid in ids},
        raw_states={rid: SimpleNamespace(run_id=phase.run_id) for rid in ids},
        hardware_acks={})
    for method in ('_current_hardware_ack', '_can_use_hardware'):
        setattr(node, method, MethodType(getattr(Coordinator, method), node))
    for rid in ids:
        ack = RobotPhaseAck(robot_id=rid, run_id=phase.run_id, phase=phase.phase,
                            phase_sequence=phase.phase_sequence, phase_received=True,
                            ready_for_phase=True)
        Coordinator._on_hardware_ack(node, ack, rid)
    assert Coordinator.hardware_ready(node)
    assert not Coordinator.hardware_ready(node, stopped=True)
    ack.faults = [SystemFault(severity=SystemFault.SEVERITY_ERROR)]
    assert not Coordinator.hardware_ready(node)
    ack.safe = ack.actions_cancelled = ack.zero_velocity_commanded = True
    assert Coordinator.hardware_ready(node)
    assert not Coordinator.hardware_robot_ready(node, ids[-1], 100.0)
    assert Coordinator.hardware_robot_ready(node, ids[0], 100.0)
    node.robots[ids[-1]] = replace(node.robots[ids[-1]], active_task='in-flight')
    assert not Coordinator.hardware_ready(node)
    node.robots[ids[-1]] = replace(node.robots[ids[-1]], active_task='')
    node.hardware_acks[ids[-1]] = (ack, time.monotonic() - 3.0)
    assert not Coordinator.hardware_ready(node)
    phase.phase_sequence += 1
    assert not Coordinator.hardware_ready(node)


def test_competition_rejects_dwell_below_draft_minimum(tmp_path):
    rescue = {'geometry_version': 'draft', 'position_tolerance_m': 0.15,
              'arrival_xy_tolerance_m': 0.08, 'normal_dwell_s': 10.0,
              'cooperative_dwell_s': 9.99}
    path = tmp_path / 'parameters.yaml'
    phase = CompetitionState(run_mode=CompetitionState.RUN_MODE_COMPETITION)

    def load():
        data = yaml.safe_dump({'run_mode': 'competition', 'values': {'rescue': rescue}}).encode()
        path.write_bytes(data)
        phase.parameters_sha256 = hashlib.sha256(data).hexdigest()
        return Rules.load(path, phase, None, test_mode=False)

    with pytest.raises(ValueError, match='at least 10 seconds'):
        load()
    rescue['cooperative_dwell_s'] = 10.0
    rules = load()
    assert rules.normal_dwell == rules.cooperative_dwell == 10.0


def test_competition_accepts_versioned_official_rescue_targets(tmp_path):
    fixture = (Path(__file__).resolve().parents[2] / 'edgeai_rescue_coordinator/test/fixtures'
               / 'task1_targets.complete.example.json')
    document = json.loads(fixture.read_text())
    version = document['rescue_geometry']['version']
    identity = (document['run_id'], document['map']['map_id'],
                document['map']['revision'], document['revision'])
    path = tmp_path / 'targets.json'
    path.write_text(json.dumps(document))
    with pytest.raises(ValueError, match='does not match'):
        load_targets(path, identity, version, official=True)
    document['rescue_geometry']['source'] = 'official'
    path.write_text(json.dumps(document))
    targets, _ = load_targets(path, identity, version, official=True)
    assert len(targets['T1']['slots']) == 1 and len(targets['TC1']['slots']) == 2
    assert targets['T1']['center'] == (1.3, 2.1)


def export_config(tmp_path, aliases):
    config_dir = tmp_path / 'config'
    (config_dir / 'real_robot').mkdir(parents=True, exist_ok=True)
    (config_dir / 'competition_parameters.yaml').touch()
    (config_dir / 'real_robot/robot_aliases.yaml').write_text(yaml.safe_dump({'aliases': aliases}))
    return config_dir


def test_stage2_export_preserves_original_snapshot_and_pending_targets(tmp_path):
    journal = Journal(tmp_path, {'run_id': 'export-test'})
    try:
        event = {'scoring_stage': 1, 'mission_id': '', 'step_id': '', 'target_id': 'S1',
                 'task_id': 'first', 'robot_ids': ['robot_1']}
        journal.event(dict(event, type='ASSIGNED', sim_time=101.0))
        journal.event(dict(event, type='COMPLETED', sim_time=115.0))
        robots = {'robot_1': Robot('robot_1', 116.0, 1.0, 2.0), 'robot_2': None}
        config_dir = export_config(tmp_path, {'Grumpy': 'robot_2', 'Bashful': 'robot_1'})
        directory = export_stage(journal, 1, 100.0, ['S1', 'C1'], robots, config_dir=config_dir)
        with (directory / 'task_allocation.csv').open() as stream:
            allocation = next(csv.DictReader(stream))
            assert allocation['time_s'] == '1.0' and allocation['robot_ids'] == 'R2_bashful'
        with (directory / 'rescue_results.csv').open() as stream:
            rows = {r['target_id']: r for r in csv.DictReader(stream)}
        assert rows['S1']['robot_ids'] == 'R2_bashful'
        assert rows['S1']['completed_at_s'] == '15.0' and rows['C1']['status'] == 'pending'
        with (directory / 'robots.csv').open() as stream:
            statuses = {r['robot_id']: r['status'] for r in csv.DictReader(stream)}
        assert statuses == {'R2_bashful': 'standby', 'R1_grumpy': 'unavailable'}
        snapshot = (directory / 'robots.csv').read_bytes()
        assert export_stage(journal, 1, 100.0, [], {}) == directory
        assert (directory / 'robots.csv').read_bytes() == snapshot
    finally:
        journal.close()


def test_stage3_split_instruction_and_unassigned_constraints(tmp_path):
    journal = Journal(tmp_path, {'run_id': 'split-export'})
    try:
        instruction = 'mission-' + 'a' * 32
        base = {'scoring_stage': 2, 'mission_id': 'earlier-mission', 'type': 'MISSION_UPDATED'}
        step = {'operation': 'ADD', 'step_id': 'rescue-S1', 'target_id': 'S1', 'robot_count': 1,
                'required_robot_ids': ['robot_1'], 'excluded_robot_ids': ['robot_4']}
        journal.event(dict(base, sim_time=101.25, update_id=instruction, steps=[step]))
        journal.event(dict(base, sim_time=102, update_id=instruction + '-2',
                           steps=[dict(step, operation='MODIFY', robot_count=2)]))
        fleet = {'robot_1': None, 'robot_4': None}
        config_dir = export_config(tmp_path, {'Grumpy': 'robot_1', 'Happy': 'robot_4'})
        directory = export_stage(journal, 2, 100, [], fleet, config_dir=config_dir)
        first, second = json.loads((directory / 'task_updates.json').read_text())
        assert first['instruction_id'] == second['instruction_id'] == instruction
        assert first['time_s'] == 1.25 and second['time_s'] == 2
        assert first['requirements']['robot_count'] == 1
        assert second['requirements']['robot_count'] == 2
        assert second['requirements']['required_robot_ids'] == ['R1_grumpy']
        assert second['requirements']['excluded_robot_ids'] == ['R4_happy_wheels']
        assert first['robot_ids'] == second['robot_ids'] == []
        assert first['task_id'] == second['task_id'] == 'rescue-S1'
    finally:
        journal.close()


def test_stage3_incomplete_mapping_allows_corrected_export(tmp_path):
    journal = Journal(tmp_path, {'run_id': 'retry-export'})
    try:
        fleet = {'robot_3': None}
        for aliases in ({}, {'Grumpy': 'robot_3', 'Dopey': 'robot_3'}):
            config_dir = export_config(tmp_path, aliases)
            with pytest.raises(ValueError, match='robot'):
                export_stage(journal, 2, 100, [], fleet, config_dir=config_dir)
            assert not (journal.directory / 'stage3/.complete').exists()
        config_dir = export_config(tmp_path, {'Dopey': 'robot_3'})
        directory = export_stage(journal, 2, 100, [], fleet, config_dir=config_dir)
        assert json.loads((directory / 'task_updates.json').read_text()) == []
        assert 'R3_dopey' in (directory / 'robots.csv').read_text()
    finally:
        journal.close()


@pytest.mark.parametrize('field,value', [
    ('radius_m', 0.15), ('dwell_s', 3.0), ('marker_id', 10),
    ('center', [0.0, 0.0]), ('required_robots', 2),
])
def test_official_rule_changes_are_rejected(tmp_path, field, value):
    data = yaml.safe_load(CONFIG.read_text())
    data['targets'][0][field] = value
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='official midterm'):
        load_configuration(path)


@pytest.mark.parametrize('value', [float('nan'), -1, 0, float('inf')])
def test_bad_engineering_limits_rejected(tmp_path, value):
    data = yaml.safe_load(CONFIG.read_text())
    data['engineering']['state_stale_s'] = value
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_configuration(path)


@pytest.mark.parametrize('index', [0, 1])
def test_continuous_ten_seconds_and_pause(config, index):
    target = config.targets[index]
    verifier = DwellVerifier()
    for i in range(100):
        now = 100 + i / 10
        complete, _, _ = verifier.update(now, samples(target, now), target, config.settings)
        assert not complete
    for _ in range(50):  # paused simulation: callbacks do not create extra dwell
        assert not verifier.update(now, samples(target, now), target, config.settings)[0]
    assert verifier.update(110, samples(target, 110), target, config.settings)[0]


def test_any_partner_exit_resets_the_common_timer(config):
    target = config.targets[1]
    verifier = DwellVerifier()
    for i in range(91):
        now = 1 + i / 10
        verifier.update(now, samples(target, now), target, config.settings)
    outside = samples(target, 10.1)
    outside[1] = replace(outside[1], x=target.center[0] + target.radius + 0.001,
                         y=target.center[1])
    assert verifier.update(10.1, outside, target, config.settings)[1]
    assert verifier.elapsed == 0
    for i in range(100):
        now = 11 + i / 10
        assert not verifier.update(now, samples(target, now), target, config.settings)[0]
    assert verifier.update(21, samples(target, 21), target, config.settings)[0]


def test_judgement_is_target_centred_not_stop_centred(config):
    target = config.targets[0]
    verifier = DwellVerifier()
    # Opposite side of the legal circle: far from the selected navigation goal.
    robot = Robot('robot_1', 1, 1.0, 3.61, mode=4)
    verifier.update(1, [robot], target, config.settings)
    assert verifier.start == 1
    assert math.dist((robot.x, robot.y), target.slots[0][:2]) > 0.8


def test_distinct_zone_dwell_resets_if_partners_swap_zones(config):
    target = replace(config.targets[1], radius=0.15, dwell=1.0)
    zones = [slot[:2] for slot in target.slots]
    verifier = DwellVerifier()
    robots = [Robot(f'robot_{i + 1}', 1.0, *xy) for i, xy in enumerate(zones)]
    assert not verifier.update(1.0, robots, target, config.settings, zones=zones)[0]
    swapped = [replace(r, stamp=1.2, x=zones[1 - i][0], y=zones[1 - i][1])
               for i, r in enumerate(robots)]
    assert verifier.update(1.2, swapped, target, config.settings, zones=zones)[1]
    assert verifier.start is None
    for i in range(6):
        now = 1.4 + i / 5
        result = verifier.update(now, [replace(r, stamp=now) for r in robots],
                                 target, config.settings, zones=zones)
        assert result[0] == (i == 5)


def test_parked_partner_can_be_cleared_inside_the_original_rescue_zone(config):
    # Seed 3: the leader reached its zone with a different yaw and its rear
    # occupied part of the follower's planned footprint.
    slots = ((3.903, 3.395, 2.413), (4.303, 3.843, 2.413))
    target = replace(config.targets[1], radius=0.15, slots=slots, approaches=())
    follower = Robot('robot_2', 1, 1.184, 0.468, yaw=1.58)
    leader = Robot('robot_1', 1, 4.272, 3.808, yaw=0.645, mode=4)
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y = slots[0][:2]
    assignment = SimpleNamespace(target=target, task=SimpleNamespace(goal_poses=[pose]),
                                 goals={'robot_1': None})
    settings = Settings()
    grid = GridCost(100, 100, 0.05, (0, 0, 0), [0]*10000, settings.allocation_clearance_m)
    execution = SimpleNamespace(
        node=SimpleNamespace(config=SimpleNamespace(settings=settings), grid=grid),
        assigned={'id': assignment}, rules=SimpleNamespace(tolerance=0.15, arrival=0.08))

    assert entry_conflict(target, 0, follower, [leader], settings) == 'robot_1'
    command = MissionExecution._departure_pose(execution, assignment, 0, follower, [leader])
    assert command is not None
    stop = (command.pose.position.x, command.pose.position.y)
    assert 0 < math.dist(stop, slots[0][:2]) <= 0.15 - 0.08
    assert (pose.pose.position.x, pose.pose.position.y) == slots[0][:2]
    moved = replace(target, slots=((*stop, slots[0][2]), slots[1]))
    assert not entry_conflict(moved, 0, follower, [leader], settings)
    assignment.goals.clear()
    assert MissionExecution._departure_pose(execution, assignment, 0, follower, [leader]) is None


def test_robot_that_could_not_leave_its_spot_ranks_last(config):
    # Seed 3: robot_1 failed to leave C1's zone 0 for S1 in Task 2A and was sent from the
    # same spot again in Task 2B, where a step cannot switch robots.
    settings = Settings()
    target = replace(config.targets[0], radius=0.15, slots=((1.3, 2.0, 0.0),), approaches=())
    near = Robot('robot_1', 1.0, 2.0, 2.0)
    far = Robot('robot_2', 1.0, 3.0, 2.5)
    robots = {'robot_1': near, 'robot_2': far}
    execution = SimpleNamespace(
        node=SimpleNamespace(config=SimpleNamespace(settings=settings), grid=None, robots=robots),
        last_grid=None, valid_parking={}, retry_avoid={}, stuck_spots={},
        rules=SimpleNamespace(tolerance=0.15, arrival=0.075))
    execution._stuck = lambda rid, robot: MissionExecution._stuck(execution, rid, robot)
    execution._parked_radius = lambda: MissionExecution._parked_radius(execution)
    execution._resolve_parking = (
        lambda target_obj: MissionExecution._resolve_parking(execution, target_obj))

    def choose():
        return MissionExecution._choose(execution, target, dict(robots), [], 1.0)

    assert choose() == ('robot_1',)
    attempt = SimpleNamespace(origins={'robot_1': (2.0, 2.0)})
    MissionExecution._note_departure(execution, attempt, 'robot_1', left=False)
    assert execution.stuck_spots == {'robot_1': [[2.0, 2.0]]}
    assert choose() == ('robot_2',)
    robots['robot_1'] = replace(near, x=1.3)   # it got away from that spot after all
    MissionExecution._note_departure(execution, attempt, 'robot_1', left=True)
    assert execution.stuck_spots == {'robot_1': []}


@pytest.mark.parametrize('failure', ['stale', 'skew', 'duplicate', 'nan', 'unlocalized'])
def test_unreliable_pair_never_counts(config, failure):
    target = config.targets[1]
    verifier = DwellVerifier()
    robots = samples(target, 1)
    verifier.update(1, robots, target, config.settings)
    robots = samples(target, 1.1)
    if failure == 'stale':
        robots[0] = replace(robots[0], stamp=0.1)
    elif failure == 'skew':
        robots[0] = replace(robots[0], stamp=0.8)
    elif failure == 'duplicate':
        robots[1] = replace(robots[1], robot_id=robots[0].robot_id)
    elif failure == 'nan':
        robots[0] = replace(robots[0], x=float('nan'))
    else:
        robots[0] = replace(robots[0], localized=False)
    assert verifier.update(1.1, robots, target, config.settings)[1]
    assert verifier.start is None


def test_cached_samples_gap_and_clock_rewind(config):
    target = config.targets[0]
    verifier = DwellVerifier()
    verifier.update(100, samples(target, 100), target, config.settings)
    for now in (100.1, 100.2, 100.3):
        verifier.update(now, samples(target, 100), target, config.settings)
        assert verifier.elapsed == 0
    verifier.update(101, samples(target, 101), target, config.settings)
    assert verifier.start == 101  # unseen interval cannot be credited
    verifier.update(1, samples(target, 1), target, config.settings)
    assert verifier.start is None


def test_grid_route_avoids_wall_and_corner_cutting():
    width, height = 12, 12
    data = [0] * (width * height)
    for y in range(10):
        data[y * width + 5] = 100
    grid = GridCost(width, height, 1.0, (0, 0, 0), data, clearance=0)
    assert grid((3.5, 2.5), (7.5, 2.5)) > 16
    assert math.isinf(grid((5.5, 2.5), (7.5, 2.5)))
    blocked = GridCost(2, 2, 1, (0, 0, 0), [0, 100, 100, 0], clearance=0)
    assert math.isinf(blocked((0.5, 0.5), (1.5, 1.5)))


def test_assignment_checks_reachability_and_distinct_robots():
    robots = {'robot_1': Robot('robot_1', 1, 0, 0),
              'robot_2': Robot('robot_2', 1, 10, 0)}
    assert allocate(robots, [(9, 0, 0), (1, 0, 0)], math.dist) == ('robot_2', 'robot_1')
    assert allocate({'robot_1': robots['robot_1']}, [(1, 0, 0), (2, 0, 0)], math.dist) is None
    assert allocate(robots, [(1, 0, 0)], lambda *_: math.inf) is None


def start_engine(config, cooperative=False):
    target = config.targets[1 if cooperative else 0]
    engine = Engine(Configuration(config.robots, (target,), config.settings), 'run-test')
    robots = {rid: Robot(rid, 1, i, 0) for i, rid in enumerate(config.robots)}
    engine.tick(1, robots, True, math.dist)
    return engine, robots


def test_partner_is_reserved_and_sent_only_after_first_holds(config):
    engine, robots = start_engine(config, cooperative=True)
    commands = engine.drain_commands()
    assert len(commands) == 1 and len(engine.assignment) == 2
    first = commands[0]
    engine.accepted(first.token, True, 1)
    robots = {r: replace(s, stamp=1.1) for r, s in robots.items()}
    engine.tick(1.1, robots, True, math.dist)
    assert engine.drain_commands() == []
    robots[first.robot_id] = replace(
        robots[first.robot_id], mode=4, active_task=engine.task_id,
        x=engine.target.slots[0][0], y=engine.target.slots[0][1], yaw=-math.pi / 2)
    engine.tick(1.1, robots, True, math.dist)
    assert not engine.drain_commands()
    robots = {r: replace(s, stamp=1.7) for r, s in robots.items()}
    engine.tick(1.7, robots, True, math.dist)
    second = engine.drain_commands()[0]
    assert second.robot_id != first.robot_id
    engine.accepted(second.token, False, 1.1)
    assert engine.status == 'RELEASING'
    assert any(c.kind == 'cancel' and c.token == first.token for c in engine.drain_commands())


def test_late_accept_after_timeout_is_cancelled_not_reassigned(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    now = 1 + config.settings.action_response_timeout_s + 0.1
    robots = {r: replace(s, stamp=now) for r, s in robots.items()}
    engine.tick(now, robots, True, math.dist)
    assert engine.status == 'RELEASING'
    engine.accepted(command.token, True, now)
    assert any(c.kind == 'cancel' and c.token == command.token for c in engine.drain_commands())


def test_completion_survives_intentional_cancel_and_cannot_repeat(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    engine.accepted(command.token, True, 1)
    for i in range(107):
        now = 2 + i / 10
        robots = {r: replace(s, stamp=now) for r, s in robots.items()}
        target = engine.target
        robots[command.robot_id] = replace(
            robots[command.robot_id], x=target.center[0], y=target.center[1],
            active_task=engine.task_id, mode=4)
        engine.tick(now, robots, True, math.dist)
    assert engine.status == 'RELEASING'
    assert sum(e['type'] == 'COMPLETED' for e in engine.events) == 1
    engine.ended(command.token, now)
    robots = {r: replace(s, stamp=now + 0.1, active_task='', mode=1) for r, s in robots.items()}
    engine.tick(now + 0.1, robots, True, math.dist)
    engine.tick(now + 0.2, robots, True, math.dist)
    assert engine.status == 'DONE'
    assert engine.completed == {'S1'}
    assert sum(e['type'] == 'COMPLETED' for e in engine.events) == 1


def test_freeze_cancels_until_adapter_authorizes_recovery(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    engine.accepted(command.token, True, 1)
    engine.tick(1.1, robots, False, math.dist)
    assert engine.status == 'RELEASING'
    engine.ended(command.token, 1.1)
    engine.tick(1.2, robots, True, math.dist)
    assert engine.status == 'RECOVERING'
    engine.resume(1.3)
    assert engine.status == 'WAITING'
    assert engine.verifier.elapsed == 0


def test_navigation_through_circle_is_not_an_early_admission(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    engine.accepted(command.token, True, 1)
    for i in range(120):
        now = 2 + i / 10
        robots = {r: replace(s, stamp=now) for r, s in robots.items()}
        robots[command.robot_id] = replace(
            robots[command.robot_id], x=1.0, y=4.1, mode=3, active_task=engine.task_id)
        engine.tick(now, robots, True, math.dist)
    assert not engine.completed
    assert engine.verifier.start is None


def test_release_requires_both_terminal_action_and_idle_state(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    engine.accepted(command.token, True, 1)
    engine.fail('TEST_FAILURE', 1.1, retry=True)
    engine.ended(command.token, 1.2)
    robots[command.robot_id] = replace(
        robots[command.robot_id], stamp=1.2, mode=4, active_task=engine.task_id)
    engine.tick(1.2, robots, True, math.dist)
    assert engine.status == 'RELEASING'
    engine.tick(1.1 + config.settings.release_timeout_s + 0.1, robots, True, math.dist)
    assert engine.status == 'HALTED'
    assert engine.attempts['S1'] == 1


def test_old_result_token_cannot_fail_a_new_attempt(config):
    engine, robots = start_engine(config)
    old = engine.drain_commands()[0]
    engine.accepted(old.token, False, 1.1)
    robots = {r: replace(s, stamp=1.2) for r, s in robots.items()}
    engine.tick(1.2, robots, True, math.dist)
    robots = {r: replace(s, stamp=2.2) for r, s in robots.items()}
    engine.tick(2.2, robots, True, math.dist)
    assert engine.status == 'ACTIVE'
    assert engine.attempts['S1'] == 2
    engine.ended(old.token, 1.3)
    assert engine.status == 'ACTIVE'


def test_durable_completion_and_run_identity(tmp_path):
    identity = {'run_id': 'run-1', 'map_id': 'map-1'}
    journal = Journal(tmp_path, identity)
    assert journal.event({'type': 'COMPLETED', 'target_id': 'S1'})
    assert journal.event({'type': 'COMPLETED', 'target_id': 'S1'}) is None
    journal.close()
    journal = Journal(tmp_path, identity)
    assert journal.completed == {'S1'}
    journal.close()
    with pytest.raises(ValueError, match='different map'):
        Journal(tmp_path, dict(identity, map_id='map-2'))


def test_evidence_lock_and_partial_append_recovery(tmp_path):
    identity = {'run_id': 'run-1'}
    journal = Journal(tmp_path, identity)
    with pytest.raises(BlockingIOError):
        Journal(tmp_path, identity)
    journal.event({'type': 'ASSIGNED', 'target_id': 'S1'})
    directory = journal.directory
    journal.close()
    with (directory / 'events.jsonl').open('ab') as stream:
        stream.write(b'{"seq": 2,')
    journal = Journal(tmp_path, identity)
    journal.event({'type': 'COMPLETED', 'target_id': 'S1'})
    journal.close()
    lines = (directory / 'events.jsonl').read_text().splitlines()
    assert [json.loads(s)['seq'] for s in lines] == [1, 2]


def test_prepared_distance_fields_match_astar_without_corner_cutting():
    data = [0] * 144
    for y in range(10):
        data[y * 12 + 5] = 100
    grid = GridCost(12, 12, 1.0, (0, 0, 0), data, clearance=0)
    goal = (7.5, 2.5)
    starts = [(3.5, 2.5), (2.5, 10.5), (5.5, 2.5)]
    expected = [grid(start, goal) for start in starts]
    grid.prepare([goal])
    assert [grid(start, goal) for start in starts] == pytest.approx(expected)


def test_already_parked_robot_can_resume_inside_conservative_allocation_clearance():
    robots = {'robot_1': Robot('robot_1', 1, 1.0, 4.42)}
    # Localization can put the parked center inside allocation inflation while
    # its real footprint remains clear. No navigation is required at this slot.
    assert allocate(robots, [(1.0, 4.45, 0)], lambda *_: math.inf,
                    [(0.55, 4.45, 0)], parking_tolerance=0.06) == ('robot_1',)
    assert allocate(robots, [(1.0, 4.45, 0)], lambda *_: math.inf,
                    [(0.55, 4.45, 0)], parking_tolerance=0.01) is None


def test_phase_result_race_does_not_consume_navigation_retry_budget(config):
    engine, robots = start_engine(config)
    command = engine.drain_commands()[0]
    engine.accepted(command.token, True, 1)
    engine.ended(command.token, 1.1, 'phase change result arrived first')
    assert engine.failures['S1'] == 1
    engine.interrupt('PHASE_OR_SAFETY_STOP', 1.1)
    engine.interrupt('PHASE_OR_SAFETY_STOP', 1.2)
    assert engine.failures['S1'] == 0
    engine.tick(1.2, robots, False, math.dist)
    assert engine.status == 'RECOVERING'
