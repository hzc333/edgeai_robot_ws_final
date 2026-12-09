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

"""Exercise crash consistency, immutable identities and guarded phase edges."""

import copy
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from edgeai_exploration.frontier import Grid
from edgeai_system_manager.freeze import encode_map, Task1Transaction
from edgeai_system_manager.phases import all_safe, PhasePolicy
from edgeai_system_manager.storage import EventJournal, RunStore, Schemas, utc_now
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
RUN = 'run-20261031T120000Z-12345678'


@pytest.fixture
def schemas():
    return Schemas(ROOT / 'schemas')


def test_run_identity_and_exclusive_writer(tmp_path):
    store = RunStore(tmp_path, RUN, {'parameters': 'a'})
    with pytest.raises(OSError):
        RunStore(tmp_path, RUN, {'parameters': 'a'})
    with pytest.raises(ValueError):
        store.path('../outside')
    store.write('system/state.json', {'phase': 2})
    store.close()
    with pytest.raises(ValueError):
        RunStore(tmp_path, RUN, {'parameters': 'b'})
    store = RunStore(tmp_path, RUN, {'parameters': 'a'})
    assert store.read('system/state.json')['phase'] == 2
    store.close()


def test_journal_restart_dedup_and_corruption(tmp_path, schemas):
    event = {'event_id': 'e1', 'ros_time_ns': 10, 'source_node': '/edge/system_manager',
             'phase': 'preparation', 'scoring_stage': 'none', 'category': 'operator',
             'event_type': 'started', 'payload': {'value': 1}}
    journal = EventJournal(tmp_path, RUN, schemas)
    assert journal.append(**event)['seq'] == 1
    assert journal.append(**event)['seq'] == 1
    journal.close()
    journal = EventJournal(tmp_path, RUN, schemas)
    assert journal.append(**event)['seq'] == 1
    with pytest.raises(ValueError):
        journal.append(**dict(event, payload={'value': 2}))
    journal.close()
    with (tmp_path / 'events.jsonl').open('ab') as stream:
        stream.write(b'{')
    with pytest.raises(ValueError, match='tail'):
        EventJournal(tmp_path, RUN, schemas)
    assert (tmp_path / 'events.jsonl').read_bytes().endswith(b'{')


def test_phase_permissions_estop_release_and_resume():
    contract = yaml.safe_load((ROOT / 'config/interface_runtime.yaml').read_text())
    policy = PhasePolicy(contract)
    with pytest.raises(ValueError):
        policy.transition(1, 'system')
    assert policy.transition(1, 'operator')
    assert not policy.transition(1, 'operator')
    policy.transition(7, 'system')
    generation = policy.state.generation
    policy.transition(7, 'system')
    assert policy.state.generation == generation
    with pytest.raises(ValueError):
        policy.transition(1, 'operator')
    with pytest.raises(ValueError):
        policy.transition(4, 'system')
    policy.transition(4, 'operator')
    assert policy.state.interrupted == 1
    policy.transition(1, 'operator')
    assert policy.state.interrupted == 255
    policy.transition(2, 'system')
    policy.transition(3, 'operator')
    policy.transition(4, 'system')
    policy.transition(5, 'operator')


def test_phase_ack_requires_identity_sequence_safety_and_freshness():
    ack = SimpleNamespace(run_id=RUN, robot_id='robot_1', phase_sequence=2, phase=2,
                          phase_received=True, safe=True, actions_cancelled=True,
                          zero_velocity_commanded=True)
    entries = {'robot_1': (ack, 10.0)}
    assert all_safe(['robot_1'], entries, RUN, 2, 2, 10.5, 1.0)
    assert not all_safe([], entries, RUN, 2, 2, 10.5, 1.0)
    assert not all_safe(['robot_1', 'robot_2'], entries, RUN, 2, 2, 10.5, 1.0)
    assert not all_safe(['robot_1'], entries, RUN, 3, 2, 10.5, 1.0)
    assert not all_safe(['robot_1'], entries, RUN, 2, 2, 12.0, 1.0)


def fixture_snapshot():
    grid = Grid(width=2, height=2, resolution=0.05, origin_x=-1.0,
                origin_y=-2.0, origin_yaw=0.0, data=(0, 100, -1, 0))
    targets = json.loads((ROOT / 'examples/interfaces/task1_targets.example.json').read_text())
    targets['run_id'] = RUN
    targets['map']['map_id'] = 'map-12345678'
    targets['map']['revision'] = 1
    manifest = {'schema_version': 1, 'run_id': RUN, 'manifest_revision': 1, 'updated_at': utc_now(),
                'run_mode': 'development', 'rulebook_version': 'V0-draft',
                'git': {'commit': 'a' * 40, 'dirty': True}, 'robots': ['robot_1'],
                'task1': None, 'resets': 0, 'files': []}
    return grid, targets, manifest


def test_pgm_has_correct_vertical_orientation():
    grid, _, _ = fixture_snapshot()
    image, metadata = encode_map(grid)
    assert image.endswith(bytes([205, 254, 254, 0]))
    assert yaml.safe_load(metadata)['origin'] == [-1.0, -2.0, 0.0]


def test_freeze_writes_the_stage1_submission_csvs(tmp_path, schemas):
    store = RunStore(tmp_path, RUN, {})
    grid, targets, manifest = fixture_snapshot()
    robots = [('robot_1', 1.5, 2.0, 0.25, 'standby'), ('robot_2', '', '', '', 'unavailable')]
    frozen = Task1Transaction(store, schemas).commit(
        grid, targets, manifest, 'map-12345678', 1, targets['revision'],
        'team_declared_complete', robots)
    lines = store.path('task1/targets.csv').read_text().splitlines()
    assert lines[0] == 'target_id,marker_id,type,x_m,y_m,z_m,yaw_rad,confidence'
    assert len(lines) == 1 + len(targets['targets'])
    first = min(targets['targets'], key=lambda t: t['target_id'])
    cells = lines[1].split(',')
    assert cells[:3] == [first['target_id'], str(first['marker_id']), first['target_type']]
    assert float(cells[3]) == first['marker_pose']['position']['x']
    assert store.path('task1/robots.csv').read_text().splitlines() == [
        'robot_id,x_m,y_m,yaw_rad,status', 'robot_1,1.5,2.0,0.25,standby',
        'robot_2,,,,unavailable']
    paths = {entry['path'] for entry in frozen['files']}
    assert {'task1/map.pgm', 'task1/map.yaml', 'task1/targets.csv', 'task1/robots.csv'} <= paths
    store.close()


def test_robot_rows_report_map_pose_and_mode(tmp_path):
    from geometry_msgs.msg import Quaternion
    from edgeai_robot_interfaces.msg import RobotState
    from edgeai_system_manager.manager import SystemManager

    def state(x, y, yaw, localized=True, mode=RobotState.MODE_HOLDING):
        message = RobotState(mode=mode, localized=localized)
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        message.pose.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        return message, 0.0

    # robot_1 was localized at (0.5, 0.5) and now reports unlocalized standby (its SLAM
    # stopped at the freeze): last localized pose, current mode. robot_2 never localized.
    # robot_2 is parked at its start pose and never localized there: reported at that pose.
    # robot_3 never localized and has no start pose; robot_4 never reported.
    located = state(0.5, 0.5, math.pi / 2)[0]
    resolved = SimpleNamespace(get=lambda path, default=None: {
        'localization.start_poses': {'parked_2': {'x': 1.2, 'y': 0.5, 'yaw': 1.5}},
    }.get(path, default))
    manager = SimpleNamespace(
        robots=['robot_1', 'robot_2', 'robot_3', 'robot_4'], resolved=resolved,
        start_pose_ids={'robot_2': 'parked_2'},
        robot_states={'robot_1': state(9.0, 9.0, 0.0, False, RobotState.MODE_STANDBY),
                      'robot_2': state(0.0, 0.0, 0.0, False, RobotState.MODE_STANDBY),
                      'robot_3': state(2.0, 0.5, 0.0, False)},
        localized_states={'robot_1': located})
    rows = SystemManager.robot_rows(manager)
    assert rows[0][0] == 'robot_1' and rows[0][4] == 'standby'
    assert rows[0][1:4] == pytest.approx((0.5, 0.5, math.pi / 2))
    assert rows[1] == ('robot_2', 1.2, 0.5, 1.5, 'standby')
    assert rows[2] == ('robot_3', '', '', '', 'unavailable')
    assert rows[3] == ('robot_4', '', '', '', 'unavailable')


def test_recovery_table_corrects_and_adds_targets(schemas):
    from edgeai_system_manager.freeze import validate_targets
    from edgeai_system_manager.recovery import read_organizer_targets, recovered_targets
    geometry = yaml.safe_load((ROOT / 'config/development_scenarios.yaml').read_text())[
        'rescue_geometry']
    _, targets, _ = fixture_snapshot()
    targets['frozen_at'] = '2026-12-08T10:00:00Z'
    known = targets['targets'][0]
    rows = read_organizer_targets(
        'target_id,marker_id,type,x_m,y_m,yaw_rad\n'
        f'{known["target_id"]},{known["marker_id"]},{known["target_type"]},1.0,2.0,\n'
        'TX,40,normal,3.0,1.0,0.0\n')
    document, added, corrected = recovered_targets(targets, rows, geometry, 'now')
    assert (added, corrected) == (['TX'], [known['target_id']])
    assert document['revision'] == targets['revision'] + 1
    schemas.check('target_list', document)
    validate_targets(document)
    fixed = next(t for t in document['targets'] if t['target_id'] == known['target_id'])
    assert fixed['marker_yaw_rad'] == pytest.approx(known['marker_yaw_rad'])   # yaw kept
    assert fixed['marker_pose']['position']['x'] == 1.0
    new = next(t for t in document['targets'] if t['target_id'] == 'TX')
    zone = new['rescue_zones'][0]['pose']
    # In front of the marker (facing +x) by the normal forward offset, facing back at it.
    assert zone['position']['x'] == pytest.approx(3.0 + geometry['normal']['forward_offset_m'])
    assert zone['position']['y'] == pytest.approx(1.0)
    assert abs(zone['orientation']['z']) == pytest.approx(1.0)
    for table in ('target_id,type,x_m,y_m\nT1,normal,1,1\n',             # no marker_id
                  'target_id,marker_id,type,x_m,y_m\nT1,1,big,1,1\n',     # bad type
                  'target_id,marker_id,type,x_m,y_m,colour\nT1,1,normal,1,1,red\n'):
        with pytest.raises(ValueError):
            read_organizer_targets(table)
    with pytest.raises(ValueError, match='needs yaw_rad'):
        recovered_targets(targets, read_organizer_targets(
            'target_id,marker_id,type,x_m,y_m\nTY,41,normal,1,1\n'), geometry, 'now')


def test_reference_map_reads_like_map_server(tmp_path):
    from edgeai_system_manager.recovery import read_organizer_map
    # Top-down image: row 0 is the top. 254 free, 0 occupied, 205 unknown, 128 in between.
    (tmp_path / 'ref.pgm').write_bytes(b'P5\n# organizer map\n3 2\n255\n'
                                       + bytes([254, 0, 205, 128, 254, 0]))
    (tmp_path / 'ref.yaml').write_text(
        'image: ref.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    grid = read_organizer_map(tmp_path / 'ref.yaml')
    assert (grid['width'], grid['height'], grid['resolution']) == (3, 2, 0.05)
    assert (grid['origin_x'], grid['origin_y']) == (-1.0, 2.0)
    assert grid['data'] == [-1, 0, 100,                  # bottom row first, as ROS has it
                            0, 100, -1]
    (tmp_path / 'ref.yaml').write_text(
        'image: ref.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nmode: scale\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    assert 1 <= read_organizer_map(tmp_path / 'ref.yaml')['data'][0] <= 99
    (tmp_path / 'ascii.pgm').write_text('P2\n2 1\n255\n0 254\n')
    (tmp_path / 'ascii.yaml').write_text(
        'image: ascii.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 1\n')
    assert read_organizer_map(tmp_path / 'ascii.yaml')['data'] == [0, 100]     # negated
    for bad in ('image: ref.pgm\nresolution: 0\norigin: [0, 0, 0]\n',
                'image: ref.pgm\nresolution: 0.05\norigin: [0, 0]\n',
                'image: ref.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nmode: raw\n',
                'resolution: 0.05\norigin: [0, 0, 0]\n'):
        (tmp_path / 'bad.yaml').write_text(bad)
        with pytest.raises(ValueError):
            read_organizer_map(tmp_path / 'bad.yaml')


def test_rescue_zones_match_the_target_fusion(tmp_path):
    from edgeai_system_manager.recovery import rescue_zones
    from edgeai_target_perception.geometry import RigidTransform
    from edgeai_target_perception.rescue_geometry import rescue_zone_poses
    import numpy as np
    geometry = yaml.safe_load((ROOT / 'config/development_scenarios.yaml').read_text())[
        'rescue_geometry']
    yaw = 2.3
    rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0],
                         [0, 0, 1]])
    for kind in ('normal', 'cooperative'):
        expected = rescue_zone_poses(RigidTransform(rotation, np.array([1.5, 2.5, 0.35])), yaw,
                                     kind, geometry)
        zones = rescue_zones(1.5, 2.5, yaw, kind, geometry)
        for (index, x, y, _, zone_yaw), zone in zip(expected, zones):
            pose = zone['pose']
            assert zone['index'] == index
            assert (pose['position']['x'], pose['position']['y']) == pytest.approx((x, y))
            assert 2 * math.atan2(pose['orientation']['z'], pose['orientation']['w']) == \
                pytest.approx(zone_yaw)


def submission_run(tmp_path):
    """Return a run directory with every stage's exported files, as the nodes write them."""
    run = tmp_path / RUN
    for relative in ('task1/map.pgm', 'task1/map.yaml', 'task1/targets.csv',
                     'task1/robots.csv', 'rescue/frozen/abc123/stage2/task_allocation.csv',
                     'rescue/frozen/abc123/stage2/rescue_results.csv',
                     'rescue/frozen/abc123/stage2/robots.csv',
                     'rescue/frozen/abc123/stage3/task_updates.json',
                     'rescue/frozen/abc123/stage3/rescue_results.csv',
                     'rescue/frozen/abc123/stage3/robots.csv',
                     'exports/interpreter/instructions.json',
                     'exports/interpreter/llm_outputs.json'):
        path = run / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(relative + '\n')
    for stage in ('stage2', 'stage3'):
        (run / 'rescue/frozen/abc123' / stage / '.complete').write_text('')
    return run


def test_submission_collects_each_stage_unchanged(tmp_path):
    import zipfile
    from edgeai_system_manager.submission import assemble
    run = submission_run(tmp_path)
    for stage, names in ((1, {'map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'}),
                         (2, {'task_allocation.csv', 'rescue_results.csv', 'robots.csv'}),
                         (3, {'instructions.json', 'llm_outputs.json', 'task_updates.json',
                              'rescue_results.csv', 'robots.csv'})):
        manifest = assemble(run, stage)
        package = run / 'submission' / f'stage{stage}'
        assert {f['name'] for f in manifest['files']} == names
        assert {p.name for p in package.iterdir()} == names | {'submission.json'}
        robots = next(f for f in manifest['files'] if f['name'] in ('robots.csv', 'map.pgm'))
        assert (package / robots['name']).read_text() == (run / robots['source']).read_text()
        with zipfile.ZipFile(manifest['archive']) as archive:
            assert set(archive.namelist()) == names | {'submission.json'}
    stage3 = json.loads((run / 'submission/stage3/submission.json').read_text())
    sources = {f['name']: f['source'] for f in stage3['files']}
    assert sources['instructions.json'] == 'exports/interpreter/instructions.json'
    assert sources['robots.csv'] == 'rescue/frozen/abc123/stage3/robots.csv'


def test_submission_refuses_missing_files_and_silent_rebuilds(tmp_path):
    from edgeai_system_manager.submission import assemble
    run = submission_run(tmp_path)
    assemble(run, 1)
    with pytest.raises(ValueError, match='exists'):
        assemble(run, 1)
    assert assemble(run, 1, replace=True)['stage'] == 1
    (run / 'exports/interpreter/llm_outputs.json').unlink()
    with pytest.raises(ValueError, match='llm_outputs.json'):
        assemble(run, 3)
    (run / 'rescue/frozen/abc123/stage2/.complete').unlink()      # export not finished
    with pytest.raises(ValueError, match='stage2'):
        assemble(run, 2)


def test_operator_export_collects_stage1_without_ros(tmp_path):
    run = submission_run(tmp_path)
    result = subprocess.run(
        [sys.executable, str(ROOT / 'tools/competition_operator.py'), 'export', '--stage', '1',
         '--run-id', RUN, '--runs-root', str(tmp_path)],
        capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)['stage'] == 1
    assert (run / 'submission/stage1/targets.csv').is_file()


def test_freeze_crash_recovery_idempotency_and_tampering(tmp_path, schemas, monkeypatch):
    store = RunStore(tmp_path, RUN, {})
    transaction = Task1Transaction(store, schemas)
    grid, targets, manifest = fixture_snapshot()
    original = store.write

    def fail_manifest(relative, value):
        if relative == 'manifest.json':
            raise OSError('simulated disk failure')
        original(relative, value)

    monkeypatch.setattr(store, 'write', fail_manifest)
    with pytest.raises(OSError):
        transaction.commit(grid, targets, manifest, 'map-12345678', 1, targets['revision'],
                           'team_declared_complete')
    assert not store.path('manifest.json').exists()
    monkeypatch.setattr(store, 'write', original)
    recovered = transaction.recover()
    assert recovered['task1']['map_revision'] == 1
    repeated = transaction.commit(grid, targets, manifest, 'map-12345678', 1,
                                  targets['revision'], 'team_declared_complete')
    assert repeated == recovered
    with pytest.raises(ValueError, match='different snapshot'):
        transaction.commit(grid, targets, manifest, 'map-12345678', 2,
                           targets['revision'], 'team_declared_complete')
    store.path('task1/map.pgm').write_bytes(b'corrupted')
    with pytest.raises(ValueError, match='changed'):
        transaction.recover()
    store.close()


def test_freeze_rejects_missing_map_and_mismatched_targets(tmp_path, schemas):
    store = RunStore(tmp_path, RUN, {})
    transaction = Task1Transaction(store, schemas)
    grid, targets, manifest = fixture_snapshot()
    for bad_grid, revision in [(None, targets['revision']), (grid, targets['revision'] + 1)]:
        with pytest.raises(ValueError):
            transaction.commit(bad_grid, targets, manifest, 'map-12345678', 1, revision,
                               'team_declared_complete')
    bad = copy.deepcopy(targets)
    bad['targets'][0]['marker_pose']['orientation']['w'] = 0.0
    with pytest.raises(ValueError, match='quaternion'):
        transaction.commit(grid, bad, manifest, 'map-12345678', 1, targets['revision'],
                           'team_declared_complete')
    assert not store.path('manifest.json').exists()
    assert not store.path('task1').exists()
    store.close()
