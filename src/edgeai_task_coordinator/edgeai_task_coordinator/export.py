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

"""Export frozen rescue evidence for one competition stage."""

import csv
from io import StringIO
import json
import math
import re

from edgeai_common.config import ConfigurationError, find_config_dir, load_yaml
from edgeai_robot_interfaces.msg import RobotState
import yaml

from .stage3 import PROVISIONAL_DWELL_DETAIL

MODES = {getattr(RobotState, name): name[len('MODE_'):].lower()
         for name in dir(RobotState) if name.startswith('MODE_')}


OFFICIAL_IDS = {
    'Grumpy': 'R1_grumpy', 'Bashful': 'R2_bashful',
    'Dopey': 'R3_dopey', 'Happy': 'R4_happy_wheels',
}


def _official_ids(config_dir):
    try:
        path = find_config_dir(config_dir) / 'real_robot' / 'robot_aliases.yaml'
        data = load_yaml(path)
    except (ConfigurationError, yaml.YAMLError) as error:
        raise ValueError(f'Invalid robot alias configuration: {error}') from error
    aliases = data.get('aliases', data)
    if not isinstance(aliases, dict):
        raise ValueError(f'Expected robot aliases in {path}')
    mapping = {}
    for name, official in OFFICIAL_IDS.items():
        rid = aliases.get(name)
        if rid is None:
            continue
        if not isinstance(rid, str) or not rid or rid in mapping:
            raise ValueError(f'Invalid or ambiguous robot alias for {name} in {path}')
        mapping[rid] = official
    return mapping


def _task_updates(records, elapsed, official):
    """Match each accepted step to its own dispatch, even across revisions and retries."""
    updates = []
    current = {}
    positions = {}
    transfers = {}
    for record in records:
        event = record['type']
        if event == 'MISSION_UPDATED':
            mission = record['mission_id']
            # The interpreter splits a transfer plus source modification into two requests.
            update_id = record['update_id']
            instruction = re.fullmatch(r'(mission-[0-9a-f]{32})-2', update_id)
            instruction_id = instruction[1] if instruction else update_id
            unavailable = record.get('unavailable_robot_ids', [])
            if unavailable:
                updates.append({
                    'instruction_id': instruction_id, 'task_id': mission,
                    'time_s': elapsed(record), 'action': 'MODIFY', 'robot_ids': [],
                    'requirements': {'unavailable_robot_ids': [official(r) for r in unavailable]},
                })
                for sid in record.get('displaced_steps', []):
                    transfers[mission, sid] = instruction_id
            for target in record.get('virtual_targets', []):
                positions[mission, target['target_id']] = target['position']
            for step in record['steps']:
                sid = step['step_id']
                key = mission, sid
                previous = current.get(key)
                transfers.pop(key, None)
                if step['operation'] == 'CANCEL' and previous:
                    row = dict(previous, instruction_id=instruction_id, time_s=elapsed(record),
                               action='CANCEL')
                else:
                    requirements = {k: v for k, v in step.items()
                                    if k not in ('operation', 'step_id')}
                    for field in ('required_robot_ids', 'excluded_robot_ids'):
                        if field in requirements:
                            requirements[field] = [official(r) for r in requirements[field]]
                    position = positions.get((mission, step.get('target_id')))
                    if position is not None:
                        requirements['position'] = position
                    row = {'instruction_id': instruction_id, 'task_id': sid,
                           'time_s': elapsed(record), 'action': step['operation'],
                           'requirements': requirements, 'robot_ids': []}
                current[key] = row
                updates.append(row)
                for source in step.get('release_step_ids', []):
                    transfers[mission, source] = instruction_id
        elif event == 'ASSIGNED':
            key = record['mission_id'], record['step_id']
            row = current.get(key)
            if row is None:
                # A legacy MissionPlan has no separate update event.
                row = {'instruction_id': record['mission_id'], 'action': 'ADD',
                       'requirements': {'target_id': record['target_id'],
                                        'robot_count': len(record['robot_ids'])},
                       'time_s': elapsed(record)}
                updates.append(row)
            elif row['robot_ids']:
                row = dict(row, action='MODIFY', time_s=elapsed(record))
                updates.append(row)
            if key in transfers:
                row['instruction_id'] = transfers.pop(key)
            row.update(task_id=record['task_id'],
                       robot_ids=[official(r) for r in record['robot_ids']])
            current[key] = row
    return updates


def _csv(journal, filename, fields, rows):
    stream = StringIO()
    writer = csv.writer(stream)
    writer.writerow(fields)
    writer.writerows(rows)
    journal.atomic_text(filename, stream.getvalue())


def export_stage(journal, stage, started, targets, robots, mission_state=None, *,
                 config_dir=None):
    """Export a stage idempotently without changing the underlying event stream."""
    name = 'stage2' if stage == 1 else 'stage3'
    directory = journal.directory / name
    directory.mkdir(exist_ok=True)
    if (directory / '.complete').exists():
        return directory
    records = [r for line in (journal.directory / 'events.jsonl').read_text().splitlines()
               if (r := json.loads(line)).get('scoring_stage') == stage]

    mapping = _official_ids(config_dir)

    def official(rid):
        if rid not in mapping:
            raise ValueError(f'Missing official robot ID for {rid} in robot_aliases.yaml')
        return mapping[rid]

    def elapsed(record):
        return round(max(0.0, record['sim_time'] - started), 6)

    assignment_fields = ('time_s', 'mission_id', 'step_id', 'target_id', 'task_id', 'robot_ids')
    assignments = []
    results = {}
    if stage == 1:
        results = {('', target, target): ('pending', '', '', '') for target in targets}
    missions = {}
    for r in records:
        event = r['type']
        if event == 'MISSION_TERMINATED':
            state = r['mission_state']
            missions[state['mission_id']] = state
            continue
        if event == 'MISSION_UPDATED':
            for step in r['steps']:
                if step.get('operation') == 'CANCEL':
                    continue
                key = (r['mission_id'], step['step_id'], step['target_id'])
                results[key] = ('pending', '', '', '')
            continue
        key = (r['mission_id'], r['step_id'] or r['target_id'], r['target_id'])
        robot_ids = ';'.join(official(rid) for rid in r['robot_ids'])
        if stage == 1 and event == 'ASSIGNED':
            assignments.append((elapsed(r), r['mission_id'], r['step_id'], r['target_id'],
                                r['task_id'], robot_ids))
        if event in ('ASSIGNED', 'COMPLETED', 'FAILED', 'CANCELLED', 'PROVISIONAL_DWELL_MET'):
            status = {'ASSIGNED': 'ongoing', 'PROVISIONAL_DWELL_MET': 'provisional'}.get(
                event, event.lower())
            results[key] = (status, r['task_id'], robot_ids,
                            elapsed(r) if status in ('completed', 'provisional') else '')
    if stage == 2 and mission_state:
        missions[mission_state['mission_id']] = mission_state
    states = ('pending', 'pending', 'ongoing', 'completed', 'failed', 'blocked', 'cancelled')
    for mission_id, state in missions.items():
        for step in state['steps']:
            key = (mission_id, step['step_id'], step['target_id'])
            status = states[step['state']]
            completed = ''
            if status == 'completed':
                if step['reason']['detail'] == PROVISIONAL_DWELL_DETAIL:
                    status = 'provisional'
                completion = step['completed_at']
                stamp = completion['sec'] + completion['nanosec'] * 1e-9
                completed = (elapsed({'sim_time': stamp}) if stamp else
                             results.get(key, ('', '', '', ''))[3])
            robot_ids = ';'.join(official(rid) for rid in step['robot_ids'])
            results[key] = (status, step['task_id'], robot_ids, completed)
    fleet = {official(rid): robot for rid, robot in robots.items()}
    if stage == 1:
        _csv(journal, f'{name}/task_allocation.csv', assignment_fields, assignments)
    else:
        journal.atomic(f'{name}/task_updates.json', _task_updates(records, elapsed, official))
    _csv(journal, f'{name}/rescue_results.csv', (
        'mission_id', 'step_id', 'target_id', 'status', 'task_id', 'robot_ids',
        'completed_at_s',
    ), ((*key, *row) for key, row in sorted(results.items())))
    _csv(journal, f'{name}/robots.csv', ('robot_id', 'x_m', 'y_m', 'yaw_rad', 'status'), (
        (rid, r.x, r.y, r.yaw, MODES.get(r.mode, 'unknown')) if r and r.localized and all(
            math.isfinite(value) for value in (r.x, r.y, r.yaw))
        else (rid, '', '', '', 'unavailable') for rid, r in sorted(fleet.items())))
    journal.atomic_text(f'{name}/.complete', '')
    return directory
