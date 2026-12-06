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

from edgeai_robot_interfaces.msg import RobotState

from .stage3 import PROVISIONAL_DWELL_DETAIL

MODES = {getattr(RobotState, name): name[len('MODE_'):].lower()
         for name in dir(RobotState) if name.startswith('MODE_')}


def _csv(journal, filename, fields, rows):
    stream = StringIO()
    writer = csv.writer(stream)
    writer.writerow(fields)
    writer.writerows(rows)
    journal.atomic_text(filename, stream.getvalue())


def export_stage(journal, stage, started, targets, robots, mission_state=None):
    """Export a stage idempotently without changing the underlying event stream."""
    name = 'stage2' if stage == 1 else 'stage3'
    directory = journal.directory / name
    directory.mkdir(exist_ok=True)
    if (directory / '.complete').exists():
        return directory
    records = [r for line in (journal.directory / 'events.jsonl').read_text().splitlines()
               if (r := json.loads(line)).get('scoring_stage') == stage]

    def elapsed(record):
        return round(max(0.0, record['sim_time'] - started), 6)

    assignment_fields = ('time_s', 'mission_id', 'step_id', 'target_id', 'task_id', 'robot_ids')
    assignments = []
    results = {}
    if stage == 1:
        results = {('', target, target): ('pending', '', '', '') for target in targets}
    updates = []
    missions = {}
    for r in records:
        event = r['type']
        if event == 'MISSION_TERMINATED':
            state = r['mission_state']
            missions[state['mission_id']] = state
            continue
        if event == 'MISSION_UPDATED':
            updates.append(dict(r, time_s=elapsed(r)))
            for step in r['steps']:
                if step.get('operation') == 'CANCEL':
                    continue
                key = (r['mission_id'], step['step_id'], step['target_id'])
                results[key] = ('pending', '', '', '')
            continue
        key = (r['mission_id'], r['step_id'] or r['target_id'], r['target_id'])
        robot_ids = ';'.join(r['robot_ids'])
        if event == 'ASSIGNED':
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
            results[key] = (status, step['task_id'], ';'.join(step['robot_ids']), completed)
    if stage == 1:
        _csv(journal, f'{name}/task_allocation.csv', assignment_fields, assignments)
    else:
        journal.atomic(f'{name}/task_updates.json', {
            'version': 1, 'run_id': journal.identity['run_id'], 'updates': updates,
            'assignments': [dict(zip(assignment_fields, row)) for row in assignments],
        })
    _csv(journal, f'{name}/rescue_results.csv', (
        'mission_id', 'step_id', 'target_id', 'status', 'task_id', 'robot_ids',
        'completed_at_s',
    ), ((*key, *row) for key, row in sorted(results.items())))
    _csv(journal, f'{name}/robots.csv', ('robot_id', 'x_m', 'y_m', 'yaw_rad', 'status'), (
        (rid, r.x, r.y, r.yaw, MODES.get(r.mode, 'unknown')) if r and r.localized and all(
            math.isfinite(value) for value in (r.x, r.y, r.yaw))
        else (rid, '', '', '', 'unavailable') for rid, r in robots.items()))
    journal.atomic_text(f'{name}/.complete', '')
    return directory
