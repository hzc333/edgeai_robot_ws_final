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

"""Local Stage 3 update inputs and parking layout for updated rescue tasks."""

from dataclasses import dataclass
from itertools import combinations
import json
import math

from .model import Target
from .scheduling import footprint, polygon_gap


MAX_STAGE3_ROBOTS = 3
PROVISIONAL_DWELL_S = 10.0
PROVISIONAL_DWELL_DETAIL = 'Stage 3 provisional assistance dwell met'


def scoring_radius(count):
    """Draft distances and the provisional radius for extra assistance."""
    return 0.5 if count == 1 else 0.7


@dataclass(frozen=True)
class VirtualTarget:
    """A new target in the shared map frame, resolved and validated upstream."""

    target_id: str
    position: tuple


@dataclass(frozen=True)
class StepUpdate:
    """Addition, replacement or cancellation of a Stage 3 step."""

    operation: str
    step_id: str
    target_id: str = ''
    robot_count: int = 0
    required_robot_ids: tuple = ()
    predecessor_step_ids: tuple = ()
    priority: int = 0
    release_step_ids: tuple = ()
    excluded_robot_ids: tuple = ()
    waypoints: tuple = ()


def parse_update(payload):
    """Parse the versioned payload without accepting arbitrary goal or motion fields."""
    data = json.loads(payload)
    if (not isinstance(data, dict) or type(data.get('version')) is not int
            or data['version'] != 1
            or data.keys() - {'version', 'steps', 'virtual_targets', 'unavailable_robot_ids'}
            or not isinstance(data.get('steps', []), list)
            or not isinstance(data.get('virtual_targets', []), list)):
        raise ValueError('expected version 1 with steps or unavailable_robot_ids')
    unavailable = data.get('unavailable_robot_ids', [])
    if not isinstance(unavailable, list) or not all(isinstance(r, str) for r in unavailable):
        raise ValueError('expected unavailable_robot_ids to be an array of IDs')
    steps = []
    for row in data.get('steps', []):
        if not isinstance(row, dict):
            raise ValueError('each step must be an object')
        row = dict(row)
        operation = row.get('operation')
        if (not isinstance(row.get('step_id'), str) or not row['step_id']
                or operation not in ('ADD', 'MODIFY', 'CANCEL')):
            raise ValueError('expected ADD, MODIFY or CANCEL with a nonempty step_id')
        if operation == 'CANCEL':
            if row.keys() != {'operation', 'step_id'}:
                raise ValueError('CANCEL only accepts operation and step_id')
            steps.append(StepUpdate(**row))
            continue
        if not isinstance(row.get('target_id'), str) or not row['target_id']:
            raise ValueError('ADD and MODIFY require a nonempty target_id')
        points = row.get('waypoints', [])
        if not isinstance(points, list) or not all(isinstance(p, list) for p in points):
            raise ValueError('waypoints must be an array of [x, y] points')
        row['waypoints'] = tuple(tuple(point) for point in points)
        for key in ('required_robot_ids', 'excluded_robot_ids', 'predecessor_step_ids',
                    'release_step_ids'):
            if key in row:
                values = row[key]
                if (not isinstance(values, list) or not all(
                        isinstance(value, str) and value for value in values)):
                    raise ValueError(f'{key} must be an array of nonempty IDs')
                row[key] = tuple(values)
        steps.append(StepUpdate(**row))
    targets = []
    for row in data.get('virtual_targets', []):
        if (not isinstance(row, dict) or row.keys() != {'target_id', 'position'}
                or not isinstance(row['target_id'], str) or not isinstance(row['position'], list)):
            raise ValueError('expected virtual target_id and a map [x, y] position')
        targets.append(VirtualTarget(row['target_id'], tuple(row['position'])))
    return steps, targets, tuple(unavailable)


def plan_slots(target_id, center, count, rules, grid, settings, *, fixed=(), allow_slot=None):
    """Find a bounded, deterministic layout of map-safe stopping positions."""
    cell = grid.cell(center)
    if not (0 <= cell[0] < grid.width and 0 <= cell[1] < grid.height):
        raise ValueError(f'{target_id}: target outside the shared map')
    radius = scoring_radius(count)
    # Reserve room for the coordinator's shifted stopping point and arrival tolerance.
    extent = radius - rules.tolerance
    if extent <= 0:
        raise ValueError(f'{target_id}: stopping tolerance leaves no room in the rescue region')
    if fixed:
        if any(math.dist(pose[:2], center) + rules.tolerance > radius for pose in fixed):
            raise ValueError(f'{target_id}: existing parking lies outside the rescue region')
        grid.validate_parking([Target(target_id, 0, center, radius, len(fixed), 0, fixed)],
                              settings)
    poses = [(center[0], center[1], yaw) for yaw in (0.0, math.pi / 2)] if count == 1 else []
    for fraction in (0.65, 1.0):
        for i in range(8):
            angle = i * math.pi / 4
            poses.append((center[0] + extent * fraction * math.cos(angle),
                          center[1] + extent * fraction * math.sin(angle),
                          (angle + math.pi) % (2 * math.pi)))
    safe = []
    for pose in poses:
        if allow_slot and not allow_slot(pose):
            continue
        if not grid.free(grid.cell(pose[:2])):
            continue
        try:
            grid.validate_parking([Target(target_id, 0, center, radius, 1, 0, (pose,))], settings)
        except ValueError:
            continue
        safe.append((pose, footprint(*pose, settings)))
    margin = settings.entry_clearance_m + 2 * rules.arrival
    fixed_footprints = tuple((pose, footprint(*pose, settings)) for pose in fixed)
    for extra in combinations(safe, count - len(fixed)):
        layout = fixed_footprints + extra
        if all(polygon_gap(a[1], b[1]) > margin for a, b in combinations(layout, 2)):
            slots = tuple(pose for pose, _ in layout)
            zones = [{'pose': {
                'position': {'x': x, 'y': y, 'z': 0.0},
                'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw/2), 'w': math.cos(yaw/2)},
            }} for x, y, yaw in slots]
            return {'center': center, 'slots': slots, 'zones': zones}
    raise ValueError(f'{target_id}: no safe parking layout for {count} robots')
