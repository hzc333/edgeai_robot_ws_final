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

"""
Organizer-approved map and target recovery after the Task 1 freeze (final rulebook section 9).

The organizers may supply missing targets or corrected target positions before Stage 2.
Their table replaces or adds rows of the frozen target list in a new revision under
recovery/; task1/targets.json, which Stage 1 is scored on, never changes. The table is a
CSV with a header row: target_id, marker_id, type (normal | cooperative), x_m, y_m and,
optionally, z_m and yaw_rad (the direction the marker faces, which places its rescue
zones). A new target needs yaw_rad; a corrected one keeps its yaw when none is given.

For a missing or unusable map they may supply a reference map: a ROS map_server YAML
with its image (PGM, or another format OpenCV reads), in the global frame the target list
uses. It replaces the frozen map as a new map revision; the target list in force is
carried over to that revision unchanged.
"""

import copy
import csv
import io
import math
from pathlib import Path

import yaml

REQUIRED = ('target_id', 'marker_id', 'type', 'x_m', 'y_m')
OPTIONAL = ('z_m', 'yaw_rad')
OFFICIAL_REQUIRED = ('target_id', 'marker_id', 'target_type', 'x', 'y')
OFFICIAL_OPTIONAL = ('robots_required', 'z', 'yaw')
# Marker centre height of a supplied target without z / z_m (15 Dec 2026 catalog: 20 cm).
DEFAULT_MARKER_Z_M = 0.20
# A supplied target has no observation behind it; its covariance marks it as given.
SUPPLIED_COVARIANCE = [0.0] * 36


def read_organizer_targets(text):
    """Parse the organizers' table (legacy or 16 Dec official format); return row dicts."""
    reader = csv.DictReader(io.StringIO(text))
    fields = [name.strip() for name in reader.fieldnames or ()]
    field_set = set(fields)
    official = 'target_type' in field_set or 'x' in field_set or 'robots_required' in field_set
    legacy = 'type' in field_set or 'x_m' in field_set
    if official and not legacy:
        required, allowed = OFFICIAL_REQUIRED, set(OFFICIAL_REQUIRED) | set(OFFICIAL_OPTIONAL)
        type_col, x_col, y_col, z_col, yaw_col = 'target_type', 'x', 'y', 'z', 'yaw'
    else:
        official = False
        required, allowed = REQUIRED, set(REQUIRED) | set(OPTIONAL)
        type_col, x_col, y_col, z_col, yaw_col = 'type', 'x_m', 'y_m', 'z_m', 'yaw_rad'
    missing = [name for name in required if name not in fields]
    unknown = [name for name in fields if name not in allowed]
    if missing or unknown:
        raise ValueError(f'recovery table columns: missing {missing}, unknown {unknown}')
    rows, seen = [], set()
    for number, raw in enumerate(reader, start=2):
        row = {key.strip(): (value or '').strip() for key, value in raw.items()}
        try:
            target = {'target_id': row['target_id'], 'marker_id': int(row['marker_id']),
                      'type': row[type_col], 'x': float(row[x_col]), 'y': float(row[y_col]),
                      'z': float(row[z_col]) if row.get(z_col) else None,
                      'yaw': float(row[yaw_col]) if row.get(yaw_col) else None,
                      'allow_default_yaw': official}
            req_robots = int(row['robots_required']) if row.get('robots_required') else None
        except ValueError as error:
            raise ValueError(f'recovery table line {number}: {error}')
        expected_robots = 1 if target['type'] == 'normal' else 2
        if (not target['target_id'] or target['marker_id'] < 0
                or target['type'] not in ('normal', 'cooperative')
                or (req_robots is not None and req_robots != expected_robots)
                or not all(math.isfinite(v) for v in (target['x'], target['y'])
                           if v is not None)
                or any(v is not None and not math.isfinite(v)
                       for v in (target['z'], target['yaw']))):
            raise ValueError(f'recovery table line {number}: invalid value')
        if target['target_id'] in seen:
            raise ValueError(f'recovery table line {number}: duplicate {target["target_id"]}')
        seen.add(target['target_id'])
        rows.append(target)
    if not rows:
        raise ValueError('recovery table has no targets')
    return rows


def _pose(x, y, z, yaw):
    return {'position': {'x': x, 'y': y, 'z': z},
            'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)}}


def rescue_zones(x, y, yaw, target_type, geometry):
    """Rescue zones of a marker facing `yaw`, as the target fusion places them."""
    rule = geometry[target_type]
    forward = float(rule['forward_offset_m'])
    lateral = [0.0] if target_type == 'normal' else [float(v) for v in rule['lateral_offsets_m']]
    zone_yaw = (yaw + math.pi + math.pi) % (2 * math.pi) - math.pi     # yaw + pi: facing it
    return [{'index': index,
             'pose': _pose(x + forward * math.cos(yaw) - offset * math.sin(yaw),
                           y + forward * math.sin(yaw) + offset * math.cos(yaw), 0.0, zone_yaw)}
            for index, offset in enumerate(lateral)]


def recovered_targets(document, rows, geometry, frozen_at):
    """
    Return (new target list, added IDs, corrected IDs) with the supplied rows applied.

    `document` is the target list in force; `geometry` the development rescue geometry
    (development_scenarios.yaml rescue_geometry) of its rescue_geometry version.
    """
    result = copy.deepcopy(document)
    result['revision'] = document['revision'] + 1
    result['frozen_at'] = frozen_at
    targets = {target['target_id']: target for target in result['targets']}
    markers = {target['marker_id']: target['target_id'] for target in result['targets']}
    added, corrected = [], []
    for row in rows:
        previous = targets.get(row['target_id'])
        owner = markers.get(row['marker_id'])
        if owner is not None and owner != row['target_id']:
            raise ValueError(f'marker {row["marker_id"]} already belongs to {owner}')
        yaw = row['yaw'] if row['yaw'] is not None else (
            previous['marker_yaw_rad'] if previous else (
                0.0 if row.get('allow_default_yaw') else None))
        if yaw is None:
            raise ValueError(f'{row["target_id"]}: a new target needs yaw_rad')
        yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        z = row['z'] if row['z'] is not None else (
            previous['marker_pose']['position']['z'] if previous else DEFAULT_MARKER_Z_M)
        target = {
            'target_id': row['target_id'], 'marker_id': row['marker_id'],
            'target_type': row['type'], 'marker_pose': _pose(row['x'], row['y'], z, yaw),
            'marker_yaw_rad': yaw, 'covariance': list(SUPPLIED_COVARIANCE),
            'rescue_zones': rescue_zones(row['x'], row['y'], yaw, row['type'], geometry),
            'observation_count': 1, 'confidence': 1.0, 'observed_by': ['organizer'],
            'eligible_for_basic_rescue': True}
        if previous is not None:
            markers.pop(previous['marker_id'], None)
            corrected.append(row['target_id'])
        else:
            added.append(row['target_id'])
        targets[row['target_id']] = target
        markers[row['marker_id']] = row['target_id']
    result['targets'] = sorted(targets.values(), key=lambda t: t['target_id'])
    return result, added, corrected


def _read_pgm(data):
    """Return (width, height, max value, pixel values) of a binary (P5) or ASCII (P2) PGM."""
    tokens, position = [], 0
    while len(tokens) < 4:
        while position < len(data) and data[position:position + 1].isspace():
            position += 1
        if data[position:position + 1] == b'#':
            position = data.index(b'\n', position) + 1
            continue
        end = position
        while end < len(data) and not data[end:end + 1].isspace():
            end += 1
        if end == position:
            raise ValueError('truncated PGM header')
        tokens.append(data[position:end])
        position = end
    magic, (width, height, maximum) = tokens[0], (int(v) for v in tokens[1:])
    if magic == b'P5':
        if maximum > 255:
            raise ValueError('16-bit PGM maps are not supported')
        pixels = data[position + 1:position + 1 + width * height]
    elif magic == b'P2':
        pixels = [int(v) for v in data[position:].split()]
    else:
        raise ValueError(f'not a PGM image ({magic!r})')
    if len(pixels) != width * height:
        raise ValueError('PGM pixel count does not match its size')
    return width, height, maximum, list(pixels)


def _read_image(path):
    """Return (width, height, max value, top-down grey values) of a map image."""
    data = Path(path).read_bytes()
    if data[:2] in (b'P5', b'P2'):
        return _read_pgm(data)
    import cv2      # only for images other than PGM
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f'cannot read map image {path}')
    return image.shape[1], image.shape[0], 255, [int(v) for v in image.flatten()]


def read_organizer_map(yaml_path):
    """
    Read a map_server map (YAML and image) into occupancy as nav_msgs/OccupancyGrid has it.

    Return a dict with width, height, resolution, origin_x, origin_y, origin_yaw and data
    (rows bottom-up, -1 unknown, 0..100 occupancy), or raise ValueError. Pixels convert as
    map_server does: occupancy p = (max - value) / max (value / max with negate), occupied
    above occupied_thresh, free below free_thresh; between them unknown (trinary) or
    scaled to 1..99 (scale).
    """
    yaml_path = Path(yaml_path)
    try:
        document = yaml.safe_load(yaml_path.read_text())
        image = yaml_path.parent / document['image']
        resolution = float(document['resolution'])
        origin = [float(v) for v in document['origin']]
        negate = int(document.get('negate', 0))
        occupied = float(document.get('occupied_thresh', 0.65))
        free = float(document.get('free_thresh', 0.25))
        mode = document.get('mode', 'trinary')
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f'map YAML {yaml_path.name}: {error}')
    if len(origin) != 3 or not all(math.isfinite(v) for v in (resolution, *origin)):
        raise ValueError('map YAML origin must be [x, y, yaw]')
    if resolution <= 0 or not 0 <= free < occupied <= 1 or mode not in ('trinary', 'scale'):
        raise ValueError('map YAML needs resolution > 0, 0 <= free_thresh < occupied_thresh'
                         ' <= 1 and mode trinary or scale')
    width, height, maximum, pixels = _read_image(image)
    data = []
    for row in range(height - 1, -1, -1):
        for value in pixels[row * width:(row + 1) * width]:
            p = value / maximum if negate else (maximum - value) / maximum
            if p > occupied:
                data.append(100)
            elif p < free:
                data.append(0)
            elif mode == 'scale':
                data.append(min(99, max(1, round(99 * (p - free) / (occupied - free)))))
            else:
                data.append(-1)
    return {'width': width, 'height': height, 'resolution': resolution,
            'origin_x': origin[0], 'origin_y': origin[1], 'origin_yaw': origin[2],
            'data': data}


def carried_targets(document, map_metadata, frozen_at):
    """Carry the target list in force, unchanged, to a new revision on the recovered map."""
    result = copy.deepcopy(document)
    result['revision'] = document['revision'] + 1
    result['frozen_at'] = frozen_at
    result['map'] = map_metadata
    return result
