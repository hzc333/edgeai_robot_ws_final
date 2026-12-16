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
Collect one stage's submission package from where the nodes export it (final rulebook 7).

The files come from three places in a run directory:

* Stage 1: task1/ (map.pgm, map.yaml, targets.csv, robots.csv), written at the freeze.
* Stage 2 and 3: the rescue coordinator's evidence directory,
  rescue/frozen/<evidence>/stage2 or stage3 (/edge/export_rescue_results).
* Stage 3: exports/interpreter/ (instructions.json, llm_outputs.json,
  /edge/export_interpreter_records).

They are copied unchanged into submission/stage<N>/ with submission.json (source and
sha256 of each file) and zipped as submission/stage<N>.zip for the transfer. Nothing is
converted: the organizers have not published the file schemas yet; a conversion would go
here, not into the nodes' exports.
"""

from datetime import datetime, timezone
import csv
import hashlib
import io
import json
from pathlib import Path
import shutil
import uuid

import yaml

OFFICIAL_ROBOT_IDS = ('R1_grumpy', 'R2_bashful', 'R3_dopey', 'R4_happy_wheels')
OFFICIAL_BY_NAME = {
    'Grumpy': 'R1_grumpy',
    'Bashful': 'R2_bashful',
    'Dopey': 'R3_dopey',
    'Happy': 'R4_happy_wheels',
    'Happy-wheels': 'R4_happy_wheels',
}
DEFAULT_ROBOT_ID_MAP = {
    'robot_1': 'R1_grumpy',
    'robot_2': 'R2_bashful',
    'robot_3': 'R3_dopey',
    'robot_4': 'R4_happy_wheels',
}
OFFICIAL_STAGE_DIR_NAMES = {1: 'stage_1', 2: 'stage_2', 3: 'stage_3'}
OFFICIAL_HEADERS = {
    'targets.csv': ('target_id', 'marker_id', 'target_type', 'x', 'y', 'robots_required'),
    'robots.csv': ('robot_id', 'x', 'y', 'yaw', 'status'),
    'task_allocation.csv': ('task_id', 'target_id', 'robot_ids', 'time_s', 'action'),
    'rescue_results.csv': ('task_id', 'target_id', 'robot_ids', 'status', 'completion_time_s'),
}

# Stage -> (file, the directory it comes from: 'task1' | 'rescue' | 'interpreter').
STAGE_FILES = {
    1: (('map.pgm', 'task1'), ('map.yaml', 'task1'), ('targets.csv', 'task1'),
        ('robots.csv', 'task1')),
    2: (('task_allocation.csv', 'rescue'), ('rescue_results.csv', 'rescue'),
        ('robots.csv', 'rescue')),
    3: (('instructions.json', 'interpreter'), ('llm_outputs.json', 'interpreter'),
        ('task_updates.json', 'rescue'), ('rescue_results.csv', 'rescue'),
        ('robots.csv', 'rescue')),
}


def _sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def rescue_stage_dir(run_dir, stage):
    """Return the coordinator's completed stage<N> export directory of the run."""
    found = sorted(path.parent for path in
                   Path(run_dir).glob(f'rescue/frozen/*/stage{stage}/.complete'))
    if len(found) != 1:
        raise ValueError(f'expected one completed rescue/frozen/*/stage{stage} export, '
                         f'found {len(found)}')
    return found[0]


def source_dirs(run_dir, stage, rescue=None, interpreter=None):
    """Return the directories the stage's files come from (given ones, else the defaults)."""
    run_dir = Path(run_dir)
    kinds = {kind for _, kind in STAGE_FILES[stage]}
    dirs = {'task1': run_dir / 'task1',
            'interpreter': Path(interpreter) if interpreter
            else run_dir / 'exports' / 'interpreter'}
    if 'rescue' in kinds:
        dirs['rescue'] = Path(rescue) if rescue else rescue_stage_dir(run_dir, stage)
    return {kind: dirs[kind] for kind in kinds}


def assemble(run_dir, stage, rescue=None, interpreter=None, replace=False):
    """
    Copy the stage's files into submission/stage<N>/ and zip it; return the manifest.

    Raises ValueError when a file is missing, or when the package exists and not `replace`.
    """
    if stage not in STAGE_FILES:
        raise ValueError(f'stage must be 1, 2 or 3, got {stage!r}')
    run_dir = Path(run_dir).resolve()
    dirs = source_dirs(run_dir, stage, rescue, interpreter)
    sources = [(name, dirs[kind] / name) for name, kind in STAGE_FILES[stage]]
    missing = [str(path) for _, path in sources if not path.is_file()]
    if missing:
        raise ValueError(f'stage {stage} files missing: {missing}')
    root = run_dir / 'submission'
    target = root / f'stage{stage}'
    if target.exists() and not replace:
        raise ValueError(f'{target} exists; pass replace to rebuild it')
    staging = root / f'.stage{stage}-pending'
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)
    files = []
    for name, path in sources:
        shutil.copyfile(path, staging / name)
        files.append({'name': name, 'source': str(path.relative_to(run_dir))
                      if path.is_relative_to(run_dir) else str(path),
                      'sha256': _sha256(staging / name), 'size_bytes': path.stat().st_size})
    manifest = {'run_id': run_dir.name, 'stage': stage,
                'created_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
                'files': files}
    (staging / 'submission.json').write_text(json.dumps(manifest, indent=1) + '\n')
    if target.exists():
        shutil.rmtree(target)
    staging.rename(target)
    archive = shutil.make_archive(str(root / f'stage{stage}'), 'zip', target)
    manifest['directory'], manifest['archive'] = str(target), archive
    return manifest


def load_official_robot_map(config_dir=None):
    """Return {internal_robot_id: official_id} from robot_aliases.yaml or default R1-R4."""
    mapping = dict(DEFAULT_ROBOT_ID_MAP)
    if config_dir is not None:
        aliases_path = Path(config_dir) / 'real_robot' / 'robot_aliases.yaml'
        if aliases_path.is_file():
            data = yaml.safe_load(aliases_path.read_text(encoding='utf-8')) or {}
            aliases = data.get('aliases', data)
            if isinstance(aliases, dict):
                loaded = {}
                for name, official_id in OFFICIAL_BY_NAME.items():
                    rid = aliases.get(name)
                    if isinstance(rid, str) and rid and rid not in loaded:
                        loaded[rid] = official_id
                if loaded:
                    mapping.update(loaded)
    for official_id in OFFICIAL_ROBOT_IDS:
        mapping.setdefault(official_id, official_id)
    return mapping


def _format_csv(fields, rows):
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator='\n')
    writer.writerow(fields)
    writer.writerows(rows)
    return stream.getvalue().encode('utf-8')


def _map_robot_id(raw_id, robot_map):
    rid = (raw_id or '').strip()
    if not rid:
        return ''
    return robot_map.get(rid, rid)


def _split_robot_ids(raw_field, robot_map):
    text = (raw_field or '').strip()
    if not text:
        return []
    if text.startswith('['):
        parsed = json.loads(text)
        return [_map_robot_id(str(item), robot_map) for item in parsed if str(item).strip()]
    return [_map_robot_id(part, robot_map) for part in text.split(';') if part.strip()]


def _convert_targets_csv(src_path):
    """Convert internal Stage 1 targets.csv to official (target_id,marker_id,target_type,x,y,robots_required)."""
    if not src_path.is_file():
        return _format_csv(OFFICIAL_HEADERS['targets.csv'], ())
    text = src_path.read_text(encoding='utf-8')
    reader = csv.DictReader(io.StringIO(text))
    rows = []
    for raw in reader:
        target_id = (raw.get('target_id') or '').strip()
        if not target_id:
            continue
        target_type = (raw.get('target_type') or raw.get('type') or '').strip()
        x = (raw.get('x') or raw.get('x_m') or '').strip()
        y = (raw.get('y') or raw.get('y_m') or '').strip()
        req = (raw.get('robots_required') or '').strip()
        if not req:
            req = '2' if target_type == 'cooperative' else '1'
        rows.append((target_id, (raw.get('marker_id') or '').strip(), target_type, x, y, req))
    return _format_csv(OFFICIAL_HEADERS['targets.csv'], rows)


def _official_robot_status(raw_status, has_pose):
    if not has_pose:
        return 'pose_unavailable'
    status = (raw_status or '').strip().lower()
    if status in ('unavailable', 'pose_unavailable', 'offline', ''):
        return 'pose_unavailable'
    if status in ('error', 'fault', 'failed', 'safety_stop', 'estop'):
        return 'failed'
    if status in ('stopped', 'standby', 'safe', 'holding', 'idle', 'paused'):
        return 'stopped'
    return status


def _convert_robots_csv(src_path, robot_map):
    """Convert internal robots.csv to official 4-row (robot_id,x,y,yaw,status)."""
    parsed = {}
    if src_path.is_file():
        reader = csv.DictReader(io.StringIO(src_path.read_text(encoding='utf-8')))
        for raw in reader:
            rid = _map_robot_id(raw.get('robot_id'), robot_map)
            if not rid:
                continue
            x = (raw.get('x') or raw.get('x_m') or '').strip()
            y = (raw.get('y') or raw.get('y_m') or '').strip()
            yaw = (raw.get('yaw') or raw.get('yaw_rad') or '').strip()
            has_pose = bool(x and y and yaw)
            status = _official_robot_status(raw.get('status'), has_pose)
            if status == 'pose_unavailable':
                x = y = yaw = ''
            parsed[rid] = (rid, x, y, yaw, status)
    rows = [parsed.get(rid, (rid, '', '', '', 'pose_unavailable')) for rid in OFFICIAL_ROBOT_IDS]
    return _format_csv(OFFICIAL_HEADERS['robots.csv'], rows)


def _convert_task_allocation_csv(src_path, robot_map):
    """Convert internal task_allocation.csv to official (task_id,target_id,robot_ids,time_s,action)."""
    if not src_path.is_file():
        return _format_csv(OFFICIAL_HEADERS['task_allocation.csv'], ())
    reader = csv.DictReader(io.StringIO(src_path.read_text(encoding='utf-8')))
    rows = []
    for raw in reader:
        target_id = (raw.get('target_id') or '').strip()
        task_id = (raw.get('task_id') or target_id).strip()
        robot_ids = json.dumps(_split_robot_ids(raw.get('robot_ids'), robot_map))
        time_s = (raw.get('time_s') or '').strip()
        action = (raw.get('action') or 'ASSIGN').strip()
        rows.append((task_id, target_id, robot_ids, time_s, action))
    return _format_csv(OFFICIAL_HEADERS['task_allocation.csv'], rows)


def _official_rescue_status(raw_status):
    status = (raw_status or '').strip().lower()
    if status in ('completed', 'provisional'):
        return 'completed'
    if status == 'failed':
        return 'failed'
    return 'incomplete'


def _convert_rescue_results_csv(src_path, robot_map):
    """Convert internal rescue_results.csv to official (task_id,target_id,robot_ids,status,completion_time_s)."""
    if not src_path.is_file():
        return _format_csv(OFFICIAL_HEADERS['rescue_results.csv'], ())
    reader = csv.DictReader(io.StringIO(src_path.read_text(encoding='utf-8')))
    rows = []
    for raw in reader:
        target_id = (raw.get('target_id') or '').strip()
        task_id = (raw.get('task_id') or raw.get('step_id') or target_id).strip()
        robot_ids = json.dumps(_split_robot_ids(raw.get('robot_ids'), robot_map))
        status = _official_rescue_status(raw.get('status'))
        completion = (raw.get('completion_time_s') or raw.get('completed_at_s') or '').strip()
        if status != 'completed':
            completion = ''
        rows.append((task_id, target_id, robot_ids, status, completion))
    return _format_csv(OFFICIAL_HEADERS['rescue_results.csv'], rows)


def _official_rescue_dir(run_dir, stage, rescue=None):
    if rescue is not None:
        return Path(rescue)
    completed = sorted(p.parent for p in Path(run_dir).glob(f'rescue/frozen/*/stage{stage}/.complete'))
    if completed:
        return completed[-1]
    partial = sorted(Path(run_dir).glob(f'rescue/frozen/*/stage{stage}'))
    return partial[-1] if partial else Path(run_dir) / 'rescue' / f'stage{stage}'


def check_submission_dir(dest_dir):
    """Verify create/write/read/remove permissions in the Edge Container submission folder."""
    dest = Path(dest_dir)
    dest.mkdir(parents=True, exist_ok=True)
    probe = dest / f'.rw_check_{uuid.uuid4().hex[:8]}.tmp'
    token = f'edgeai-rw-check-{uuid.uuid4().hex}\n'
    probe.write_text(token, encoding='utf-8')
    try:
        read_back = probe.read_text(encoding='utf-8')
        if read_back != token:
            raise OSError(f'read-back mismatch in {probe}')
    finally:
        if probe.exists():
            probe.unlink()
    return {'directory': str(dest), 'writable': True, 'readable': True, 'removable': True}


def export_official(run_dir, stage, dest_dir, rescue=None, interpreter=None, *,
                    config_dir=None, allow_incomplete=True, replace=True):
    """
    Export one stage in the official 15 Dec Submission Interface Guide format directly
    into ``dest_dir`` (e.g. ``/root/competition_submissions/Team1/stage_1``), without ZIP.
    """
    if stage not in STAGE_FILES:
        raise ValueError(f'stage must be 1, 2 or 3, got {stage!r}')
    run_dir = Path(run_dir).resolve()
    dest = Path(dest_dir)
    if dest.exists() and any(dest.iterdir()) and not replace:
        raise ValueError(f'{dest} is non-empty; pass replace=True to overwrite')
    dest.mkdir(parents=True, exist_ok=True)

    robot_map = load_official_robot_map(config_dir)
    dirs = {
        'task1': run_dir / 'task1',
        'interpreter': Path(interpreter) if interpreter else run_dir / 'exports' / 'interpreter',
        'rescue': _official_rescue_dir(run_dir, stage, rescue) if stage in (2, 3) else run_dir,
    }
    exported = []
    missing = []
    for filename, kind in STAGE_FILES[stage]:
        src = dirs[kind] / filename
        out = dest / filename
        if filename in ('map.pgm', 'map.yaml'):
            if src.is_file():
                shutil.copyfile(src, out)
                exported.append({'name': filename, 'sha256': _sha256(out), 'size_bytes': out.stat().st_size})
            elif allow_incomplete:
                missing.append(filename)
            else:
                raise ValueError(f'stage {stage} file missing: {src}')
            continue
        if filename in ('instructions.json', 'llm_outputs.json', 'task_updates.json'):
            if src.is_file():
                data = json.loads(src.read_text(encoding='utf-8'))
                if isinstance(data, dict):
                    key = Path(filename).stem
                    legacy_key = 'updates' if filename == 'task_updates.json' else key
                    data = data.get(legacy_key, [])
                if not isinstance(data, list):
                    raise ValueError(f'{src} must be a JSON array, got {type(data).__name__}')
                payload = (json.dumps(data, ensure_ascii=False, indent=2) + '\n').encode('utf-8')
            elif allow_incomplete:
                payload = b'[]\n'
                missing.append(filename)
            else:
                raise ValueError(f'stage {stage} file missing: {src}')
            out.write_bytes(payload)
            exported.append({'name': filename, 'sha256': _sha256(out), 'size_bytes': out.stat().st_size})
            continue
        if not src.is_file():
            if not allow_incomplete:
                raise ValueError(f'stage {stage} file missing: {src}')
            missing.append(filename)
        if filename == 'targets.csv':
            payload = _convert_targets_csv(src)
        elif filename == 'robots.csv':
            payload = _convert_robots_csv(src, robot_map)
        elif filename == 'task_allocation.csv':
            payload = _convert_task_allocation_csv(src, robot_map)
        elif filename == 'rescue_results.csv':
            payload = _convert_rescue_results_csv(src, robot_map)
        else:
            raise ValueError(f'unexpected submission file: {filename}')
        out.write_bytes(payload)
        exported.append({'name': filename, 'sha256': _sha256(out), 'size_bytes': out.stat().st_size})

    return {
        'run_id': run_dir.name,
        'stage': stage,
        'directory': str(dest),
        'files': exported,
        'missing_sources': missing,
        'incomplete': bool(missing),
    }
