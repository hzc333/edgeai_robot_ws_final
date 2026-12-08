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
import hashlib
import json
from pathlib import Path
import shutil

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
