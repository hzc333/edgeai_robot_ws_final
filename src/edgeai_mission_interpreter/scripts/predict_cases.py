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
Run the interpreter on a v1 case file and write one prediction per case.

Usage::

    python scripts/predict_cases.py CASES.yaml PREDICTIONS.jsonl [--mode MODE]

MODE is model, model_veto, stacked or rule; without it the config's mode is used.

Each prediction is ``{"id", "outcome", "codes", "steps"}`` as read by the
card 08 score report. Accepted plans go through the validator of
``edgeai_rescue_coordinator`` (the 2889ad2 logic) with the repository's
example target list, like card 05a did. A trace file
``PREDICTIONS.jsonl.trace.jsonl`` keeps, per case, the path taken, the raw
model text, the elapsed seconds and the completion token count; a
``.meta.json`` file records the settings. The model server must already be
running (``model_server``). Nothing is sent anywhere but 127.0.0.1.
"""

from __future__ import annotations

import argparse
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path[:0] = [str(HERE.parent), str(REPO / 'src' / 'edgeai_rescue_coordinator')]

from edgeai_mission_interpreter import load_config, load_policy, ModelInterpreter  # noqa: E402
from edgeai_rescue_coordinator.validator import (  # noqa: E402
    ACTION_RESCUE, PHASE_TASK2B, validate_mission)
import yaml  # noqa: E402


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frozen_targets(registry: dict[str, str], example: dict) -> dict:
    """Rewrite the example target list so it holds exactly the case's registry."""
    targets = copy.deepcopy(example)
    by_type = {t['target_type']: t for t in targets['targets']}
    targets['targets'] = []
    for i, (target_id, kind) in enumerate(registry.items(), 1):
        entry = copy.deepcopy(by_type[kind])
        entry.update(target_id=target_id, marker_id=i)
        targets['targets'].append(entry)
    return targets


def prediction(case: dict, registry: dict, result, example: dict, prompt: str) -> dict:
    if not result.ok:
        return {'id': case['id'], 'outcome': 'interpretation_failed',
                'codes': [i.code for i in result.issues], 'steps': []}
    targets = frozen_targets(registry, example)
    candidate = {
        'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': 'map'},
        'run_id': targets['run_id'], 'mission_id': 'card05b-' + case['id'],
        'map_id': targets['map']['map_id'], 'map_revision': targets['map']['revision'],
        'target_revision': targets['revision'], 'original_instruction': case['instruction'],
        'model_name': 'card05b', 'model_version': 'llm/05b-model', 'prompt_version': prompt,
        'valid': False,
        'steps': [{**{k: v for k, v in s.items() if k != 'action'}, 'action_type': ACTION_RESCUE}
                  for s in result.steps]}
    accepted, issues = validate_mission(
        candidate, targets, case.get('robots_available', 2), targets['run_id'],
        targets['map']['map_id'], targets['map']['revision'], targets['revision'], PHASE_TASK2B)
    return {'id': case['id'], 'outcome': 'accepted' if accepted else 'rejected_by_validator',
            'codes': sorted({i['code'] for i in issues}), 'steps': result.steps}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Predict a v1 case file.')
    parser.add_argument('cases', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--mode', choices=['rule', 'model', 'stacked', 'model_veto'])
    parser.add_argument('--scoring-window', action='store_true',
                        help='only the scoring window may run an isolated (held-out) set')
    args = parser.parse_args(argv)
    if 'heldout' in str(args.cases.resolve()) and not args.scoring_window:
        parser.error('isolated (held-out) sets are run only by the scoring window')
    if args.out.exists():
        parser.error(f'{args.out} exists; choose a new file')
    overrides = {'mode': args.mode} if args.mode else {}
    config = load_config(**overrides)
    policy = load_policy()
    interp = ModelInterpreter(config)
    data = yaml.safe_load(args.cases.read_text(encoding='utf-8'))
    example = json.loads(
        (REPO / 'examples' / 'interfaces' / 'task1_targets.example.json').read_text('utf-8'))
    meta = {'cases': str(args.cases), 'cases_sha256': sha256(args.cases),
            'mode': config.mode, 'model': config.model, 'model_name': config.spec.name,
            'backend': config.backend(), 'threads': config.threads,
            'context': config.context, 'timeout_s': config.timeout_s, 'seed': config.seed,
            'cache_prompt': config.cache_prompt, 'n_gpu_layers': config.n_gpu_layers,
            'prompt_version': config.prompt_version,
            'prompt_sha256': hashlib.sha256(
                (HERE.parent / 'prompts' / f'{config.prompt_version}.txt').read_bytes()
            ).hexdigest(),
            'policy': asdict(policy), 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    trace_path = Path(str(args.out) + '.trace.jsonl')
    with open(args.out, 'w', encoding='utf-8') as out, \
            open(trace_path, 'w', encoding='utf-8') as trace:
        for n, case in enumerate(data['cases'], 1):
            registry = dict(data['registries'][case['registry']])
            begin = time.perf_counter()
            result = interp.interpret(case['instruction'], registry, policy)
            total = time.perf_counter() - begin
            pred = prediction(case, registry, result, example, config.prompt_version)
            out.write(json.dumps(pred, ensure_ascii=False) + '\n')
            out.flush()
            trace.write(json.dumps({
                'id': case['id'], 'path': interp.trace.path, 'seconds': total,
                'model_seconds': interp.trace.elapsed_s,
                'completion_tokens': interp.trace.completion_tokens,
                'raw': interp.trace.raw, 'result': result.to_dict()}, ensure_ascii=False) + '\n')
            trace.flush()
            print(f"{n}/{len(data['cases'])} {case['id']} {interp.trace.path} "
                  f"{total:.3f}s {pred['outcome']} {pred['codes']}", flush=True)
    meta['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
    Path(str(args.out) + '.meta.json').write_text(json.dumps(meta, indent=1) + '\n', 'utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
