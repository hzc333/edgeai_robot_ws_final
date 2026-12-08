#!/usr/bin/env python3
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
Predict a Stage 3 case file (card 10b) with the model and the checks before Ye's service.

Usage::

    python scripts/predict_stage3.py CASES.yaml PREDICTIONS.jsonl [--bounds X0,X1,Y0,Y1]

Each case (card 08g format) has a scenario (robots with id, position, status; targets with id,
type, position, status), ``current_steps`` (step_id, target_id, robot_count, assigned_robots,
status) and, for a follow-up, ``context.created_targets``; every case is complete in itself.
The map is the arena, 0-5 m on both axes, by default.

Each prediction is ``{"id", "outcome", "refuse_reason", "virtual_targets", "steps",
"excluded_robots", "cancel_targets"}`` as read by ``tools/score_stage3.py``: outcome accept
when the update would be sent to the service, refuse otherwise. A second file
``PREDICTIONS.understood.jsonl`` writes the cases refused only because the interface cannot
express them (excluded robots, cancellations) as accepted, to score what the model read. A
``.trace.jsonl`` keeps the model text and timings and a ``.meta.json`` the settings. The model
server must already be running on 127.0.0.1.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from edgeai_mission_interpreter import stage3 as S  # noqa: E402
from edgeai_mission_interpreter.model import load_config, ModelInterpreter  # noqa: E402
import yaml  # noqa: E402

_BUSY = re.compile(r'busy with (\S+)', re.I)
# Failed check -> refuse_reason of the score; the first in this order decides.
REASONS = (('unknown_target', 'unknown_target'), ('unknown_robot', 'unknown_robot'),
           ('ambiguous_robot', 'unknown_robot'), ('out_of_map', 'out_of_map'),
           ('too_many_robots', 'too_many_robots'),
           ('robot_conflict', 'contradiction'), ('robot_count_mismatch', 'unsupported'),
           ('nothing_to_cancel', 'unsupported'), ('hold', 'unsupported'),
           ('unsupported', 'unsupported'))
DECLINED = {12: 'off_topic', 13: 'ambiguous'}
_REASON = re.compile(r'原因：(' + '|'.join(S.DECLINE_REASONS) + r')')


def case_context(case: dict) -> S.Context:
    """Return the case's mission as the model sees it and the update is built against."""
    scenario = case['scenario']
    on = {}
    for r in scenario['robots']:
        m = _BUSY.search(str(r.get('status', '')))
        if m:
            on.setdefault(m.group(1), []).append(r['id'])
    targets = {t['id']: {'type': t['type'], 'status': t['status'],
                         'position': list(t['position']), 'robots': on.get(t['id'], [])}
               for t in scenario['targets']}
    for tid, position in (case.get('context') or {}).get('created_targets', {}).items():
        targets[tid] = {'type': 'virtual', 'status': 'pending', 'position': list(position),
                        'robots': on.get(tid, [])}
    steps = {}
    for s in case.get('current_steps', []):
        steps[s['step_id']] = {S.TARGET_ID: s['target_id'], S.ROBOT_COUNT: s['robot_count'],
                               S.REQUIRED: [], S.PREDECESSORS: [], S.PRIORITY: 0,
                               'status': s['status']}
        if s['target_id'] in targets:
            targets[s['target_id']].update(status=s['status'], robots=list(
                s.get('assigned_robots') or targets[s['target_id']]['robots']))
    robots = {r['id']: {'status': r['status'], 'position': list(r['position'])}
              for r in scenario['robots']}
    return S.Context(targets=targets, robots=robots, steps=steps)


def prediction(case_id: str, result: S.UpdateResult, built: S.Built | None) -> tuple[dict, dict]:
    """Return (prediction, understood) for one case."""
    pred = {'id': case_id, 'outcome': 'refuse', 'refuse_reason': '', 'virtual_targets': [],
            'steps': [], 'excluded_robots': {}, 'cancel_targets': []}
    if not result.ok:
        # en-s3-v6 says why; otherwise the code decides.
        said = _REASON.search(result.issues[0].detail)
        pred['refuse_reason'] = (said.group(1) if said
                                 else DECLINED.get(result.issues[0].code, 'ambiguous'))
        return pred, pred
    if built is None or not built.update:
        pred['refuse_reason'] = 'ambiguous'
        return pred, pred
    pred.update(virtual_targets=built.update[S.VIRTUAL_TARGETS], steps=built.update[S.STEPS],
                excluded_robots=built.excluded_robots, cancel_targets=built.cancel_targets)
    if built.ok:
        pred.update(outcome='accept')
        return pred, pred
    pred['refuse_reason'] = next(reason for check, reason in REASONS
                                 if check in built.categories)
    understood = dict(pred)
    if set(built.categories) == {'unsupported'}:
        understood.update(outcome='accept', refuse_reason='')
    return pred, understood


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Predict a Stage 3 case file.')
    parser.add_argument('cases', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--bounds', default='0,5,0,5',
                        help='map x_min,x_max,y_min,y_max in metres (arena 5 m x 5 m)')
    parser.add_argument('--scoring-window', action='store_true',
                        help='only the scoring window may run an isolated (held-out) set')
    args = parser.parse_args(argv)
    if ('heldout' in str(args.cases.resolve()) or 'final' in args.cases.name) \
            and not args.scoring_window:
        parser.error('isolated (held-out) sets are run only by the scoring window')
    understood_path = Path(str(args.out).removesuffix('.jsonl') + '.understood.jsonl')
    if args.out.exists() or understood_path.exists():
        parser.error(f'{args.out} exists; choose a new file')
    bounds = tuple(float(v) for v in args.bounds.split(','))
    config = load_config()
    interp = ModelInterpreter(config)
    cases = yaml.safe_load(args.cases.read_text(encoding='utf-8'))['cases']
    # Fed by scenario, then sequence (each case carries its own context; the order only keeps
    # a follow-up after the instructions before it).
    cases = sorted(cases, key=lambda c: (str(c['scenario']['id']), int(c.get('sequence', 1))))
    prompt = HERE.parent / 'prompts' / f'{config.stage3_prompt_version}.txt'
    meta = {'cases': str(args.cases),
            'cases_sha256': hashlib.sha256(args.cases.read_bytes()).hexdigest(),
            'model': config.model, 'model_name': config.spec.name, 'backend': config.backend(),
            'seed': config.seed, 'cache_prompt': config.cache_prompt,
            'n_gpu_layers': config.n_gpu_layers, 'timeout_s': config.timeout_s,
            'prompt_version': config.stage3_prompt_version,
            'options': vars(config.stage3_options()),
            'prompt_sha256': hashlib.sha256(prompt.read_bytes()).hexdigest(),
            'bounds': bounds, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    trace_path = Path(str(args.out) + '.trace.jsonl')
    with open(args.out, 'w', encoding='utf-8') as out, \
            open(understood_path, 'w', encoding='utf-8') as understood_out, \
            open(trace_path, 'w', encoding='utf-8') as trace:
        for n, case in enumerate(cases, 1):
            context = case_context(case)
            begin = time.perf_counter()
            result = interp.interpret_update(case['instruction'], context)
            built = (S.build_update(result.meaning, context, None, bounds,
                                    config.stage3_options(), instruction=case['instruction'])
                     if result.ok else None)
            total = time.perf_counter() - begin
            pred, understood = prediction(case['id'], result, built)
            out.write(json.dumps(pred, ensure_ascii=False) + '\n')
            understood_out.write(json.dumps(understood, ensure_ascii=False) + '\n')
            trace.write(json.dumps({
                'id': case['id'], 'seconds': total, 'model_seconds': interp.trace.elapsed_s,
                'completion_tokens': interp.trace.completion_tokens, 'raw': interp.trace.raw,
                'result': result.to_dict(),
                'checks': built.categories if built else [],
                'issues': [vars(i).copy() for i in built.issues] if built else [],
                'notes': built.notes if built else []}, ensure_ascii=False) + '\n')
            for f in (out, understood_out, trace):
                f.flush()
            print(f"{n}/{len(cases)} {case['id']} {total:.3f}s {pred['outcome']} "
                  f"{pred['refuse_reason']}", flush=True)
    meta['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
    Path(str(args.out) + '.meta.json').write_text(json.dumps(meta, indent=1) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
