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
Stage 3 (card 10b): the model's reading of an instruction, turned into Ye's update_json.

The update service is Ye's /edge/submit_rescue_update (SubmitRescueUpdate.srv,
docs/stage3_rescue_integration.md). Its payload, update_json version 1::

    {"version": 1, "virtual_targets": [{"target_id", "position": [x, y]}],
     "steps": [{"operation": "ADD" | "MODIFY", "step_id", "target_id", "robot_count",
                "priority", "predecessor_step_ids", "required_robot_ids", "release_step_ids"}]}

Every field name, operation and check of that interface is defined in the block below, so a
rename touches this block alone.

The model (prompt en-s3-v1) sees the targets (id, type, status, position, robots on it) and
robots (id, status, position) and writes only what the instruction means::

    {"ok": true, "tasks": [task, ...], "priority": [[target id, ...], ...]}
    task = {"target": id or null, "location": null | {"x", "y"} | {"ref", "direction",
            "distance_m"} | {"between": [id, id]}, "cancel": bool, "hold": bool,
            "robots_required": int, "robots": [name], "avoid_robots": [name],
            "take_from": [id], "after": [n or id]}

Ye's coordinator (shared branch feature/stage3-assignment-constraints, 1bdad3e) takes
``excluded_robot_ids`` on ADD and MODIFY and ``{"operation": "CANCEL", "step_id"}``. Both
sit behind ``Options`` switches, on by default; with a switch off an instruction that needs
it is refused ("接口不支持"). A hold or postponement ("don't rescue C1 yet") is never a
cancel: its meaning is not defined yet and it is refused.

Ye's fd40550 adds ``waypoints`` ([[x, y], ...], passed in order before the rescue) on ADD and
MODIFY and a top-level ``unavailable_robot_ids`` (robots out for the rest of Stage 3). From
en-s3-v6 the model writes them as an optional task field ``via`` (locations, as for a new
target) and an optional top-level ``unavailable`` (names); ``tasks`` may then be empty.

``build_update`` does the rest: virtual target ids V1, V2, ...; map coordinates of relative
positions (the caller's job in Ye's interface; east=+x, north=+y, as the organisers confirmed
on 16 Dec); ADD for a target without an open step in the plan, MODIFY with
the full new step definition otherwise; release and predecessor step ids; and the checks
before the service is called. Unknown target ids and robot names are copied by the model and
refused here, so the model never has to swap in another target.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import re
from typing import Any, Mapping

import yaml

from .converter import INTERMEDIATE_CODES
from .interpreter import Issue

# ------------------------------------------------- Ye's update interface (one place)
SERVICE = '/edge/submit_rescue_update'
UPDATE_VERSION = 1
VERSION, VIRTUAL_TARGETS, STEPS = 'version', 'virtual_targets', 'steps'
TARGET_ID, POSITION = 'target_id', 'position'
OPERATION, STEP_ID, ROBOT_COUNT, PRIORITY = 'operation', 'step_id', 'robot_count', 'priority'
PREDECESSORS, REQUIRED, RELEASE = 'predecessor_step_ids', 'required_robot_ids', 'release_step_ids'
ADD, MODIFY = 'ADD', 'MODIFY'
# Ye's 1bdad3e (switches in Options, on by default).
EXCLUDED, CANCEL = 'excluded_robot_ids', 'CANCEL'
# Ye's fd40550 (branch feature/rescue-submission-export).
WAYPOINTS, UNAVAILABLE = 'waypoints', 'unavailable_robot_ids'
TYPE_COUNTS = {'normal': 1, 'cooperative': 2}
STEP_PREFIX = 'rescue-'
VIRTUAL_PREFIX = 'V'
# The arena frame (organisers' Arena Coordinate System guide, 14 Dec): +x runs right along the
# bottom wall and +y up the left wall in the plan view. The organisers confirmed by email on
# 16 Dec that compass words follow this frame: east +x, west -x, north +y, south -y. Diagonals
# split the distance evenly between the two axes.
_DIAGONAL = math.sqrt(0.5)
DIRECTIONS = {
    'east': (1.0, 0.0), 'west': (-1.0, 0.0), 'north': (0.0, 1.0), 'south': (0.0, -1.0),
    'north-east': (_DIAGONAL, _DIAGONAL), 'north-west': (-_DIAGONAL, _DIAGONAL),
    'south-east': (_DIAGONAL, -_DIAGONAL), 'south-west': (-_DIAGONAL, -_DIAGONAL),
}

# Checks before the service call: category -> (MissionValidationIssue code, label). Only
# existing codes are used (102 unknown target, 13 for the rest, the check named in the detail);
# new codes are left for a later interface proposal.
CODE_UNKNOWN_TARGET = 102
CODE_INSTRUCTION_AMBIGUOUS = 13
CHECKS = {
    'unknown_target': (CODE_UNKNOWN_TARGET, '未知目标'),
    'unknown_robot': (CODE_INSTRUCTION_AMBIGUOUS, '未知机器人'),
    'ambiguous_robot': (CODE_INSTRUCTION_AMBIGUOUS, '机器人名字有歧义'),
    'robot_conflict': (CODE_INSTRUCTION_AMBIGUOUS, '同一台车既点名又排除'),
    'nothing_to_cancel': (CODE_INSTRUCTION_AMBIGUOUS, '要取消的目标没有未完成的步骤'),
    'hold': (CODE_INSTRUCTION_AMBIGUOUS, '暂缓或暂停（语义还没定义）'),
    'out_of_map': (CODE_INSTRUCTION_AMBIGUOUS, '超出地图'),
    'too_many_robots': (CODE_INSTRUCTION_AMBIGUOUS, '人数超过上限'),
    'robot_count_mismatch': (CODE_INSTRUCTION_AMBIGUOUS, '同一虚拟目标的步骤有单车也有多车'),
    'unsupported': (CODE_INSTRUCTION_AMBIGUOUS, '接口不支持'),
}
# Robot aliases (Grumpy -> robot_1), shared with the real robot setup; the interpreter only
# reads it. Missing file: no aliases.
ALIASES_FILE = Path('real_robot') / 'robot_aliases.yaml'
# Official robot ids (organisers' Submission Interface Guide and initial_poses.yaml, 15 Dec):
# team name -> (start id, submission id). The submission files use the second; an instruction
# may name a robot by either.
OFFICIAL_ROBOTS = {'Grumpy': ('R1', 'R1_grumpy'), 'Bashful': ('R2', 'R2_bashful'),
                   'Dopey': ('R3', 'R3_dopey'), 'Happy': ('R4', 'R4_happy_wheels')}
# --------------------------------------------------------------------------------

PROMPT_VERSION = 'en-s3-v6'
_ID = {'type': 'string', 'pattern': '^[A-Za-z][A-Za-z0-9_-]{0,23}$'}
_V_NUMBER = re.compile(rf'^{VIRTUAL_PREFIX}(\d+)$')
DONE = ('completed', 'failed', 'cancelled')


def step_id_for(target_id: str) -> str:
    """Return the step id of a new step for a target (``rescue-<target>``)."""
    return STEP_PREFIX + target_id


def load_robot_aliases(config_dir: Path) -> dict[str, str]:
    """
    Read ``<config_dir>/real_robot/robot_aliases.yaml`` as {alias: robot id}.

    The file is a mapping of aliases to system ids, at the top level or under ``aliases``
    or ``robot_aliases``; a missing file means no aliases. A malformed file raises ValueError.
    """
    path = Path(config_dir) / ALIASES_FILE
    if not path.is_file():
        return {}
    data = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    if isinstance(data, dict) and set(data) <= {'aliases', 'robot_aliases'} and data:
        data = next(iter(data.values())) or {}
    if not isinstance(data, dict) or not all(
            isinstance(k, str) and isinstance(v, str) and k and v for k, v in data.items()):
        raise ValueError(f'{path}: expected a mapping of robot aliases to robot ids')
    return dict(data)


def with_official_ids(aliases: Mapping[str, str]) -> dict[str, str]:
    """Add the official ids ("R1", "R1_grumpy") as aliases of the robot each team name means."""
    names = dict(aliases)
    for name, official in OFFICIAL_ROBOTS.items():
        if name in aliases:
            for alias in official:
                names.setdefault(alias, aliases[name])
    return names


def official_robot_ids(aliases: Mapping[str, str]) -> dict[str, str]:
    """Return {robot id: submission id} for the robots the aliases name (robot_1: R1_grumpy)."""
    return {aliases[name]: official[1] for name, official in OFFICIAL_ROBOTS.items()
            if name in aliases}


def submission_records(records: Mapping[str, list], stage_started: float,
                       official: Mapping[str, str]) -> tuple[list, list]:
    """
    Return instructions.json and llm_outputs.json in the organisers' format (15 Dec guide).

    Each is a list: {instruction_id, time_s, text} and {instruction_id, time_s, output}, with
    time_s in seconds from the Stage 3 start. The output keeps the model's text verbatim and
    the update the interpreter built from it, its robot ids written as official ids.
    """
    def since(stamp):
        return max(0.0, round(stamp - stage_started, 3))

    def renamed(ids):
        return [official.get(rid, rid) for rid in ids]

    instructions = [{'instruction_id': r['instruction_id'], 'time_s': since(r['received_at']),
                     'text': r['text']} for r in records['instructions']]
    outputs = []
    for r in records['llm_outputs']:
        output = {'model': r['model_name'], 'prompt_version': r['prompt_version'],
                  'model_text': r['raw_model_output']}
        update = r.get('update_json')
        if update is not None:
            output['update'] = dict(update, **{STEPS: [
                dict(s, **{k: renamed(s[k]) for k in (REQUIRED, EXCLUDED) if k in s})
                for s in update.get(STEPS, [])]})
            if UNAVAILABLE in update:
                output['update'][UNAVAILABLE] = renamed(update[UNAVAILABLE])
        if r.get('accepted'):
            output['result'] = 'accepted'
        elif r.get('issues') or r.get('accepted') is False:
            output['result'] = 'refused'
            output['reasons'] = [i.get('detail', '') for i in r.get('issues', [])]
            if r.get('message'):
                output['reasons'].append(r['message'])
        else:
            output['result'] = 'no_reply' if r.get('message') else 'pending'
        outputs.append({'instruction_id': r['instruction_id'], 'time_s': since(r['replied_at']),
                        'output': output})
    return instructions, outputs


def check_issue(category: str, detail: str, target_id: str = '') -> Issue:
    """Return the Issue of a failed check; the detail starts with the check's name."""
    code, label = CHECKS[category]
    return Issue(code=code, target_id=target_id,
                 detail=f'{label}：{detail}' if detail else label)


@dataclass(frozen=True)
class Options:
    """Interface parts that can be switched off (both in Ye's 1bdad3e); on by default."""

    excluded_robots: bool = True
    cancel: bool = True
    # Most robots one step may ask for (config stage3_max_robots; Ye's a535e20 takes 1-3).
    max_robots: int = 3


@dataclass
class UpdateResult:
    """The model's reading of one Stage 3 instruction, or why there is none."""

    ok: bool
    meaning: dict = field(default_factory=dict)
    issues: list[Issue] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {'ok': self.ok, 'meaning': self.meaning,
                'issues': [vars(i).copy() for i in self.issues], 'notes': list(self.notes)}


@dataclass
class Context:
    """The mission as it stands: what the model sees, and what updates are built against."""

    # {id: {'type', 'status', 'position': [x, y], 'robots': [ids]}}; virtual targets included.
    targets: dict[str, dict] = field(default_factory=dict)
    # {id: {'status', 'position': [x, y] or None}}
    robots: dict[str, dict] = field(default_factory=dict)
    # Steps of the current plan: {step_id: step definition plus 'status'}.
    steps: dict[str, dict] = field(default_factory=dict)

    def message(self, instruction: str) -> str:
        return json.dumps({
            'targets': [dict(id=tid, **t) for tid, t in self.targets.items()],
            'robots': [dict(id=rid, **r) for rid, r in self.robots.items()],
            'instruction': instruction}, ensure_ascii=False)

    def step_of(self, target_id: str) -> str | None:
        """Return the open step of a target in the plan, if any."""
        for sid, s in self.steps.items():
            if s[TARGET_ID] == target_id and s.get('status') not in DONE:
                return sid
        return None


@dataclass
class Plan:
    """What the interpreter remembers of the plan it updates."""

    mission_id: str = ''
    revision: int = 0
    # Full definitions of the steps it submitted, by step id, for a later MODIFY.
    steps: dict[str, dict] = field(default_factory=dict)
    virtual: dict[str, list[float]] = field(default_factory=dict)

    def accept(self, update: Mapping[str, Any], mission_id: str, revision: int) -> None:
        """Record an update the service accepted as ``revision``."""
        self.mission_id, self.revision = mission_id, revision
        for t in update[VIRTUAL_TARGETS]:
            self.virtual[t[TARGET_ID]] = list(t[POSITION])
        for s in update[STEPS]:
            if s[OPERATION] == CANCEL:
                self.steps.pop(s[STEP_ID], None)
            else:
                self.steps[s[STEP_ID]] = {k: v for k, v in s.items() if k != OPERATION}


@dataclass
class Built:
    """update_json for the service, or the checks it failed."""

    ok: bool
    update: dict = field(default_factory=dict)
    issues: list[Issue] = field(default_factory=list)
    # Check category (a key of CHECKS) of each issue, in the same order.
    categories: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    # What the interface cannot express yet (refused), as the model read it.
    excluded_robots: dict[str, list[str]] = field(default_factory=dict)
    cancel_targets: list[str] = field(default_factory=list)


def output_schema() -> dict:
    """JSON schema of the en-s3 output; ids are any id-shaped strings (checked later)."""
    declined = {'type': 'object', 'additionalProperties': False, 'required': ['ok', 'code'],
                'properties': {'ok': {'const': False},
                               'code': {'enum': list(INTERMEDIATE_CODES)}}}
    number = {'type': 'number', 'minimum': -100, 'maximum': 100}
    location = {'anyOf': [
        {'type': 'object', 'additionalProperties': False, 'required': ['x', 'y'],
         'properties': {'x': number, 'y': number}},
        {'type': 'object', 'additionalProperties': False,
         'required': ['ref', 'direction', 'distance_m'],
         'properties': {'ref': _ID, 'direction': {'enum': list(DIRECTIONS)},
                        'distance_m': {'type': 'number', 'minimum': 0, 'maximum': 100}}},
        {'type': 'object', 'additionalProperties': False, 'required': ['between'],
         'properties': {'between': {'type': 'array', 'minItems': 2, 'maxItems': 2,
                                    'items': _ID}}}]}
    names = {'type': 'array', 'items': _ID}
    common = {
        'cancel': {'type': 'boolean'},
        'hold': {'type': 'boolean'},
        'robots_required': {'type': 'integer', 'minimum': 0, 'maximum': 9},
        'robots_added': {'type': 'integer', 'minimum': 0, 'maximum': 9},
        'robots': names, 'avoid_robots': names, 'take_from': names,
        'after': {'type': 'array', 'items': {'anyOf': [
            {'type': 'integer', 'minimum': 1}, _ID]}},
        # en-s3-v6, optional: points to pass in order before the rescue.
        'via': {'type': 'array', 'items': location}}

    def task(target, where):
        # Either an existing target and no location, or no target and a new target's location.
        return {'type': 'object', 'additionalProperties': False,
                'required': ['target', 'location', 'cancel', 'hold', 'robots_required',
                             'robots_added', 'robots', 'avoid_robots', 'take_from', 'after'],
                'properties': dict(common, target=target, location=where)}

    tasks = {'anyOf': [task(_ID, {'type': 'null'}), task({'type': 'null'}, location)]}
    accepted = {'type': 'object', 'additionalProperties': False,
                'required': ['ok', 'tasks', 'priority'],
                'properties': {
                    'ok': {'const': True},
                    # Empty only when the instruction just takes robots out (en-s3-v6).
                    'tasks': {'type': 'array', 'items': tasks},
                    'priority': {'type': 'array',
                                 'items': {'type': 'array', 'minItems': 1, 'items': _ID}},
                    # en-s3-v6, optional: robots out for the rest of the stage.
                    'unavailable': names}}
    return {'oneOf': [accepted, declined]}


def _unstructured(detail: str) -> Built:
    return Built(ok=False, issues=[Issue(code=12, detail=f'模型输出不成结构：{detail}')])


class _Builder:
    """State of one build_update call; collects every failed check."""

    def __init__(self, context, robot_names, bounds):
        self.context, self.names, self.bounds = context, dict(robot_names or {}), bounds
        self.issues: list[Issue] = []
        self.categories: list[str] = []
        self.notes: list[str] = []

    def fail(self, category, detail, target_id=''):
        self.issues.append(check_issue(category, detail, target_id))
        self.categories.append(category)

    def target(self, tid):
        """Write an id the way the target list does ("s1" -> "S1")."""
        for known in self.context.targets:
            if known.lower() == tid.lower():
                return known
        return tid.upper() if re.fullmatch(r'[A-Za-z]{1,3}\d+', tid) else tid

    def matches(self, name):
        """Return the robot ids a name may mean: an exact id or alias, else any case."""
        if name in self.context.robots:
            return {name}
        if name in self.names:
            return {self.names[name]}
        found = {r for r in self.context.robots if r.lower() == name.lower()}
        return found | {rid for alias, rid in self.names.items() if alias.lower() == name.lower()}

    def robot(self, name, target_id=''):
        """Return the robot id for an id or an alias, or None after a failed check."""
        matches = self.matches(name)
        if len(matches) == 1:
            return matches.pop()
        if matches:
            self.fail('ambiguous_robot', f'{name} 可能是 {"、".join(sorted(matches))}', target_id)
        else:
            self.fail('unknown_robot', name, target_id)
        return None

    def mentioned(self, name, instruction):
        """Whether the instruction names this robot: as written, by its id or by an alias."""
        names = {name} | self.matches(name)
        names |= {alias for alias, rid in self.names.items() if rid in names}
        return any(_names_robot(instruction, n) for n in names)

    def position(self, ref):
        """Return the map position of a target, virtual target or robot, or None."""
        tid = self.target(ref)
        if tid in self.context.targets:
            return self.context.targets[tid]['position']
        matches = self.matches(ref)
        if len(matches) != 1:
            return None
        return self.context.robots.get(matches.pop(), {}).get('position')

    def locate(self, tid, location, label=None):
        """Return [x, y] of a new target or waypoint in the map frame, or None after a check."""
        label = label or tid
        if 'x' in location:
            x, y = float(location['x']), float(location['y'])
        elif 'between' in location:
            a, b = (self.position(r) for r in location['between'])
            if a is None or b is None:
                missing = location['between'][0 if a is None else 1]
                self.fail('unknown_target', f'参照 {missing} 不是已知目标', tid)
                return None
            x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        else:
            ref = self.position(location['ref'])
            if ref is None:
                self.fail('unknown_target',
                          f'参照 {location["ref"]} 不是已知目标，也不是位置已知的车', tid)
                return None
            dx, dy = DIRECTIONS[location['direction']]
            x = ref[0] + dx * float(location['distance_m'])
            y = ref[1] + dy * float(location['distance_m'])
        x, y = round(x, 3), round(y, 3)
        x0, x1, y0, y1 = self.bounds
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            self.fail('out_of_map', f'{label} 在 ({x}, {y})，地图是 x {x0}–{x1}、y {y0}–{y1}',
                      tid)
        return [x, y]


def split_update(update: Mapping[str, Any]) -> list[dict]:
    """
    Return the update as the batches to send, in order: usually one, sometimes two.

    The coordinator refuses a batch that both releases a step and changes it ("move Bolt off
    C2 and over to S5, Cog replaces it on C2"). Such a batch goes as two: first everything but
    the changes to released steps (the release itself included), then those changes.
    """
    released = {r for s in update[STEPS] for r in s.get(RELEASE, [])}
    later = [s for s in update[STEPS] if s[STEP_ID] in released]
    if not later:
        return [dict(update)]
    first = [s for s in update[STEPS] if s[STEP_ID] not in released]
    batch = {VERSION: update[VERSION], VIRTUAL_TARGETS: update[VIRTUAL_TARGETS], STEPS: first}
    if update.get(UNAVAILABLE):
        batch[UNAVAILABLE] = update[UNAVAILABLE]
    return [batch, {VERSION: update[VERSION], VIRTUAL_TARGETS: [], STEPS: later}]


def _names_robot(instruction: str, name: str) -> bool:
    """Whether a robot name occurs in the text as a word, in any case ("robot 1" for robot_1)."""
    pattern = r'[\s_-]?'.join(re.escape(part) for part in re.split(r'[\s_-]+', name) if part)
    return bool(pattern) and re.search(
        rf'(?<![A-Za-z0-9]){pattern}(?![A-Za-z0-9])', instruction, re.IGNORECASE) is not None


def build_update(meaning: Mapping[str, Any], context: Context,
                 robot_names: Mapping[str, str] | None,
                 bounds: tuple[float, float, float, float],
                 options: Options = Options(), instruction: str | None = None) -> Built:
    """
    Turn the model's reading into update_json version 1 and run the checks.

    With the instruction text, a robot the model pins to a task is kept only if the text names
    it, and a source step is released only while it runs and holds the robot named to move.
    """
    b = _Builder(context, robot_names, bounds)
    tasks = meaning['tasks']
    if not tasks and not meaning.get('unavailable'):
        return _unstructured('既没有任务，也没有退出的车')
    ids: list[str] = []
    virtual: list[dict] = []
    used = set(context.targets)
    for task in tasks:
        if (task['location'] is None) == (task['target'] is None):
            return _unstructured('一个任务要么写目标，要么写新位置')
        if task['location'] is None:
            ids.append(b.target(task['target']))
            continue
        numbers = [int(m.group(1)) for t in used for m in [_V_NUMBER.match(t)] if m]
        tid = f'{VIRTUAL_PREFIX}{max(numbers, default=0) + 1}'
        used.add(tid)
        ids.append(tid)
        position = b.locate(tid, task['location'])
        if position is not None:
            virtual.append({TARGET_ID: tid, POSITION: position})
    if len(set(ids)) != len(ids):
        return _unstructured('同一个目标出现在两个任务里')
    new = {tid for tid, task in zip(ids, tasks) if task['location'] is not None}

    step_ids = {}
    for tid in ids:
        sid = None if tid in new else context.step_of(tid)
        if sid is None:
            sid = step_id_for(tid)
            while sid in context.steps:
                sid += '-again'
        step_ids[tid] = sid
    tiers = meaning.get('priority') or []
    ranked = [[b.target(t) for t in tier] for tier in tiers]
    # One tier ("S2 is urgent") ranks it above everything else, as converter.py does: the
    # implied lower tier holds the rest.
    levels = len(ranked) + (1 if len(ranked) == 1 else 0)
    priority = {t: levels - 1 - i for i, tier in enumerate(ranked) for t in tier}
    excluded: dict[str, list[str]] = {}
    cancel: list[str] = []
    steps: list[dict] = []
    # Robots each step pins because this instruction names them (not kept from the old step).
    named_now: dict[str, list[str]] = {}
    # A target the same instruction takes a robot from is released, never cancelled ("pull
    # Cog off S2 and send it to S1" must not stop the rescue at S2).
    sources = {b.target(s) for task in tasks for s in task['take_from']}
    for number, (task, tid) in enumerate(zip(tasks, ids), 1):
        if task['cancel'] and tid in sources:
            b.notes.append(f'{tid}：同一条指令从这里调走车，按调离处理，不取消')
            continue
        if tid not in new and tid not in context.targets:
            b.fail('unknown_target', f'{tid} 不在冻结清单和本计划的虚拟目标里', tid)
        named = list(dict.fromkeys(task['robots']))
        if instruction is not None:
            # A robot the instruction never names is the model's own pick: the allocator
            # chooses instead ("send an available robot" must not pin one).
            unnamed = [n for n in named if not b.mentioned(n, instruction)]
            if unnamed:
                b.notes.append(f'{tid}：指令没有提到 {"、".join(unnamed)}，不写进指定车')
                named = [n for n in named if n not in unnamed]
        # Resolve aliases first, then drop repeats ("Grumpy and robot_1" may be one robot).
        robots = list(dict.fromkeys(b.robot(n, tid) or n for n in named))
        avoid = list(dict.fromkeys(
            b.robot(n, tid) or n for n in dict.fromkeys(task['avoid_robots'])))
        if avoid:
            excluded[tid] = avoid
            if not options.excluded_robots:
                b.fail('unsupported', f'排除某台车（{", ".join(task["avoid_robots"])}）', tid)
            both = sorted(set(robots) & set(avoid))
            if both:
                b.fail('robot_conflict', '、'.join(both), tid)
        if task.get('hold'):
            b.fail('hold', f'{tid}；没有当成取消', tid)
            continue
        if task['cancel']:
            cancel.append(tid)
            if not options.cancel:
                b.fail('unsupported', f'取消任务 {tid}', tid)
            elif tid in new or context.step_of(tid) is None:
                b.fail('nothing_to_cancel', tid, tid)
            else:
                # Ye's CANCEL carries only operation and step_id.
                steps.append({OPERATION: CANCEL, STEP_ID: context.step_of(tid)})
            continue
        sid = step_ids[tid]
        old = context.steps.get(sid)
        kind = context.targets.get(tid, {}).get('type')
        # "One more robot" adds to what the step has now, or to what the target type needs.
        base = old[ROBOT_COUNT] if old else TYPE_COUNTS.get(kind, 1)
        added = task.get('robots_added', 0)
        # Without a stated total, naming robots never lowers what the step needs ("send robot_3
        # to C1" keeps a cooperative C1 at two); an explicit total, even one, is kept.
        count = task['robots_required'] or (base + added if added else max(base, len(robots)))
        if count < len(robots):
            b.notes.append(f'{tid}：人数 {count} 少于点名的 {len(robots)} 台，按点名的算')
            count = len(robots)
        if count > options.max_robots:
            b.fail('too_many_robots', f'{tid} 要 {count} 台，上限 {options.max_robots} 台', tid)
        else:
            # The coordinator refuses this too ("three robots, none of robot_2-4" on 4 robots).
            # Only robots the text rules out count: the model's own exclusions are a guess.
            named_out = {r for n in task['avoid_robots']
                         if instruction is None or b.mentioned(n, instruction)
                         for r in b.matches(n) if len(b.matches(n)) == 1}
            left = len(set(context.robots) - named_out)
            if named_out and count > left:
                b.fail('robot_conflict', f'{tid} 要 {count} 台，排除后只剩 {left} 台', tid)
        after = []
        for a in task['after']:
            if isinstance(a, int):
                if not 1 <= a <= len(ids) or a == number:
                    return _unstructured(f'任务 {number} 等的任务 {a} 不存在')
                after.append(step_ids[ids[a - 1]])
                continue
            other = b.target(a)
            sid_other = step_ids.get(other) or context.step_of(other)
            if sid_other is not None:
                after.append(sid_other)
            elif other not in context.targets:
                b.fail('unknown_target', f'前置 {other} 不是已知目标', tid)
            else:
                b.notes.append(f'{tid}：前置 {other} 在计划里没有未完成的步骤，已去掉')
        release = []
        for source in task['take_from']:
            source = b.target(source)
            if source == tid:
                # A task cannot release its own step; the coordinator would refuse the batch.
                b.notes.append(f'{tid}：从自己调车没有意义，不写 release_step_ids')
                continue
            sid_source = context.step_of(source)
            if sid_source is not None and instruction is not None:
                # The coordinator releases only a running step, and only for a robot this
                # step names that is on it; otherwise the batch would be refused.
                on_source = context.targets.get(source, {}).get('robots', [])
                if context.steps[sid_source].get('status') != 'ongoing':
                    b.notes.append(f'{tid}：{source} 的步骤没有在执行，不写 release_step_ids')
                elif not set(robots) & set(on_source):
                    b.notes.append(f'{tid}：点名的车不在 {source} 上，不写 release_step_ids')
                else:
                    release.append(sid_source)
            elif sid_source is not None:
                release.append(sid_source)
            elif source not in context.targets:
                b.fail('unknown_target', f'调离来源 {source} 不是已知目标', tid)
            else:
                b.notes.append(f'{tid}：{source} 没有在执行的步骤，不写 release_step_ids')
        step = {
            OPERATION: MODIFY if old else ADD, STEP_ID: sid, TARGET_ID: tid,
            ROBOT_COUNT: count,
            PRIORITY: priority.get(tid, old.get(PRIORITY, 0) if old else 0),
            PREDECESSORS: after or (list(old.get(PREDECESSORS, [])) if old else []),
            REQUIRED: robots or (list(old.get(REQUIRED, [])) if old else []),
            RELEASE: release}
        if options.excluded_robots and (avoid or (old and old.get(EXCLUDED))):
            step[EXCLUDED] = avoid or list(old[EXCLUDED])
        via = task.get('via') or []
        if via:
            points = [b.locate(tid, place, f'{tid} 的途经点 {i}')
                      for i, place in enumerate(via, 1)]
            step[WAYPOINTS] = [p for p in points if p is not None]
        elif old and old.get(WAYPOINTS):
            step[WAYPOINTS] = [list(p) for p in old[WAYPOINTS]]
        named_now[sid] = robots
        steps.append(step)

    # Robots out for the rest of the stage (Ye's unavailable_robot_ids). Like a pinned robot,
    # one the instruction never names is the model's own guess and is dropped.
    out = list(dict.fromkeys(meaning.get('unavailable') or []))
    if instruction is not None:
        unnamed = [n for n in out if not b.mentioned(n, instruction)]
        if unnamed:
            b.notes.append(f'指令没有提到 {"、".join(unnamed)}，不当作退出的车')
            out = [n for n in out if n not in unnamed]
    unavailable = list(dict.fromkeys(b.robot(n) or n for n in out))
    if not tasks and not unavailable:
        return _unstructured('既没有任务，也没有退出的车')
    if unavailable:
        gone = set(unavailable)
        for s in steps:
            if s[OPERATION] == CANCEL or not gone & set(s[REQUIRED]):
                continue
            if gone & set(named_now[s[STEP_ID]]):
                b.fail('robot_conflict', f'{"、".join(sorted(gone & set(s[REQUIRED])))} 既退出又被点名',
                       s[TARGET_ID])
            else:
                s[REQUIRED] = [r for r in s[REQUIRED] if r not in gone]
                b.notes.append(f'{s[TARGET_ID]}：退出的车不再是指定车')
        # Open steps this instruction does not touch would wait for a robot that is gone:
        # resend them with the robot taken off (MODIFY carries the full definition).
        touched = {s[STEP_ID] for s in steps}
        for sid, old in context.steps.items():
            if (sid in touched or old.get('status') in DONE
                    or not gone & set(old.get(REQUIRED, []))):
                continue
            step = {OPERATION: MODIFY, STEP_ID: sid, TARGET_ID: old[TARGET_ID],
                    ROBOT_COUNT: old[ROBOT_COUNT], PRIORITY: old.get(PRIORITY, 0),
                    PREDECESSORS: list(old.get(PREDECESSORS, [])),
                    REQUIRED: [r for r in old[REQUIRED] if r not in gone], RELEASE: []}
            for key in (EXCLUDED, WAYPOINTS):
                if old.get(key):
                    step[key] = [list(v) if isinstance(v, (list, tuple)) else v
                                 for v in old[key]]
            steps.append(step)
            b.notes.append(f'{old[TARGET_ID]}：退出的车不再是指定车')

    submitted = {s[STEP_ID] for s in steps}
    counts: dict[str, set[int]] = {}
    for sid, s in context.steps.items():
        tid = s[TARGET_ID]
        if sid not in submitted and context.targets.get(tid, {}).get('type') == 'virtual':
            counts.setdefault(tid, set()).add(s[ROBOT_COUNT] == 1)
    for s in steps:
        if s[OPERATION] == CANCEL:
            continue
        if s[TARGET_ID] in new or context.targets.get(s[TARGET_ID], {}).get('type') == 'virtual':
            counts.setdefault(s[TARGET_ID], set()).add(s[ROBOT_COUNT] == 1)
    # As the coordinator (a535e20): a virtual target stays normal (one robot) or cooperative
    # (two or three) across all its steps.
    for tid, single in counts.items():
        if len(single) > 1:
            b.fail('robot_count_mismatch', tid, tid)

    update = {VERSION: UPDATE_VERSION, VIRTUAL_TARGETS: virtual, STEPS: steps}
    if unavailable:
        update[UNAVAILABLE] = unavailable
    return Built(ok=not b.issues, update=update, issues=b.issues, categories=b.categories,
                 notes=b.notes, excluded_robots=excluded, cancel_targets=cancel)
