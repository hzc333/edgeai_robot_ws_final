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
Turn the model's intermediate format into mission steps, deterministically.

The model never writes step ids, predecessor lists or priority numbers. It
only says which targets form groups, which earlier groups a group waits for,
and how targets rank by priority. Everything else is computed here, so the
direction of priority and the shape of the dependency graph cannot drift.

Intermediate format (one JSON object)::

    {"ok": true,
     "groups": [{"targets": ["T2"], "after": []},
                {"targets": ["T1", "T3"], "after": [1]},
                {"targets": ["TC1"], "after": [2]}],
     "priority": [["T2"], ["T1", "T3"]],
     "time_limits": [{"targets": ["T2"], "text": "within 3 minutes"}],
     "named_robots": ["robot_2"]}

    {"ok": false, "code": 13}

- ``groups`` are numbered from 1 in the order given. Targets in one group
  have no order between them. ``after`` lists other group numbers, target
  ids, or both: every target of the group then waits for every target of
  those groups and for those targets (target ids since card 05d, so "T1
  after T3, T2 after T4" needs no extra groups). The numbers are only
  labels, so a group may wait for one written after it. Groups that wait
  for each other in a cycle are converted as given; the validator rejects
  the cycle (105), as it does for the rule. When the
  instruction has no word for order at all (``ORDER_WORDS``), every
  ``after`` is dropped: priority words alone make no order (card 05d; the
  7B model kept turning "T3 is most urgent" into "T3 first").
- ``priority`` lists tiers from highest to lowest. An empty list means the
  instruction expresses no priority, so every step gets 0. Otherwise every
  target is in at most one tier, and targets the model left unranked join
  the lowest tier, the dev sets' convention for targets an instruction does
  not rank (card 05d). The lowest tier is 0 and each higher tier adds 1
  (schemas/mission_plan.schema.json: larger is higher, 0 means not
  expressed).
- ``time_limits`` and ``named_robots`` keep what the plan format cannot
  express, so nothing the instruction said is lost: the time-limit wording
  as written, with the targets it applies to (none means the whole
  mission), and the robots the instruction names. Both must be quoted from
  the instruction; case, spaces, ``_`` and ``-`` are ignored when comparing,
  so "robot_1" quotes "robot 1". A robot the instruction does not name
  ("two bots" turned into robot_1, robot_2) is ignored with a note: robots
  never reach the steps, so it cannot change the plan (card 05d). What
  happens to them is the policy table's decision (config/policy.yaml),
  exactly as for the rule: ``time_limit=raise_priority``
  puts those targets above every other tier and records the wording in the
  notes; ``named_robot=drop_robot`` leaves robots out of the steps and the
  notes (choosing robots belongs to the coordinator); ``reject`` refuses
  with 13. Robot names stay only in the model's raw output.
"""

from __future__ import annotations

import re
from typing import Any, Mapping

from .interpreter import _TARGET, ACTION_RESCUE, normalize
from .policy import Policy

INTERMEDIATE_CODES = (12, 13)
# Words that can express an order between targets. Without any of them the model's
# "after" links are dropped. Broad on purpose: a false hit only keeps the model's answer.
ORDER_WORDS = re.compile(
    r'\b(?:first|1st|then|next|after|afterwards?|before|b4|finally|last|lastly|once|until|'
    r'wait(?:s|ing)?\s+(?:for|on|until)|follow(?:s|ed|ing)?|preced\w*|prior|ahead|'
    r'sequen\w*|order\w*|in\s+turn|start(?:ing)?\s+with|begin(?:ning)?\s+with|'
    r'end(?:ing)?\s+with|finish(?:ing)?\s+(?:on|with)|as\s+soon\s+as|when|later|into|chain\w*|'
    r'subsequent\w*|earlier|second|third)\b|->|=>|→|>|先|然后|之后|以后|再|最后|接着|等', re.I)
# Phrases that use "order" to say there is none; removed before looking for ORDER_WORDS, so
# "no order is required" counts as no order while "in exactly this order" still counts.
_NO_ORDER = re.compile(
    r'\b(?:in\s+)?(?:any|no\s+(?:particular|specific|fixed|set|required)?)\s*order\w*|'
    r'\bno\s+(?:required\s+)?order\w*|'
    r'\bwithout\s+(?:a\s+|any\s+)?(?:fixed\s+|set\s+|particular\s+)?order\w*'
    r'(?:\s+constraints?)?|\bregardless\s+of\s+(?:the\s+)?order|\bunordered|'
    r'\b(?:the\s+)?order(?:ing)?\s+(?:is\s+(?:not\s+(?:required|important|needed)|irrelevant'
    r"|free|up\s+to\s+you|flexible)|does\s*n[o']?t\s+matter|doesn't\s+matter)", re.I)
# A skip or cancel that leaves the targets after it out of the mission, e.g. "except T5",
# "skip TC1 and TC2", "scratch T3", "don't touch t3 or t4", "do not save T2". A clause with a
# condition ("skip T3 if you have to") ranks the target low instead, so it is not an exclusion,
# and "don't rescue T2 before T1" is an order, not one either.
_EXCLUDE = re.compile(
    r'\b(?:except(?:\s+for)?|excluding|other\s+than|but\s+not|skip(?:ping)?|scratch|'
    r'cancel|forget(?:\s+about)?|leave\s+out|leaving\s+out|without|'
    r"(?:don'?t|do\s+not)\s+(?:touch|do|need|bother\s+with|"
    r'(?:save|rescue)(?![^,;.!?]*\b(?:before|after|until|till|yet)\b)))\b', re.I)
_CLAUSE_END = re.compile(
    r'[,;.!?]|\b(?:then|start|first|instead|but|so|do|rescue|hit|grab|check|handle|go|'
    r'get|take|clear|focus)\b', re.I)
# Words that pick targets by type or range ("all normal targets", "the rest", "T1 thru T5").
# With one of them the model is offered every target of the registry, not only the
# ones written in the instruction (card 05d).
CATEGORY_WORDS = re.compile(
    r'\b(?:all|every|each|rest|remaining|others?|thru|through|normal|cooperative|coop|co-op|'
    r'odd|even|whole\s+map|everything)\b', re.I)
_CONDITION = re.compile(r'\b(?:if|when|unless|in\s+case|have\s+to|need\s+to|short)\b', re.I)
ACCEPTED_KEYS = {'ok', 'groups', 'priority', 'time_limits', 'named_robots'}


class ConversionError(ValueError):
    """The intermediate format is malformed; the caller reports code 12."""


class PolicyRefusal(ValueError):
    """The policy table says to refuse what the model recorded; the caller reports code 13."""


def targets_in_text(instruction: str) -> list[str]:
    """Return the target ids written in the instruction, canonical and in order."""
    text = normalize(instruction)
    found = ('T' + m.group(1).upper() + m.group(2) for m in _TARGET.finditer(text))
    return list(dict.fromkeys(found))


def has_order_words(instruction: str) -> bool:
    """Return True if the instruction has any word that can express an order."""
    return bool(ORDER_WORDS.search(_NO_ORDER.sub(' ', normalize(instruction))))


def excluded_in_text(instruction: str) -> set[str]:
    """Return the targets the instruction skips or cancels outright (see ``_EXCLUDE``)."""
    text = normalize(instruction)
    out: set[str] = set()
    for cue in _EXCLUDE.finditer(text):
        clause_start = max(text.rfind(p, 0, cue.start()) for p in ',;.!?')
        rest = text[cue.end():]
        end = _CLAUSE_END.search(rest)
        span = rest[:end.start()] if end else rest
        if _CONDITION.search(text[clause_start + 1:cue.end() + len(span) + 40]):
            continue
        out.update(targets_in_text(span))
    return out


def offered_targets(instruction: str, registry: Mapping[str, str] | None = None) -> list[str]:
    """Return the target ids the model may use: written ones, or all if picked by type."""
    written = targets_in_text(instruction)
    if registry and CATEGORY_WORDS.search(normalize(instruction)):
        return written + [t for t in registry if t not in written]
    return written


def step_id_for(target: str) -> str:
    """Use the same step id scheme as the rule baseline."""
    return f'step-{target.lower()}'


def _target_list(value: Any, what: str) -> list[str]:
    if not isinstance(value, list) or not value:
        raise ConversionError(f'{what} must be a non-empty list of target ids')
    for t in value:
        if not isinstance(t, str) or not _TARGET.fullmatch(t):
            raise ConversionError(f'{what} contains {t!r}, which is not a target id')
    return value


def repeated_targets(value: Mapping[str, Any]) -> list[str]:
    """Return the targets that appear in more than one group, in order."""
    named = [t for group in value['groups'] for t in group['targets']]
    return [t for t in dict.fromkeys(named) if named.count(t) > 1]


def to_steps(value: Mapping[str, Any], merge_duplicates: bool = False) -> list[dict]:
    """
    Convert an accepted intermediate object into MissionStep-like dictionaries.

    With ``merge_duplicates`` (policy duplicate_target=merge), a target repeated in a later
    group is merged into its first place, as the rule does: the repeat's own ``after`` is
    dropped and a group waiting for the repeat waits for that first place instead.
    """
    groups = value.get('groups')
    if not isinstance(groups, list) or not groups:
        raise ConversionError('groups must be a non-empty list')
    members: list[list[str]] = []
    named: list[list[str]] = []
    waits: list[list[int]] = []
    seen: set[str] = set()
    for number, group in enumerate(groups, 1):
        if not isinstance(group, Mapping) or set(group) != {'targets', 'after'}:
            raise ConversionError(f'group {number} must have exactly targets and after')
        targets = _target_list(group['targets'], f'group {number} targets')
        after = group['after']
        if not isinstance(after, list) or len(set(after)) != len(after) or not all(
                (isinstance(a, int) and not isinstance(a, bool) and 1 <= a <= len(groups)
                 and a != number) or (isinstance(a, str) and a not in targets)
                for a in after):
            raise ConversionError(f'group {number} after must list distinct other groups '
                                  'or targets outside the group')
        kept = []
        for t in targets:
            if t in seen:
                if not merge_duplicates:
                    raise ConversionError(f'{t} appears in more than one place')
                continue
            seen.add(t)
            kept.append(t)
        members.append(kept)
        named.append(list(targets))
        waits.append(list(after) if kept else [])
    for after in waits:
        for a in after:
            if isinstance(a, str) and a not in seen:
                raise ConversionError(f'after names {a}, which is not in the plan')
    # Group numbers are labels: a group may wait for one written after it. A cycle is kept
    # for the validator to reject; only a merged repeat could make a step wait for itself.
    edges = {t: list(dict.fromkeys(
                 p for a in waits[i] for p in (named[a - 1] if isinstance(a, int) else [a])
                 if p != t))
             for i, group in enumerate(members) for t in group}

    tiers = value.get('priority', [])
    if not isinstance(tiers, list):
        raise ConversionError('priority must be a list of tiers')
    ranked: list[list[str]] = []
    listed: set[str] = set()
    for i, tier in enumerate(tiers, 1):
        tier = _target_list(tier, f'priority tier {i}')
        for t in tier:
            if t not in seen:
                raise ConversionError(f'priority names {t}, which is not in the plan')
            if t in listed:
                raise ConversionError(f'{t} is in more than one priority tier')
            listed.add(t)
        ranked.append(tier)
    if ranked and listed != seen:
        unranked = [t for group in members for t in group if t not in listed]
        if len(ranked) == 1:
            ranked.append(unranked)
        else:
            ranked[-1] = ranked[-1] + unranked
    priority = {t: len(ranked) - 1 - i for i, tier in enumerate(ranked) for t in tier}

    steps = []
    for group in members:
        for t in group:
            steps.append({
                'step_id': step_id_for(t),
                'action': ACTION_RESCUE,
                'target_id': t,
                'priority': priority.get(t, 0),
                'predecessor_step_ids': [step_id_for(p) for p in edges[t]],
            })
    return steps


def _squash(text: str) -> str:
    return re.sub(r'[\s_\-]+', '', text).lower()


def _quoted(text: Any, instruction: str, what: str) -> str:
    if not isinstance(text, str) or not text.strip():
        raise ConversionError(f'{what} must be a non-empty string')
    if _squash(text) not in _squash(normalize(instruction)):
        raise ConversionError(f'{what} {text!r} is not quoted from the instruction')
    return text.strip()


def convert(value: Mapping[str, Any], instruction: str,
            policy: Policy) -> tuple[list[dict], list[str]]:
    """Return (steps, notes) for an accepted intermediate object, applying the policy table."""
    if set(value) != ACCEPTED_KEYS:
        raise ConversionError(f'an accepted answer needs exactly {sorted(ACCEPTED_KEYS)}')
    notes: list[str] = []
    merge = policy.duplicate_target == 'merge'
    steps = to_steps(value, merge)
    if not has_order_words(instruction) and any(g['after'] for g in value['groups']):
        steps = to_steps(dict(value, groups=[dict(g, after=[]) for g in value['groups']]), merge)
        notes.append('指令里没有表示先后的词，模型给的先后关系已去掉')
    for target in repeated_targets(value):
        notes.append(f'{target} 出现两次，已合并成一步（策略 duplicate_target=merge）')
    robots = value['named_robots']
    if not isinstance(robots, list):
        raise ConversionError('named_robots must be a list')
    named = []
    for robot in robots:
        try:
            named.append(_quoted(robot, instruction, 'named robot'))
        except ConversionError:
            if not isinstance(robot, str):
                raise
    if len(named) < len(robots):
        notes.append('模型列出了指令没点名的机器人，已忽略')
    if named:
        if policy.named_robot == 'reject':
            raise PolicyRefusal('指令点名了机器人（策略 named_robot=reject）')
        notes.append('已去掉指令里点名的机器人，选机器人归协调器（策略 named_robot=drop_robot）')
    limits = value['time_limits']
    if not isinstance(limits, list):
        raise ConversionError('time_limits must be a list')
    planned = [s['target_id'] for s in steps]
    for i, limit in enumerate(limits, 1):
        if not isinstance(limit, Mapping) or set(limit) != {'targets', 'text'}:
            raise ConversionError(f'time limit {i} must have exactly targets and text')
        phrase = _quoted(limit['text'], instruction, f'time limit {i} text')
        targets = limit['targets']
        if not isinstance(targets, list) or not set(targets) <= set(planned):
            raise ConversionError(f'time limit {i} names a target that is not in the plan')
        if policy.time_limit == 'reject':
            raise PolicyRefusal('指令有时间限制（策略 time_limit=reject）')
        top = max(s['priority'] for s in steps) + 1
        for s in steps:
            if not targets or s['target_id'] in targets:
                s['priority'] = top
        notes.append(f'时间限制「{phrase}」计划表达不了，原文照录；'
                     '这一步的优先级已调到最高（策略 time_limit=raise_priority）')
    return steps, notes


def semantic_problem(instruction: str, steps: list[dict],
                     registry: Mapping[str, str] | None = None) -> str:
    """
    Return why the plan's targets differ from the instruction's, or '' if they match.

    Targets the instruction skips or cancels outright may be missing from the plan.
    When the instruction picks targets by type, registry targets it does not write
    may be in the plan.
    """
    written = set(targets_in_text(instruction))
    planned = {s['target_id'] for s in steps}
    allowed = set(offered_targets(instruction, registry))
    if planned <= allowed and written - planned <= excluded_in_text(instruction):
        return ''
    parts = []
    if planned - allowed:
        parts.append('计划里有指令没写的目标 ' + '、'.join(sorted(planned - allowed)))
    if written - planned - excluded_in_text(instruction):
        parts.append('指令写了但计划里没有的目标 ' + '、'.join(sorted(written - planned)))
    return '；'.join(parts)
