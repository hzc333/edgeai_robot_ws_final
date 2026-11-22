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

"""The intermediate format is turned into steps by code, never by the model."""

import json

from conftest import relations
from edgeai_mission_interpreter.converter import (ConversionError, convert, PolicyRefusal,
                                                  semantic_problem,
                                                  targets_in_text, to_steps)
import pytest
from test_testset_v1 import FORBIDDEN


def g(targets, after=()):
    return {'targets': list(targets), 'after': list(after)}


def prio(steps):
    return {s['target_id']: s['priority'] for s in steps}


def test_sequence(step_validator):
    steps = to_steps({'ok': True, 'groups': [g(['T2']), g(['T1'], [1]), g(['T3'], [2])],
                      'priority': []})
    step_validator(steps)
    assert relations(steps) == {'T2': [], 'T1': ['T2'], 'T3': ['T1']}
    assert set(prio(steps).values()) == {0}


def test_parallel_has_no_edges(step_validator):
    steps = to_steps({'ok': True, 'groups': [g(['T1', 'T2', 'T3'])], 'priority': []})
    step_validator(steps)
    assert relations(steps) == {'T1': [], 'T2': [], 'T3': []}


def test_join_waits_for_the_whole_group(step_validator):
    steps = to_steps({'ok': True, 'groups': [g(['T4', 'T1']), g(['T3'], [1])], 'priority': []})
    step_validator(steps)
    assert relations(steps) == {'T4': [], 'T1': [], 'T3': ['T1', 'T4']}


def test_rulebook_6_8_example(step_validator, example_plan):
    steps = to_steps({'ok': True, 'priority': [],
                      'groups': [g(['T2']), g(['T1', 'T3'], [1]), g(['TC1'], [2])]})
    step_validator(steps)
    assert relations(steps) == relations(example_plan['steps'])


def test_multi_dependency_with_separate_chains(step_validator):
    steps = to_steps({'ok': True, 'priority': [],
                      'groups': [g(['T1']), g(['T4']), g(['T3'], [1]), g(['T2'], [2]),
                                 g(['TC1'], [3, 4])]})
    step_validator(steps)
    assert relations(steps) == {'T1': [], 'T4': [], 'T3': ['T1'], 'T2': ['T4'],
                                'TC1': ['T2', 'T3']}


def test_a_group_may_wait_for_one_written_after_it(step_validator):
    steps = to_steps({'ok': True, 'priority': [],
                      'groups': [g(['T2'], [2]), g(['T4', 'T1', 'T6'])]})
    step_validator(steps)
    assert relations(steps) == {'T2': ['T1', 'T4', 'T6'], 'T4': [], 'T1': [], 'T6': []}


def test_priority_tiers_count_down_to_zero(step_validator):
    steps = to_steps({'ok': True, 'groups': [g(['T1', 'T2', 'T3'])],
                      'priority': [['T2'], ['T1'], ['T3']]})
    step_validator(steps)
    assert prio(steps) == {'T2': 2, 'T1': 1, 'T3': 0}
    assert relations(steps) == {'T1': [], 'T2': [], 'T3': []}, 'priority makes no order'


def test_a_partial_ranking_is_rejected_not_completed():
    with pytest.raises(ConversionError):
        to_steps({'ok': True, 'groups': [g(['T2', 'T4', 'T5'])], 'priority': [['T2']]})
    steps = to_steps({'ok': True, 'groups': [g(['T2', 'T4', 'T5'])],
                      'priority': [['T2'], ['T4', 'T5']]})
    assert prio(steps) == {'T2': 1, 'T4': 0, 'T5': 0}


def test_equal_tier_gets_equal_numbers():
    steps = to_steps({'ok': True, 'groups': [g(['T1', 'T2', 'T3'])],
                      'priority': [['T1', 'T3'], ['T2']]})
    assert prio(steps) == {'T1': 1, 'T3': 1, 'T2': 0}


def test_step_ids_follow_the_rule_baseline_scheme():
    steps = to_steps({'ok': True, 'groups': [g(['TC1'])], 'priority': []})
    assert steps[0]['step_id'] == 'step-tc1'


@pytest.mark.parametrize('value', [
    {'ok': True, 'groups': [], 'priority': []},
    {'ok': True, 'groups': [g(['T1']), g(['T1'])], 'priority': []},
    {'ok': True, 'groups': [g(['T1'], [1])], 'priority': []},
    {'ok': True, 'groups': [g(['T1']), g(['T2'], [3])], 'priority': []},
    {'ok': True, 'groups': [g(['T1']), g(['T2'], [1, 1])], 'priority': []},
    {'ok': True, 'groups': [g(['robot_2'])], 'priority': []},
    {'ok': True, 'groups': [g([])], 'priority': []},
    {'ok': True, 'groups': [{'targets': ['T1']}], 'priority': []},
    {'ok': True, 'groups': [g(['T1'])], 'priority': [['T9']]},
    {'ok': True, 'groups': [g(['T1', 'T2'])], 'priority': [['T1'], ['T1']]},
    {'ok': True, 'groups': [g(['T1'])], 'priority': 'T1'},
    {'ok': True, 'groups': [g(['T1'], [2]), g(['T2'], [1])], 'priority': []},
], ids=['no groups', 'target twice', 'self after', 'after out of range', 'after twice',
        'not a target id', 'empty group', 'after missing', 'priority unknown target',
        'priority tier twice', 'priority not a list', 'groups in a cycle'])
def test_malformed_intermediate_is_rejected(value):
    with pytest.raises(ConversionError):
        to_steps(value)


def test_targets_in_text_are_canonical_and_ordered():
    assert targets_in_text('Rescue t3, then ＴＣ1 and T3 again; robot_2 waits.') == ['T3', 'TC1']


@pytest.mark.parametrize('planned,problem', [
    (['T1', 'T2'], ''),
    (['T1', 'T2', 'T3'], '没写'),
    (['T1'], '没有'),
    (['T1', 'T3'], '没写'),
], ids=['same', 'extra', 'missing', 'swapped'])
def test_semantic_check(planned, problem):
    steps = to_steps({'ok': True, 'groups': [g(planned)], 'priority': []})
    found = semantic_problem('Rescue T1 and then T2.', steps)
    assert (problem in found) if problem else found == ''


def test_converted_output_has_no_robots_coordinates_paths_or_speeds():
    steps = to_steps({'ok': True, 'priority': [['TC1'], ['T2', 'T1', 'T3']],
                      'groups': [g(['T2']), g(['T1', 'T3'], [1]), g(['TC1'], [2])]})
    text = json.dumps(steps, ensure_ascii=False)
    assert not FORBIDDEN.search(text), text


def full(groups, priority=(), time_limits=(), named_robots=()):
    return {'ok': True, 'groups': groups, 'priority': list(priority),
            'time_limits': list(time_limits), 'named_robots': list(named_robots)}


TIMED = 'Have robot_2 rescue T1 within 3 minutes, then rescue T2.'


def test_time_limit_raises_priority_and_keeps_the_wording(policy):
    steps, notes = convert(full([g(['T1']), g(['T2'], [1])],
                                time_limits=[{'targets': ['T1'], 'text': 'within 3 minutes'}]),
                           TIMED, policy)
    assert prio(steps) == {'T1': 1, 'T2': 0}
    assert relations(steps) == {'T1': [], 'T2': ['T1']}
    assert any('「within 3 minutes」' in n and 'time_limit=raise_priority' in n for n in notes)


def test_time_limit_without_targets_covers_the_whole_mission(policy):
    steps, _ = convert(full([g(['T1', 'T2'])], priority=[['T2'], ['T1']],
                            time_limits=[{'targets': [], 'text': 'within 3 minutes'}]),
                       TIMED, policy)
    assert set(prio(steps).values()) == {2}


def test_named_robot_is_dropped_and_not_copied_into_steps_or_notes(policy):
    steps, notes = convert(full([g(['T1']), g(['T2'], [1])], named_robots=['robot_2']),
                           TIMED, policy)
    text = json.dumps({'steps': steps, 'notes': notes}, ensure_ascii=False)
    assert 'robot_2' not in text and not FORBIDDEN.search(text)
    assert any('named_robot=drop_robot' in n for n in notes)


@pytest.mark.parametrize('change,value', [
    ({'named_robot': 'reject'}, full([g(['T1', 'T2'])], named_robots=['robot_2'])),
    ({'time_limit': 'reject'},
     full([g(['T1', 'T2'])], time_limits=[{'targets': ['T1'], 'text': 'within 3 minutes'}])),
], ids=['named robot', 'time limit'])
def test_policy_reject_refuses(policy, change, value):
    with pytest.raises(PolicyRefusal):
        convert(value, TIMED, policy.with_changes(**change))


@pytest.mark.parametrize('value', [
    full([g(['T1', 'T2'])], named_robots=['robot_7']),
    full([g(['T1', 'T2'])], time_limits=[{'targets': ['T1'], 'text': 'within 9 minutes'}]),
    full([g(['T1', 'T2'])], time_limits=[{'targets': ['T5'], 'text': 'within 3 minutes'}]),
    full([g(['T1', 'T2'])], time_limits=[{'text': 'within 3 minutes'}]),
    {'ok': True, 'groups': [g(['T1', 'T2'])], 'priority': []},
], ids=['robot not in text', 'time limit not in text', 'time limit target not planned',
        'time limit without targets key', 'missing new keys'])
def test_recorded_items_must_be_quoted_and_complete(policy, value):
    with pytest.raises(ConversionError):
        convert(value, TIMED, policy)
