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

import dataclasses
import json

from conftest import relations
from edgeai_mission_interpreter.converter import (ConversionError, convert,
                                                  excluded_in_text, has_order_words,
                                                  offered_targets, PolicyRefusal,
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


def test_after_may_name_single_targets(step_validator):
    steps = to_steps({'ok': True, 'priority': [],
                      'groups': [g(['T3', 'T4']), g(['T1'], ['T3']), g(['T2'], ['T4']),
                                 g(['TC1'], [1, 'T2'])]})
    step_validator(steps)
    assert relations(steps) == {'T3': [], 'T4': [], 'T1': ['T3'], 'T2': ['T4'],
                                'TC1': ['T2', 'T3', 'T4']}


def test_a_cycle_is_kept_for_the_validator():
    steps = to_steps({'ok': True, 'groups': [g(['T2'], [2]), g(['T5'], [1])], 'priority': []})
    assert relations(steps) == {'T2': ['T5'], 'T5': ['T2']}


def test_priority_tiers_count_down_to_zero(step_validator):
    steps = to_steps({'ok': True, 'groups': [g(['T1', 'T2', 'T3'])],
                      'priority': [['T2'], ['T1'], ['T3']]})
    step_validator(steps)
    assert prio(steps) == {'T2': 2, 'T1': 1, 'T3': 0}
    assert relations(steps) == {'T1': [], 'T2': [], 'T3': []}, 'priority makes no order'


def test_unranked_targets_join_the_lowest_tier():
    steps = to_steps({'ok': True, 'groups': [g(['T2', 'T4', 'T5'])], 'priority': [['T2']]})
    assert prio(steps) == {'T2': 1, 'T4': 0, 'T5': 0}
    steps = to_steps({'ok': True, 'groups': [g(['T1']), g(['T4', 'T5'], [1])],
                      'priority': [['T4'], ['T5']]})
    assert prio(steps) == {'T4': 1, 'T1': 0, 'T5': 0}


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
    {'ok': True, 'groups': [g(['T1', 'T2'], ['T2'])], 'priority': []},
    {'ok': True, 'groups': [g(['T1']), g(['T2'], ['T9'])], 'priority': []},
], ids=['no groups', 'target twice', 'self after', 'after out of range', 'after twice',
        'not a target id', 'empty group', 'after missing', 'priority unknown target',
        'priority tier twice', 'priority not a list', 'after own target',
        'after unknown target'])
def test_malformed_intermediate_is_rejected(value):
    with pytest.raises(ConversionError):
        to_steps(value)


def test_a_repeated_target_is_merged_into_its_first_place(policy, step_validator):
    # Card 10a: "Rescue T4, then T5, and finally T4 again" failed with "appears in more than
    # one place" although the policy merges duplicates.
    value = {'ok': True, 'priority': [], 'time_limits': [], 'named_robots': [],
             'groups': [g(['T4']), g(['T5'], [1]), g(['T4'], [2]), g(['T6'], [3])]}
    with pytest.raises(ConversionError, match='more than one place'):
        to_steps(value)
    steps, notes = convert(value, 'Rescue T4, then T5, then T4 again, then T6.', policy)
    step_validator(steps)
    assert relations(steps) == {'T4': [], 'T5': ['T4'], 'T6': ['T4']}
    assert notes == ['T4 出现两次，已合并成一步（策略 duplicate_target=merge）']
    keep_both = dataclasses.replace(policy, duplicate_target='keep_both')
    with pytest.raises(ConversionError, match='more than one place'):
        convert(value, 'Rescue T4, then T5, then T4 again, then T6.', keep_both)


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


@pytest.mark.parametrize('instruction,excluded', [
    ('clear all normal targets T1 thru T5, skip TC1 and TC2 this run', {'TC1', 'TC2'}),
    ('start with TC1 then T3 no scratch T3 start with TC1 then T2', {'T3'}),
    ('do t5 & t1 simultaneously, then t2, dont touch t3 or t4', {'T3', 'T4'}),
    ('Address all targets except TC2; treat T2 as critical', {'TC2'}),
    ('skip T3 if you have to, main goal is T1 and TC2', set()),
    ('if time runs short skip T5 and T2 and make sure T1 gets done', set()),
    ('Do not save T3. Rescue T5 and T1.', {'T3'}),
    ("Don't rescue T2 before T1 is done.", set()),
    ('Rescue T1 and T2.', set()),
], ids=['skip', 'scratch', "don't touch", 'except', 'conditional skip', 'if ... skip',
        'do not save', "don't rescue before", 'none'])
def test_excluded_targets(instruction, excluded):
    assert excluded_in_text(instruction) == excluded


REGISTRY = {'T1': 'normal', 'T2': 'normal', 'T3': 'normal', 'TC1': 'cooperative'}


@pytest.mark.parametrize('instruction,offered', [
    ('Rescue T1 and then T2.', ['T1', 'T2']),
    ('Rescue T2 first, then all the other normal targets.', ['T2', 'T1', 'T3', 'TC1']),
    ('clear T1 thru T3', ['T1', 'T3', 'T2', 'TC1']),
], ids=['named', 'by type', 'range'])
def test_registry_is_offered_only_when_targets_are_picked_by_type(instruction, offered):
    assert offered_targets(instruction, REGISTRY) == offered
    assert offered_targets(instruction) == targets_in_text(instruction)


def test_targets_picked_by_type_may_be_in_the_plan():
    text = 'Rescue T2 first, then all the other normal targets.'
    steps = to_steps({'ok': True, 'priority': [], 'groups': [g(['T2']), g(['T1', 'T3'], [1])]})
    assert semantic_problem(text, steps, REGISTRY) == ''
    assert '没写' in semantic_problem(text, steps)
    assert '没写' in semantic_problem('Rescue T2, then T1.', steps, REGISTRY)


def test_excluded_targets_may_be_missing_but_others_may_not():
    text = 'do t5 & t1 simultaneously, then t2, dont touch t3 or t4'
    assert semantic_problem(text, to_steps({'ok': True, 'priority': [],
                                            'groups': [g(['T5', 'T1']), g(['T2'], [1])]})) == ''
    assert '没有' in semantic_problem(text, to_steps({'ok': True, 'priority': [],
                                                    'groups': [g(['T5', 'T1'])]}))


@pytest.mark.parametrize('instruction,expected', [
    ('t3 t4 and t5 all need hits, t3 is most urgent, t5 can wait', False),
    ('Rescue T1 and T2; T2 is top priority.', False),
    ('Save T2, T3 and T1. T1 is less urgent. No order is required.', False),
    ('Rescue in this order: T3, T1, T2.', True),
    ('Go and rescue T1, T2 and T3 in exactly this order.', True),
    ('Rescue T1 and T2; the order is irrelevant, T2 is most urgent.', False),
    ('Attend to T1 and T3 without fixed ordering constraints; T1 is high priority.', False),
    ('Rescue T1 and T2 in any order; T1 matters most.', False),
    ('check T3 and T4 together then T1', True),
    ('t2 -> t1 -> t5', True),
    ('T2 waits for T1.', True),
    ('先救 T2，然后救 T1。', True),
], ids=['priority only', 'top priority', 'no order', 'in this order', 'in exactly this order',
        'order is irrelevant', 'without fixed ordering', 'any order', 'then', 'arrow',
        'waits for', 'chinese'])
def test_order_words(instruction, expected):
    assert has_order_words(instruction) is expected


def test_without_order_words_the_model_order_is_dropped(policy):
    text = 't3 t4 and t5 all need hits, t3 is most urgent, t5 can wait'
    steps, notes = convert(full([g(['T3']), g(['T4', 'T5'], [1])],
                                priority=[['T3'], ['T4'], ['T5']]), text, policy)
    assert relations(steps) == {'T3': [], 'T4': [], 'T5': []}
    assert prio(steps) == {'T3': 2, 'T4': 1, 'T5': 0}
    assert any('先后关系已去掉' in n for n in notes)
    steps, notes = convert(full([g(['T3']), g(['T4'], [1])]), 'Rescue T3, then T4.', policy)
    assert relations(steps) == {'T3': [], 'T4': ['T3']} and not notes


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


def test_quotes_ignore_case_spaces_and_underscores(policy):
    _, notes = convert(full([g(['T5']), g(['T3'])], named_robots=['robot_1', 'Robot 2']),
                       'robot 1 takes T5, robot_2 takes T3, both right away', policy)
    assert any('named_robot=drop_robot' in n for n in notes)


def test_a_robot_the_instruction_does_not_name_is_ignored(policy):
    steps, notes = convert(full([g(['T1', 'T2'])], named_robots=['robot_7']), TIMED, policy)
    assert len(steps) == 2 and any('没点名的机器人' in n for n in notes)
    assert not any('named_robot=drop_robot' in n for n in notes)
    convert(full([g(['T1', 'T2'])], named_robots=['robot_7']), TIMED,
            policy.with_changes(named_robot='reject'))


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
    full([g(['T1', 'T2'])], named_robots=[7]),
    full([g(['T1', 'T2'])], time_limits=[{'targets': ['T1'], 'text': 'within 9 minutes'}]),
    full([g(['T1', 'T2'])], time_limits=[{'targets': ['T5'], 'text': 'within 3 minutes'}]),
    full([g(['T1', 'T2'])], time_limits=[{'text': 'within 3 minutes'}]),
    {'ok': True, 'groups': [g(['T1', 'T2'])], 'priority': []},
], ids=['robot not a string', 'time limit not in text', 'time limit target not planned',
        'time limit without targets key', 'missing new keys'])
def test_recorded_items_must_be_quoted_and_complete(policy, value):
    with pytest.raises(ConversionError):
        convert(value, TIMED, policy)
