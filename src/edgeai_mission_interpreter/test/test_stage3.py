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

"""Stage 3 (card 10b): schema, update_json for Ye's service, every check, the plan's memory."""

import json
import math
from pathlib import Path
import sys

from edgeai_mission_interpreter import model as M
from edgeai_mission_interpreter import stage3 as S
import jsonschema
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
PROMPT = PACKAGE / 'prompts' / 'en-s3-v6.txt'
# Ye's parser (read only): what /edge/submit_rescue_update will accept as update_json.
sys.path.insert(0, str(PACKAGE.parent / 'edgeai_task_coordinator'))
from edgeai_task_coordinator.stage3 import parse_update  # noqa: E402, I100
from test_model_layer import StandIn  # noqa: E402

BOUNDS = (0.0, 5.0, 0.0, 5.0)


def context(**extra_targets):
    targets = {
        'S1': {'type': 'normal', 'status': 'ongoing', 'position': [1.3, 3.9],
               'robots': ['robot_2']},
        'S2': {'type': 'normal', 'status': 'pending', 'position': [4.0, 4.2], 'robots': []},
        'S3': {'type': 'normal', 'status': 'completed', 'position': [0.8, 2.2], 'robots': []},
        'C1': {'type': 'cooperative', 'status': 'ongoing', 'position': [2.0, 1.5],
               'robots': ['robot_3']}}
    targets.update(extra_targets)
    steps = {
        'rescue-S1': {'target_id': 'S1', 'robot_count': 1, 'required_robot_ids': [],
                      'predecessor_step_ids': [], 'priority': 0, 'status': 'ongoing'},
        'rescue-S2': {'target_id': 'S2', 'robot_count': 1, 'required_robot_ids': [],
                      'predecessor_step_ids': [], 'priority': 0, 'status': 'pending'},
        'rescue-S3': {'target_id': 'S3', 'robot_count': 1, 'status': 'completed'},
        'rescue-C1': {'target_id': 'C1', 'robot_count': 1, 'required_robot_ids': ['robot_3'],
                      'predecessor_step_ids': ['rescue-S2'], 'priority': 1,
                      'status': 'ongoing'}}
    robots = {f'robot_{n}': {'status': 'idle', 'position': [0.5 * n, 0.5]} for n in range(1, 5)}
    return S.Context(targets=targets, robots=robots, steps=steps)


def task(target=None, location=None, cancel=False, count=0, robots=(), avoid=(), take_from=(),
         after=(), hold=False, added=0, via=None):
    t = {'target': target, 'location': location, 'cancel': cancel, 'hold': hold,
         'robots_required': count, 'robots_added': added,
         'robots': list(robots), 'avoid_robots': list(avoid), 'take_from': list(take_from),
         'after': list(after)}
    if via is not None:
        t['via'] = list(via)
    return t


OFF = S.Options(excluded_robots=False, cancel=False)


def build(*tasks, priority=(), ctx=None, names=None, options=S.Options(), instruction=None):
    meaning = {'ok': True, 'tasks': list(tasks), 'priority': list(priority)}
    jsonschema.validate(meaning, S.output_schema())
    built = S.build_update(meaning, ctx or context(), names, BOUNDS, options,
                           instruction=instruction)
    if built.ok:
        parse_update(json.dumps(built.update))
    return built


def steps(built):
    return {s.get('target_id', s['step_id']): s for s in built.update['steps']}


def test_prompt_examples_fit_the_schema():
    answers = [json.loads(line) for line in PROMPT.read_text().splitlines()
               if line.startswith('{"ok"') and line.endswith('}')]
    assert len(answers) >= 7
    for answer in answers:
        jsonschema.validate(answer, S.output_schema())


def test_interface_names_match_ye_parser():
    built = build(task(location={'x': 1.0, 'y': 1.0}, robots=['robot_1']))
    parsed_steps, parsed_targets, unavailable = parse_update(json.dumps(built.update))
    assert parsed_steps[0].operation == S.ADD and parsed_steps[0].step_id == 'rescue-V1'
    assert parsed_targets[0].target_id == 'V1' and parsed_targets[0].position == (1.0, 1.0)
    assert set(built.update) == {S.VERSION, S.VIRTUAL_TARGETS, S.STEPS} and unavailable == ()
    assert built.update[S.VERSION] == 1


def test_waypoints_are_map_points_in_order():
    # Rulebook (14 Dec): "Complete a rescue at target S1 after passing through the specified
    # waypoint." Ye's fd40550 takes waypoints [[x, y], ...] on ADD and MODIFY.
    built = build(task('S2', via=[{'x': 2.0, 'y': 1.5},
                                  {'ref': 'S1', 'direction': 'north', 'distance_m': 0.5}]),
                  instruction='Rescue S2 after passing through (2.0, 1.5) and 0.5 m north of S1.')
    assert built.ok, built.issues
    assert steps(built)['S2']['waypoints'] == [[2.0, 1.5], [1.3, 4.4]]
    parsed, _, _ = parse_update(json.dumps(built.update))
    assert parsed[0].waypoints == ((2.0, 1.5), (1.3, 4.4))
    assert 'waypoints' not in steps(build(task('S2')))['S2'], 'no via, no waypoints'
    far = build(task('S2', via=[{'x': 9.0, 'y': 1.0}]))
    assert far.categories == ['out_of_map'] and '途经点 1' in far.issues[0].detail


def test_a_modify_keeps_the_waypoints_of_the_step():
    ctx = context()
    ctx.steps['rescue-S2']['waypoints'] = [[2.0, 1.5]]
    kept = build(task('S2', count=1, robots=['robot_4']), ctx=ctx)
    assert steps(kept)['S2']['operation'] == S.MODIFY
    assert steps(kept)['S2']['waypoints'] == [[2.0, 1.5]]
    new = build(task('S2', via=[{'x': 3.0, 'y': 3.0}]), ctx=ctx)
    assert steps(new)['S2']['waypoints'] == [[3.0, 3.0]], 'new waypoints replace the old ones'


def unavailable(*names, tasks=(), ctx=None, instruction=None):
    meaning = {'ok': True, 'tasks': list(tasks), 'priority': [], 'unavailable': list(names)}
    jsonschema.validate(meaning, S.output_schema())
    built = S.build_update(meaning, ctx or context(), {'Dopey': 'robot_3'}, BOUNDS,
                           instruction=instruction)
    if built.ok:
        parse_update(json.dumps(built.update))
    return built


def test_a_robot_taken_out_goes_to_the_whole_mission():
    alone = unavailable('Dopey', instruction='Dopey is no longer available.')
    assert alone.ok, alone.issues
    assert alone.update['unavailable_robot_ids'] == ['robot_3']
    # C1 pins robot_3 and is still open: resent without it, or it would wait for good.
    assert steps(alone)['C1']['operation'] == S.MODIFY
    assert steps(alone)['C1']['required_robot_ids'] == []
    assert steps(alone)['C1']['predecessor_step_ids'] == ['rescue-S2'], 'full definition'
    _, _, out = parse_update(json.dumps(alone.update))
    assert out == ('robot_3',)
    both = unavailable('robot_3', tasks=[task('S2')],
                       instruction='robot_3 is broken; send another robot to S2.')
    assert both.ok and set(steps(both)) == {'S2', 'C1'}
    pinned = unavailable('Dopey', tasks=[task('S2', robots=['Dopey'])],
                         instruction='Dopey is out of service; Dopey goes to S2.')
    assert pinned.categories == ['robot_conflict']
    guessed = unavailable('robot_4', instruction='One robot is broken.')
    assert not guessed.ok, 'a robot the text never names is not taken out'
    assert 'unavailable_robot_ids' not in build(task('S2')).update


def test_tasks_may_be_empty_only_with_a_robot_taken_out():
    meaning = {'ok': True, 'tasks': [], 'priority': []}
    jsonschema.validate(meaning, S.output_schema())
    assert not S.build_update(meaning, context(), {}, BOUNDS).ok


def test_a_split_update_takes_the_robots_out_first():
    update = {'version': 1, 'virtual_targets': [], 'unavailable_robot_ids': ['robot_3'],
              'steps': [{'operation': 'ADD', 'step_id': 'rescue-S5', 'target_id': 'S5',
                         'robot_count': 1, 'release_step_ids': ['rescue-C2']},
                        {'operation': 'MODIFY', 'step_id': 'rescue-C2', 'target_id': 'C2',
                         'robot_count': 2, 'release_step_ids': []}]}
    first, second = S.split_update(update)
    assert first['unavailable_robot_ids'] == ['robot_3']
    assert 'unavailable_robot_ids' not in second


def test_modify_sends_the_full_new_definition():
    # Ye's first example: C1 runs with one robot, the instruction asks for two.
    built = build(task('C1', count=2))
    assert built.ok, built.issues
    assert built.update['steps'] == [{
        'operation': 'MODIFY', 'step_id': 'rescue-C1', 'target_id': 'C1', 'robot_count': 2,
        'priority': 1, 'predecessor_step_ids': ['rescue-S2'], 'required_robot_ids': ['robot_3'],
        'release_step_ids': []}]


def test_a_target_without_an_open_step_is_added():
    built = build(task('S3', robots=['robot_1']), task('S2', after=[1]))
    assert built.ok, built.issues
    s = steps(built)
    assert (s['S3']['operation'], s['S3']['step_id']) == ('ADD', 'rescue-S3-again')
    assert (s['S2']['operation'], s['S2']['predecessor_step_ids']) == (
        'MODIFY', ['rescue-S3-again'])


def test_first_update_of_a_new_plan_is_all_add():
    ctx = context()
    ctx.steps = {}
    built = build(task('T4'), task('T1', after=[1]), task('S1', after=[1]),
                  priority=[['S1'], ['T4', 'T1']],
                  ctx=S.Context(targets=dict(ctx.targets, T4={'type': 'normal', 'position':
                                [1, 1], 'status': 'pending', 'robots': []},
                                T1={'type': 'normal', 'position': [2, 2], 'status': 'pending',
                                    'robots': []}), robots=ctx.robots))
    assert built.ok, built.issues
    assert [(s['operation'], s['step_id'], s['predecessor_step_ids'], s['priority'])
            for s in built.update['steps']] == [
        ('ADD', 'rescue-T4', [], 0), ('ADD', 'rescue-T1', ['rescue-T4'], 0),
        ('ADD', 'rescue-S1', ['rescue-T4'], 1)]


def test_a_robot_taken_off_a_running_step_releases_it():
    # Ye's second example: a new virtual target at coordinates with robot_2 pinned to it.
    built = build(task(location={'x': 2.5, 'y': 3.0}, robots=['robot_2'], take_from=['S1']))
    assert built.ok, built.issues
    assert built.update == {'version': 1,
                            'virtual_targets': [{'target_id': 'V1', 'position': [2.5, 3.0]}],
                            'steps': [{'operation': 'ADD', 'step_id': 'rescue-V1',
                                       'target_id': 'V1', 'robot_count': 1, 'priority': 0,
                                       'predecessor_step_ids': [],
                                       'required_robot_ids': ['robot_2'],
                                       'release_step_ids': ['rescue-S1']}]}
    idle = build(task('S2', robots=['robot_1'], take_from=['S3']))
    assert idle.ok and steps(idle)['S2']['release_step_ids'] == [] and idle.notes


@pytest.mark.parametrize('location,expected', [
    ({'ref': 'C1', 'direction': 'east', 'distance_m': 1.0}, [3.0, 1.5]),
    ({'ref': 'S2', 'direction': 'south', 'distance_m': 0.5}, [4.0, 3.7]),
    ({'ref': 'robot_2', 'direction': 'north', 'distance_m': 2.0}, [1.0, 2.5]),
    ({'ref': 'C1', 'direction': 'north-east', 'distance_m': math.sqrt(2)}, [3.0, 2.5]),
    ({'between': ['S1', 'S2']}, [2.65, 4.05]),
    ({'x': 3.0, 'y': 3.0}, [3.0, 3.0]),
], ids=['east of a target', 'south', 'north of a robot', 'north-east', 'halfway', 'absolute'])
def test_positions_are_map_coordinates_east_x_north_y(location, expected):
    built = build(task(location=location))
    assert built.ok, built.issues
    assert built.update['virtual_targets'][0]['position'] == pytest.approx(expected)


def test_virtual_ids_continue_and_a_later_target_may_refer_to_an_earlier_one():
    ctx = context(V1={'type': 'virtual', 'status': 'pending', 'position': [3.0, 3.0],
                      'robots': []})
    built = build(task(location={'ref': 'V1', 'direction': 'west', 'distance_m': 1.0}), ctx=ctx)
    assert built.update['virtual_targets'] == [{'target_id': 'V2', 'position': [2.0, 3.0]}]


@pytest.mark.parametrize('tasks,category,code', [
    ([task('S9', robots=['robot_1'])], 'unknown_target', 102),
    ([task(location={'ref': 'S9', 'direction': 'east', 'distance_m': 1.0})],
     'unknown_target', 102),
    ([task('S2', take_from=['S9'])], 'unknown_target', 102),
    ([task('S2', robots=['Bashful'])], 'unknown_robot', 13),
    ([task(location={'ref': 'S1', 'direction': 'north', 'distance_m': 2.0})], 'out_of_map', 13),
    ([task('C1', count=4)], 'too_many_robots', 13),
    ([task('C1', added=4)], 'too_many_robots', 13),
    ([task('C1', count=2, robots=['robot_4'], avoid=['robot_4'])], 'robot_conflict', 13),
    ([task('S3', cancel=True)], 'nothing_to_cancel', 13),
    ([task('C1', hold=True)], 'hold', 13),
], ids=['unknown target', 'unknown reference', 'unknown release source', 'unknown robot',
        'outside the map', 'four robots', 'four more robots',
        'named and excluded', 'nothing to cancel', 'hold'])
def test_each_check_refuses_with_its_code_and_names_the_check(tasks, category, code):
    built = build(*tasks)
    assert not built.ok and category in built.categories
    issue = built.issues[built.categories.index(category)]
    assert issue.code == code and issue.detail.startswith(S.CHECKS[category][1])


def test_excluded_robots_and_cancellations_are_kept_as_read():
    built = build(task('C1', count=2, avoid=['robot_4']), task('S2', cancel=True), options=OFF)
    assert built.excluded_robots == {'C1': ['robot_4']} and built.cancel_targets == ['S2']


def test_virtual_target_steps_must_agree_on_the_robot_count():
    # As the coordinator: every step of a virtual target counts, completed ones included.
    ctx = context(V1={'type': 'virtual', 'status': 'ongoing', 'position': [3.0, 3.0],
                      'robots': []})
    ctx.steps['rescue-V1'] = {'target_id': 'V1', 'robot_count': 1, 'status': 'ongoing'}
    assert build(task('V1', count=2), ctx=ctx).ok, 'its only step may change its count'
    ctx.steps['rescue-V1']['status'] = 'completed'
    ctx.steps['rescue-V1-b'] = {'target_id': 'V1', 'robot_count': 1, 'status': 'ongoing'}
    assert 'robot_count_mismatch' in build(task('V1', count=2), ctx=ctx).categories
    ctx.steps['rescue-V1']['robot_count'] = 2
    ctx.steps['rescue-V1-b']['robot_count'] = 2
    assert build(task('V1', count=3), ctx=ctx).ok, 'two and three robots are both cooperative'


def test_robot_aliases_map_to_system_ids():
    built = build(task('S2', robots=['Grumpy']), names={'Grumpy': 'robot_1'})
    assert built.ok and steps(built)['S2']['required_robot_ids'] == ['robot_1']
    assert build(task('S2', robots=['grumpy']), names={'Grumpy': 'robot_1'}).ok
    assert build(task('S2', robots=['Grumpy'])).categories == ['unknown_robot']
    ambiguous = build(task('S2', robots=['grumpy']),
                      names={'Grumpy': 'robot_1', 'GRUMPY': 'robot_2'})
    assert ambiguous.categories == ['ambiguous_robot']
    assert 'robot_1' in ambiguous.issues[0].detail and 'robot_2' in ambiguous.issues[0].detail
    relative = build(task(location={'ref': 'Grumpy', 'direction': 'east', 'distance_m': 1.0}),
                     names={'Grumpy': 'robot_1'})
    assert relative.update['virtual_targets'][0]['position'] == [1.5, 0.5]


@pytest.mark.parametrize('text,expected', [
    (None, {}),
    ('Grumpy: robot_1\nDopey: robot_2\n', {'Grumpy': 'robot_1', 'Dopey': 'robot_2'}),
    ('aliases:\n  Grumpy: robot_1\n', {'Grumpy': 'robot_1'}),
    ('robot_aliases: {}\n', {}),
], ids=['no file', 'flat', 'under aliases', 'empty'])
def test_aliases_are_read_from_the_shared_config(tmp_path, text, expected):
    if text is not None:
        (tmp_path / 'real_robot').mkdir()
        (tmp_path / S.ALIASES_FILE).write_text(text)
    assert S.load_robot_aliases(tmp_path) == expected


def test_a_malformed_alias_file_is_an_error(tmp_path):
    (tmp_path / 'real_robot').mkdir()
    (tmp_path / S.ALIASES_FILE).write_text('- Grumpy\n')
    with pytest.raises(ValueError):
        S.load_robot_aliases(tmp_path)


def test_excluded_robots_behind_their_switch():
    built = build(task('C1', count=2, avoid=['robot_4']))
    assert built.ok and steps(built)['C1']['excluded_robot_ids'] == ['robot_4']
    named = build(task('C1', count=2, avoid=['Dopey']), names={'Dopey': 'robot_2'})
    assert steps(named)['C1']['excluded_robot_ids'] == ['robot_2'], 'aliases become ids'
    off = build(task('C1', count=2, avoid=['robot_4']), options=OFF)
    assert off.categories == ['unsupported'] and off.issues[0].detail.startswith('接口不支持')
    assert 'excluded_robot_ids' not in steps(build(task('C1', count=2)))['C1']


def test_cancel_behind_its_switch():
    built = build(task('S2', cancel=True), task('S3', robots=['robot_1'], avoid=['robot_4']))
    assert built.ok and built.update['steps'][0] == {'operation': 'CANCEL',
                                                     'step_id': 'rescue-S2'}
    assert built.update['steps'][1]['excluded_robot_ids'] == ['robot_4']
    assert build(task('S3', cancel=True)).categories == ['nothing_to_cancel']
    assert build(task('S2', cancel=True), options=OFF).categories == ['unsupported']
    plan = S.Plan(steps={'rescue-S2': {'target_id': 'S2', 'robot_count': 1}})
    plan.accept(built.update, 'mission-a', 3)
    assert 'rescue-S2' not in plan.steps and plan.revision == 3


def test_one_more_robot_adds_to_the_step_or_to_the_target_type():
    assert steps(build(task('C1', added=1)))['C1']['robot_count'] == 2, 'C1 runs with one'
    ctx = context()
    del ctx.steps['rescue-C1']
    assert steps(build(task('C1', added=1), ctx=ctx))['C1']['robot_count'] == 3, \
        'a cooperative target needs two, one more is three'
    assert steps(build(task('S1', added=1, robots=['robot_2'])))['S1']['robot_count'] == 2
    three = build(task('S2', robots=['robot_1', 'robot_2', 'robot_4']))
    assert three.ok and steps(three)['S2']['robot_count'] == 3
    capped = build(task('S2', count=3), options=S.Options(max_robots=2))
    assert capped.categories == ['too_many_robots'] and '上限 2' in capped.issues[0].detail


def test_naming_fewer_robots_keeps_the_count_the_step_needs():
    # Card 10c: "send robot_3 to C1" made a cooperative C1 a one-robot rescue.
    ctx = context()
    ctx.steps['rescue-C1']['robot_count'] = 2
    assert steps(build(task('C1', robots=['robot_3']), ctx=ctx))['C1']['robot_count'] == 2
    del ctx.steps['rescue-C1']
    assert steps(build(task('C1', robots=['robot_3']), ctx=ctx))['C1']['robot_count'] == 2
    assert steps(build(task('C1', count=1, robots=['robot_3'])))['C1']['robot_count'] == 1, \
        'an explicit total, even a downgrade to one, is kept'
    assert steps(build(task('S2', robots=['robot_1', 'robot_4'])))['S2']['robot_count'] == 2


def test_aliases_are_resolved_before_repeats_are_dropped():
    names = {'Grumpy': 'robot_1'}
    built = build(task('C1', robots=['Grumpy', 'robot_1', 'grumpy']), names=names)
    assert built.ok and steps(built)['C1']['required_robot_ids'] == ['robot_1']
    assert steps(built)['C1']['robot_count'] == 1, 'one named robot, C1 runs with one here'
    avoid = build(task('S2', avoid=['Grumpy', 'robot_1']), names=names)
    assert steps(avoid)['S2']['excluded_robot_ids'] == ['robot_1']
    unknown = build(task('S2', robots=['Bashful', 'Bashful']))
    assert unknown.categories == ['unknown_robot'], 'a repeated unknown name is reported once'


def test_a_single_priority_tier_ranks_above_the_rest():
    built = build(task('S2'), task('S3', robots=['robot_1']), priority=[['S2']])
    assert (steps(built)['S2']['priority'], steps(built)['S3']['priority']) == (1, 0)
    two = build(task('S2'), task('S3', robots=['robot_1']), priority=[['S2'], ['S3']])
    assert (steps(two)['S2']['priority'], steps(two)['S3']['priority']) == (1, 0)


def test_releasing_and_changing_the_same_step_is_sent_as_two_batches():
    # Card 10c: the prompt's own example; the coordinator refuses it as one batch.
    built = build(task('S2', robots=['robot_2'], take_from=['C1']),
                  task('C1', robots=['robot_4']))
    assert built.ok, built.issues
    first, second = S.split_update(built.update)
    assert [(s['operation'], s['target_id'], s['release_step_ids']) for s in first['steps']] == [
        ('MODIFY', 'S2', ['rescue-C1'])]
    assert [(s['operation'], s['step_id']) for s in second['steps']] == [('MODIFY', 'rescue-C1')]
    assert second['virtual_targets'] == []
    for part in (first, second):
        parse_update(json.dumps(part))
    single = build(task('S2', robots=['robot_2'], take_from=['C1']))
    assert S.split_update(single.update) == [single.update], 'nothing else is split'


def test_a_robot_the_instruction_does_not_name_is_not_pinned():
    # Card 10d: the model added robots of its own choosing to required_robot_ids.
    built = build(task('S2', robots=['robot_2', 'robot_4']), instruction='Send robot_2 to S2.')
    assert built.ok and steps(built)['S2']['required_robot_ids'] == ['robot_2']
    assert steps(built)['S2']['robot_count'] == 1
    assert any('robot_4' in n for n in built.notes)
    picked = build(task('S2', robots=['robot_4']), instruction='Send an available robot to S2.')
    assert picked.ok and steps(picked)['S2']['required_robot_ids'] == []
    assert steps(build(task('S2', robots=['robot_4'])))['S2']['required_robot_ids'] == [
        'robot_4'], 'without the text (older callers) nothing is dropped'


@pytest.mark.parametrize('instruction, robots, names', [
    ('GRUMPY goes to S2 now', ['robot_1'], {'Grumpy': 'robot_1'}),
    ('grumpy goes to S2 now', ['Grumpy'], {'Grumpy': 'robot_1'}),
    ('robot 1 goes to S2 now', ['robot_1'], None),
    ('Robot_1 goes to S2 now', ['robot_1'], None),
], ids=['alias in capitals', 'alias in lower case', 'id with a space', 'id in another case'])
def test_a_named_robot_is_kept_whatever_way_the_text_writes_it(instruction, robots, names):
    built = build(task('S2', robots=robots), names=names, instruction=instruction)
    assert built.ok and steps(built)['S2']['required_robot_ids'] == ['robot_1']


def test_a_robot_named_only_as_the_one_to_join_is_kept():
    built = build(task('C1', robots=['robot_1', 'robot_3']),
                  instruction='Send robot_1 to C1 to join robot_3.')
    assert built.ok and steps(built)['C1']['required_robot_ids'] == ['robot_1', 'robot_3']
    prefix = build(task('S2', robots=['robot_1']), instruction='Send robot_12 to S2.')
    assert steps(prefix)['S2']['required_robot_ids'] == [], 'robot_12 does not name robot_1'


def test_the_team_alias_table_resolves_the_real_robot_names():
    # config/real_robot/robot_aliases.yaml as in the repository, in step with robots.yaml
    # (Huang swaps robot_1 and robot_2 for some test days).
    config = PACKAGE.parents[1] / 'config'
    robots = yaml.safe_load((config / 'real_robot' / 'robots.yaml').read_text())['robots']
    ids = {robot['name']: rid for rid, robot in robots.items()}
    names = S.load_robot_aliases(config)
    assert names == dict(ids, **{'Happy-wheels': ids['Happy']})
    for name, instruction in (('Grumpy', 'send Grumpy to S2'),
                              ('Bashful', 'Bashful, take S2 please'),
                              ('Happy-wheels', 'Send Happy-wheels to rescue target S2.'),
                              ('Happy', 'Send Happy-wheels to rescue target S2.')):
        built = build(task('S2', robots=[name]), names=names, instruction=instruction)
        assert built.ok, (name, built.issues)
        assert steps(built)['S2']['required_robot_ids'] == [names[name]], name


def test_official_robot_ids_follow_the_team_names():
    # Organisers' 15 Dec guide: R1_grumpy ... R4_happy_wheels, also R1 ... R4 at the start.
    names = S.with_official_ids({'Grumpy': 'robot_2', 'Bashful': 'robot_1', 'Happy': 'robot_4'})
    assert (names['R1'], names['R1_grumpy'], names['R2_bashful']) == (
        'robot_2', 'robot_2', 'robot_1')
    assert 'R3' not in names, 'no team name for Dopey, no official alias'
    assert S.official_robot_ids(names) == {'robot_2': 'R1_grumpy', 'robot_1': 'R2_bashful',
                                           'robot_4': 'R4_happy_wheels'}
    for name, instruction, rid in (('R1', 'Send R1 to rescue target S2.', 'robot_2'),
                                   ('R1_grumpy', 'Send R1_grumpy to rescue target S2.', 'robot_2'),
                                   ('r4', 'r4 should take S2', 'robot_4')):
        built = build(task('S2', robots=[name]), names=names, instruction=instruction)
        assert built.ok, (name, built.issues)
        assert steps(built)['S2']['required_robot_ids'] == [rid], name
    kept = S.with_official_ids({'Grumpy': 'robot_1', 'R1': 'robot_3'})
    assert kept['R1'] == 'robot_3', 'an alias the file sets is not overwritten'


def test_submission_records_are_in_the_organisers_format():
    records = {
        'instructions': [
            {'instruction_id': 'm1', 'run_id': 'r', 'text': 'Send R1 to S2.',
             'received_at': 100.0},
            {'instruction_id': 'm2', 'run_id': 'r', 'text': 'Send a robot to C9.',
             'received_at': 99.0}],
        'llm_outputs': [
            {'instruction_id': 'm1', 'model_name': 'qwen3-14b-q4_k_m', 'model_version': 'x',
             'prompt_version': 'en-s3-v5', 'raw_model_output': '{"ok":true}',
             'reading': {}, 'replied_at': 104.25,
             'update_json': {'version': 1, 'virtual_targets': [], 'steps': [
                 {'operation': 'ADD', 'step_id': 'rescue-S2', 'target_id': 'S2',
                  'robot_count': 1, 'required_robot_ids': ['robot_2'],
                  'excluded_robot_ids': ['robot_9']}], 'unavailable_robot_ids': ['robot_2']},
             'accepted': True, 'revision': 3, 'message': ''},
            {'instruction_id': 'm2', 'model_name': 'qwen3-14b-q4_k_m', 'model_version': 'x',
             'prompt_version': 'en-s3-v5', 'raw_model_output': '{"ok":true}',
             'reading': {}, 'replied_at': 105.0,
             'issues': [{'code': 102, 'step_id': '', 'target_id': 'C9', 'detail': '未知目标 C9'}]}]}
    instructions, outputs = S.submission_records(records, 100.0, {'robot_2': 'R1_grumpy'})
    assert instructions == [
        {'instruction_id': 'm1', 'time_s': 0.0, 'text': 'Send R1 to S2.'},
        {'instruction_id': 'm2', 'time_s': 0.0, 'text': 'Send a robot to C9.'}], \
        'text unchanged, time from the Stage 3 start and never negative'
    assert [set(o) for o in outputs] == [{'instruction_id', 'time_s', 'output'}] * 2
    accepted, refused = (o['output'] for o in outputs)
    assert outputs[0]['time_s'] == 4.25 and accepted['model_text'] == '{"ok":true}'
    step = accepted['update']['steps'][0]
    assert (step['required_robot_ids'], step['excluded_robot_ids']) == (['R1_grumpy'],
                                                                        ['robot_9'])
    assert records['llm_outputs'][0]['update_json']['steps'][0]['required_robot_ids'] == [
        'robot_2'], 'the records themselves are not renamed'
    assert accepted['update']['unavailable_robot_ids'] == ['R1_grumpy']
    assert accepted['result'] == 'accepted'
    assert (refused['result'], refused['reasons'], 'update' in refused) == (
        'refused', ['未知目标 C9'], False)
    json.dumps([instructions, outputs], allow_nan=False)


def test_release_only_from_a_running_step_that_holds_the_named_robot():
    # Card 10d: release_step_ids the coordinator would refuse are dropped, not the update.
    moved = build(task('S2', robots=['robot_3'], take_from=['C1']),
                  instruction='Pull robot_3 off C1 and send it to S2.')
    assert steps(moved)['S2']['release_step_ids'] == ['rescue-C1']
    wrong = build(task('S2', robots=['robot_1'], take_from=['C1']),
                  instruction='Move robot_1 from C1 to S2.')
    assert wrong.ok and steps(wrong)['S2']['release_step_ids'] == []
    assert any('不在 C1 上' in n for n in wrong.notes)
    pending = build(task('S1', take_from=['S2']), instruction='Take a robot from S2 to S1.')
    assert pending.ok and steps(pending)['S1']['release_step_ids'] == []
    assert any('没有在执行' in n for n in pending.notes)
    unnamed = build(task('S2', take_from=['C1']), instruction='Move a robot from C1 to S2.')
    assert unnamed.ok and steps(unnamed)['S2']['release_step_ids'] == [], \
        'the coordinator releases only for a named robot on the source'


def test_a_task_does_not_release_its_own_step():
    built = build(task('S2', robots=['robot_2'], take_from=['C1']),
                  task('C1', robots=['robot_4'], take_from=['C1']))
    assert built.ok and steps(built)['C1']['release_step_ids'] == [] and built.notes
    assert len(S.split_update(built.update)) == 2


def test_a_target_a_robot_is_taken_from_is_never_cancelled():
    built = build(task('S1', robots=['robot_2'], take_from=['S2']), task('S2', cancel=True))
    assert built.ok and [s['operation'] for s in built.update['steps']] == ['MODIFY']
    assert built.update['steps'][0]['release_step_ids'] == ['rescue-S2'] and built.notes


def test_a_hold_is_refused_and_never_a_cancel():
    for options in (S.Options(), OFF):
        built = build(task('C1', hold=True), options=options)
        assert built.categories == ['hold'] and not built.cancel_targets
        assert not built.update['steps']


def test_the_plan_remembers_revisions_and_full_step_definitions():
    plan = S.Plan()
    first = build(task(location={'x': 3.0, 'y': 3.0}, robots=['robot_4']))
    plan.accept(first.update, 'mission-a', 1)
    assert (plan.mission_id, plan.revision, plan.virtual) == ('mission-a', 1, {'V1': [3.0, 3.0]})
    assert plan.steps['rescue-V1'] == {
        'step_id': 'rescue-V1', 'target_id': 'V1', 'robot_count': 1, 'priority': 0,
        'predecessor_step_ids': [], 'required_robot_ids': ['robot_4'], 'release_step_ids': []}
    ctx = context(V1={'type': 'virtual', 'status': 'ongoing', 'position': [3.0, 3.0],
                      'robots': ['robot_4']})
    ctx.steps['rescue-V1'] = dict(plan.steps['rescue-V1'], status='ongoing')
    second = build(task('V1', count=2, robots=['robot_4', 'robot_1']), ctx=ctx)
    assert steps(second)['V1']['operation'] == 'MODIFY'
    plan.accept(second.update, 'mission-a', 2)
    assert plan.revision == 2 and plan.steps['rescue-V1']['robot_count'] == 2


@pytest.mark.parametrize('meaning', [
    {'ok': True, 'priority': [], 'tasks': [task('S1'), task('S1')]},
    {'ok': True, 'priority': [], 'tasks': [task('S1', location={'x': 1.0, 'y': 1.0})]},
    {'ok': True, 'priority': [], 'tasks': [task(None)]},
    {'ok': True, 'priority': [], 'tasks': [task('S1', after=[1])]},
], ids=['same target twice', 'target and location', 'neither', 'waits for itself'])
def test_malformed_readings_are_unstructured(meaning):
    built = S.build_update(meaning, context(), None, BOUNDS)
    assert not built.ok and [i.code for i in built.issues] == [12]


def test_model_entry_point_uses_the_stage3_prompt_and_schema():
    answer = {'ok': True, 'priority': [], 'tasks': [
        task(location={'ref': 'C1', 'direction': 'east', 'distance_m': 1.0}, count=2)]}
    stand_in = StandIn(json.dumps(answer))
    interp = M.ModelInterpreter(M.load_config(output='rescue_update'), transport=stand_in)
    result = interp.interpret_update('new coop victim 1 m east of C1', context())
    assert result.ok and result.meaning == answer
    payload = stand_in.calls[0][0]
    assert 'changes to a running multi-robot rescue mission' in payload['messages'][0]['content']
    assert json.loads(payload['messages'][1]['content'])['instruction'].startswith('new coop')
    assert payload['response_format']['json_schema']['schema'] == S.output_schema()
    assert interp.trace.path == 'model' and interp.trace.raw == stand_in.content


@pytest.mark.parametrize('content,code', [
    (json.dumps({'ok': False, 'code': 13}), 13), ('not json', 12)])
def test_model_entry_point_failures(content, code):
    interp = M.ModelInterpreter(M.load_config(), transport=StandIn(content))
    result = interp.interpret_update('whatever', context())
    assert not result.ok and [i.code for i in result.issues] == [code]


def test_config_keeps_the_task2b_output_by_default(monkeypatch):
    for var in ('EDGEAI_OUTPUT', 'EDGEAI_PROMPT_VERSION_S3'):
        monkeypatch.delenv(var, raising=False)
    config = M.load_config()
    assert (config.output, config.stage3_prompt_version) == ('mission_plan', 'en-s3-v6')
    assert config.stage3_options() == S.Options(excluded_robots=True, cancel=True, max_robots=3)
    monkeypatch.setenv('EDGEAI_S3_MAX_ROBOTS', '2')
    assert M.load_config().stage3_options().max_robots == 2
    monkeypatch.setenv('EDGEAI_S3_CANCEL', 'false')
    assert not M.load_config().stage3_options().cancel
    monkeypatch.setenv('EDGEAI_OUTPUT', 'rescue_update')
    assert M.load_config().output == 'rescue_update'
    with pytest.raises(M.ModelConfigError):
        M.load_config(output='mission_update')


def test_more_robots_than_the_exclusions_leave_is_a_contradiction():
    # Dev d3-095: "three idle robots to C1 ... none of robot_2, robot_3 or robot_4".
    built = build(task('C1', count=3, avoid=['robot_2', 'robot_3', 'robot_4']))
    assert built.categories == ['robot_conflict'] and '只剩 1 台' in built.issues[0].detail
    assert build(task('C1', count=2, avoid=['robot_3', 'robot_4'])).ok
    guessed = build(task('S2', count=3, avoid=['robot_2', 'robot_3']),
                    instruction='Three idle robots to S2, leave the cooperative work alone.')
    assert guessed.ok, 'exclusions the text does not name are not counted'
