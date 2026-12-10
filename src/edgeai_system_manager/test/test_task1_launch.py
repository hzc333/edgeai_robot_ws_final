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

"""What task1.launch.py starts on a real robot, on the edge node and in simulation."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / 'src/edgeai_system_manager/launch/task1.launch.py'
RUN = 'run-20261207T120000Z-12345678'


def _module():
    spec = importlib.util.spec_from_file_location('task1_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _actions(tmp_path, **arguments):
    """Run the launch file's setup with its defaults overridden by `arguments`."""
    module = _module()
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        name = getattr(action, 'name', None)
        if name is not None and hasattr(action, 'default_value'):
            context.launch_configurations[name] = _text(context, action.default_value)
    context.launch_configurations.update(
        {'runs_root': str(tmp_path), 'run_id': RUN, 'config_dir': str(ROOT / 'config'),
         'scenario': 'midterm', 'rescue': 'frozen', **arguments})
    return context, module.setup(context)


def _nodes(actions):
    return [a for a in actions if isinstance(a, Node)]


def _executables(actions):
    return [a.node_executable for a in _nodes(actions)]


def _includes(context, actions):
    """Launch file name -> its arguments, for each included launch file."""
    found = {}
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            source = _text(context, action.launch_description_source
                           ._LaunchDescriptionSource__location)
            found[Path(source).name] = {_text(context, name): _text(context, value)
                                        for name, value in action.launch_arguments}
    return found


def _text(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _parameters(node):
    """Return a node's parameters, with substitutions performed as launch_ros does."""
    context = LaunchContext()
    merged = {}
    for entry in node._Node__parameters:
        for name, value in entry.items():
            if isinstance(value, (tuple, list)) and all(hasattr(v, 'perform') for v in value):
                value = yaml.safe_load(_text(context, value))   # as launch_ros evaluates it
            merged[_text(context, name)] = value
    return merged


def _stacks(context, actions):
    """Return the robot_stack includes started once the map/TF gate passes."""
    handler = next(a for a in actions if isinstance(a, RegisterEventHandler))
    event = type('Exit', (), {'returncode': 0})()
    return [_includes(context, [include])['robot_stack.launch.py']
            for include in handler.event_handler._OnActionEventBase__on_event(event, context)]


def test_real_robot_1_runs_hardware_slam_detection_and_its_stack(tmp_path):
    context, actions = _actions(tmp_path, simulation='false', side='robots',
                                robot='robot_1', camera_z='0.12', max_linear_cap_mps='0.1')
    real = _includes(context, actions)['real_robot.launch.py']
    assert real['robot_id'] == 'robot_1' and real['hardware'] == 'organizer'
    assert real['detector'] == 'true' and real['camera_z'] == '0.12'
    assert 'camera_x' not in real                # unset: real_robot.launch.py's default
    executables = _executables(actions)
    assert 'slam_runner' in executables and 'static_transform_publisher' in executables
    assert 'target_detector' not in executables  # started with the hardware instead
    recorder = next(n for n in _nodes(actions) if n.node_executable == 'detection_recorder')
    assert _parameters(recorder)['robot_ids'] == 'robot_1'
    remaps = {_text(context, k): _text(context, v) for k, v in recorder._Node__remappings}
    assert remaps['/robot_1/camera/image'] == '/robot_1/camera/color/image_raw'
    assert remaps['/robot_1/camera/camera_info'] == '/robot_1/camera/color/camera_info'
    gate = next(n for n in _nodes(actions) if n.node_executable == 'wait_mapping')
    assert _parameters(gate)['timeout_s'] > 90.0
    [stack] = _stacks(context, actions)
    assert stack['robot_id'] == 'robot_1' and stack['nav_mode'] == 'slam'
    assert stack['use_sim_time'] == 'false' and stack['nav_profile'] == 'real'
    assert stack['max_linear_cap_mps'] == '0.1' and stack['max_angular_cap_radps'] == ''


def test_arena_file_reaches_every_node_and_the_recorder(tmp_path, monkeypatch):
    monkeypatch.delenv('EDGEAI_DEVELOPMENT_ARENA', raising=False)
    arena = tmp_path / 'arena.yaml'
    arena.write_text('aruco:\n  marker_size_m: 0.2\n')
    context, actions = _actions(tmp_path, simulation='false', side='robots',
                                robot='robot_1', arena_file=str(arena))
    first = actions[0]
    assert _text(context, first.name) == 'EDGEAI_DEVELOPMENT_ARENA'
    assert _text(context, first.value) == str(arena.resolve())
    recorder = next(n for n in _nodes(actions) if n.node_executable == 'detection_recorder')
    assert _parameters(recorder)['marker_size_m'] == 0.2
    monkeypatch.delenv('EDGEAI_DEVELOPMENT_ARENA', raising=False)
    with pytest.raises(ValueError):
        _actions(tmp_path, side='edge', simulation='false',
                 arena_file=str(tmp_path / 'missing.yaml'))


def test_real_parked_robot_runs_only_its_own_side(tmp_path):
    context, actions = _actions(tmp_path, simulation='false', side='robots',
                                robot='robot_3', parked_robots='robot_3,robot_4',
                                hardware='robp')
    real = _includes(context, actions)['real_robot.launch.py']
    assert real['hardware'] == 'robp' and real['detector'] == 'false'
    executables = _executables(actions)
    assert not {'slam_runner', 'detection_recorder', 'static_transform_publisher'} \
        & set(executables)
    [stack] = _stacks(context, actions)
    assert stack['robot_id'] == 'robot_3' and stack['nav_mode'] == 'amcl'
    assert stack['parked_start_pose_id'] == 'start_robot_3'


def test_real_edge_side_runs_the_coordinator_on_the_system_clock(tmp_path):
    context, actions = _actions(tmp_path, simulation='false', side='edge')
    coordinator = next(n for n in _nodes(actions) if n.node_executable == 'coordinator')
    parameters = _parameters(coordinator)
    assert parameters['platform'] == 'real' and parameters['use_sim_time'] is False
    assert 'robot_stack.launch.py' not in str(actions) and not _includes(context, actions)


@pytest.mark.parametrize('arguments', [
    {'simulation': 'false'},                                     # side:=all
    {'simulation': 'false', 'side': 'robots'},                   # no robot:=
    {'simulation': 'true', 'side': 'robots', 'robot': 'robot_1'},
    {'simulation': 'false', 'side': 'robots', 'robot': 'robot_3'},  # not a robot of the run
    {'explorers': '3'},
    {'explorers': '2', 'rescue': 'midterm'},                     # the midterm Part 2 returns
])
def test_invalid_real_robot_arguments(tmp_path, arguments):
    with pytest.raises(ValueError):
        _actions(tmp_path, **arguments)


def test_simulation_still_starts_every_stack(tmp_path):
    context, actions = _actions(tmp_path, side='robots', parked_robots='robot_3')
    assert 'midterm_sim.launch.py' in _includes(context, actions)
    stacks = _stacks(context, actions)
    assert [s['robot_id'] for s in stacks] == ['robot_1', 'robot_2', 'robot_3']
    assert all(s['use_sim_time'] == 'true' and s['nav_profile'] == 'sim' for s in stacks)
    assert _executables(actions).count('target_detector') == 2


def test_two_explorers_on_the_edge_merge_maps_and_coordinate(tmp_path):
    context, actions = _actions(tmp_path, simulation='false', side='edge', explorers='2')
    coordinators = [_parameters(n) for n in _nodes(actions)
                    if n.node_executable == 'exploration_coordinator']
    assert [(c.get('robot_id', 'robot_1'), c['partner_robot_ids']) for c in coordinators] == [
        ('robot_1', 'robot_2'), ('robot_2', 'robot_1')]
    mapping = _parameters(next(n for n in _nodes(actions) if n.node_executable == 'map_manager'))
    assert mapping['extra_slam_robots'] == 'robot_2:robot_2/arena_odom'
    assert mapping['slam_runner'] == '/robot_1/slam_runner'
    manager = _parameters(next(n for n in _nodes(actions)
                               if n.node_executable == 'system_manager'))
    assert manager['slam_robot_ids'] == 'robot_1,robot_2'
    assert 'robot_2' not in manager['start_pose_ids']


def test_real_robot_2_maps_itself_only_as_an_explorer(tmp_path):
    context, actions = _actions(tmp_path, simulation='false', side='robots', robot='robot_2',
                                explorers='2')
    runner = _parameters(next(n for n in _nodes(actions) if n.node_executable == 'slam_runner'))
    assert runner['robot_id'] == 'robot_2' and runner['odom_frame'] == 'robot_2/arena_odom'
    assert 'static_transform_publisher' in _executables(actions)
    gate = next(n for n in _nodes(actions) if n.node_executable == 'wait_mapping')
    assert _parameters(gate)['tf_robots'] == 'robot_2'
    [stack] = _stacks(context, actions)
    assert stack['nav_mode'] == 'slam' and stack['odom_origin_pose_id'] == 'midterm_robot_2'
    assert stack['parked_start_pose_id'] == ''
    # One explorer (the default): robot_2 waits parked for robot_1's map as before.
    context, actions = _actions(tmp_path, simulation='false', side='robots', robot='robot_2')
    assert 'slam_runner' not in _executables(actions)
    [stack] = _stacks(context, actions)
    assert stack['nav_mode'] == 'amcl' and stack['parked_start_pose_id'] == 'midterm_robot_2'


def test_simulated_two_explorers_both_map_before_their_stacks_start(tmp_path):
    context, actions = _actions(tmp_path, side='robots', explorers='2')
    gate = next(n for n in _nodes(actions) if n.node_executable == 'wait_mapping')
    assert _parameters(gate)['tf_robots'] == 'robot_1,robot_2'
    stacks = _stacks(context, actions)
    assert [(s['robot_id'], s['nav_mode']) for s in stacks] == [
        ('robot_1', 'slam'), ('robot_2', 'slam')]
