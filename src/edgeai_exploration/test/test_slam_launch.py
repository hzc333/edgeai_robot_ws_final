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

"""slam.launch.py: each mapping robot's SLAM node, frames and map topic."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import LifecycleNode
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('slam_launch', ROOT / 'launch' / 'slam.launch.py')
slam_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(slam_launch)


def node_for(robot_id):
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_id': robot_id, 'use_sim_time': 'true', 'odom_frame': f'{robot_id}/arena_odom',
        'slam_params_file': str(ROOT / 'config' / 'slam.yaml')})
    node = next(a for a in slam_launch._launch_setup(context) if isinstance(a, LifecycleNode))

    def text(value):
        if isinstance(value, (str, int, float, bool)):
            return value
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    def evaluated(value):
        """Return a parameter value as launch_ros evaluates it (YAML of its text)."""
        if isinstance(value, (tuple, list)) and all(hasattr(v, 'perform') for v in value):
            return yaml.safe_load(text(value))
        return value
    parameters = [{text(k): evaluated(v) for k, v in entry.items()}
                  for entry in node._Node__parameters if isinstance(entry, dict)]
    remaps = {text(k): text(v) for k, v in node._Node__remappings}
    return parameters, remaps


def test_robot_1_keeps_the_parameter_file_and_its_remapped_map_topic():
    parameters, remaps = node_for('robot_1')
    assert all('map_name' not in entry for entry in parameters)
    assert remaps['map'] == '/edge/slam_map'


def test_another_explorer_sets_its_own_map_topic_frames_and_scan():
    # SLAM Toolbox publishes on map_name (absolute /map by default): a remapping of 'map'
    # would not reach it in the /robot_2 namespace, and both maps would meet on /map.
    [parameters], _ = node_for('robot_2')
    assert parameters['map_name'] == '/edge/slam_map_robot_2'
    assert parameters['base_frame'] == 'robot_2/base_footprint'
    assert parameters['scan_topic'] == '/robot_2/scan'
    assert parameters['resolution'] == 0.05            # the file's values come along
