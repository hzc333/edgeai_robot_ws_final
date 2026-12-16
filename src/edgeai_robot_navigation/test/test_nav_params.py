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

"""Nav2 parameter rendering: the simulation template and the real-robot overlay."""

import importlib.util
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nav_robot_launch',
                                              PACKAGE / 'launch' / 'nav_robot.launch.py')
nav_robot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nav_robot)


def render(overlay=''):
    template = (PACKAGE / 'config' / 'nav2_sim.yaml').read_text()
    return yaml.safe_load(nav_robot.render_params(template, 'robot_2', 0.3, 0.8, '/bt',
                                                  overlay))['robot_2']


def test_merge_replaces_leaves_and_keeps_the_rest():
    base = {'a': {'b': 1, 'c': {'d': 2, 'e': 3}}, 'f': [1, 2]}
    assert nav_robot.merge(base, {'a': {'c': {'d': 9}}, 'f': [3]}) == {
        'a': {'b': 1, 'c': {'d': 9, 'e': 3}}, 'f': [3]}
    assert base['a']['c']['d'] == 2


def test_real_overlay_changes_only_the_real_robot_values():
    sim = render()
    real = render((PACKAGE / 'config' / 'nav2_real.yaml').read_text())
    amcl_sim, amcl_real = sim['amcl']['ros__parameters'], real['amcl']['ros__parameters']
    assert (amcl_sim['sigma_hit'], amcl_real['sigma_hit']) == (0.08, 0.12)
    assert amcl_real['alpha1'] == 0.10 and amcl_real['scan_topic'] == '/robot_2/scan'
    assert (amcl_real['z_hit'], amcl_real['z_rand']) == (0.8, 0.2)
    assert real['localization']['ros__parameters']['scan_match_min_ratio'] == 0.7
    changed = {node for node in sim if sim[node] != real[node]}
    assert changed == {
        'amcl',
        'localization',
        'controller_server',
        'velocity_smoother',
        'collision_monitor',
        'global_costmap',
    }
    # The organizers' open-loop adapter: nothing that should move asks for less than its
    # dead band, and an in-place turn is not held at its first acceleration step.
    controller = real['controller_server']['ros__parameters']
    assert controller['general_goal_checker']['yaw_goal_tolerance'] == 3.14
    assert controller['FollowPath']['allow_reversing'] is False
    assert controller['FollowPath']['use_rotate_to_heading'] is True
    assert controller['FollowPath']['min_approach_linear_velocity'] == 0.09
    assert controller['FollowPath']['max_angular_accel'] == 20.0
    assert controller['progress_checker']['movement_time_allowance'] == 20.0
    assert real['velocity_smoother']['ros__parameters']['min_velocity'] == [-0.3, 0.0, -0.8]
    slow = real['collision_monitor']['ros__parameters']['SlowZone']
    assert (slow['linear_limit'], slow['type']) == (0.12, 'polygon')
    planning = real['global_costmap']['global_costmap']['ros__parameters']
    assert planning['footprint_padding'] == 0.05
    assert (planning['inflation_layer']
            == sim['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'])
    # Keep turning identical to sim, while trimming StopZone trailing edges on real robots.
    stop_real = real['collision_monitor']['ros__parameters']['StopZone']
    stop_sim = sim['collision_monitor']['ros__parameters']['StopZone']
    assert stop_real['forward']['points'] == (
        '[[0.165, 0.195], [0.165, -0.195], [-0.24, -0.195], [-0.24, 0.195]]')
    assert stop_real['backward']['points'] == (
        '[[0.06, 0.195], [0.06, -0.195], [-0.365, -0.195], [-0.365, 0.195]]')
    assert stop_real['turning'] == stop_sim['turning']
    assert real['local_costmap'] == sim['local_costmap']
    # Placeholders are filled in the overlay's base as well.
    assert real['controller_server']['ros__parameters']['FollowPath'][
        'desired_linear_vel'] == 0.3
