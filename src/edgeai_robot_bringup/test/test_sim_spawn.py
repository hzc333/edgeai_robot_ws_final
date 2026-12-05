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

"""Simulated robots without a camera: no Gazebo sensor and no camera bridge."""

import importlib.util
import math
from pathlib import Path

import xacro
import yaml

ROOT = Path(__file__).resolve().parents[3]
DESCRIPTION = ROOT / 'src' / 'edgeai_robot_description'
spec = importlib.util.spec_from_file_location(
    'sim_robot_launch', DESCRIPTION / 'launch' / 'sim_robot.launch.py')
sim_robot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim_robot)


def description(camera):
    return xacro.process_file(str(DESCRIPTION / 'urdf' / 'edgeai_robot_real.urdf.xacro'),
                              mappings={'robot_id': 'robot_3', 'camera': camera}).toxml()


def test_camera_sensor_and_bridge_follow_the_camera_option():
    with_camera, without = description('true'), description('false')
    assert 'rgbd_camera' in with_camera and 'rgbd_camera' not in without
    # The camera link and its frames stay, so the TF tree is the same.
    assert 'camera_optical_frame' in without
    topics = {e['ros_topic_name'] for e in sim_robot.bridge_config('robot_3', True, False)}
    assert '/robot_3/scan' in topics and not any('camera' in t for t in topics)
    topics = {e['ros_topic_name'] for e in sim_robot.bridge_config('robot_3', True)}
    assert '/robot_3/camera/image' in topics


def test_all_four_robots_start_in_the_arena_with_room_to_turn():
    robots = yaml.safe_load((ROOT / 'config' / 'sim' / 'robots_midterm.yaml').read_text())
    poses = robots['robots']
    assert sorted(poses) == ['robot_1', 'robot_2', 'robot_3', 'robot_4']
    for pose in poses.values():
        assert 0.0 < pose['x'] < 5.0 and 0.0 < pose['y'] < 5.0
    # The start poses in the parameters are the same places.
    parameters = yaml.safe_load((ROOT / 'config' / 'competition_parameters.yaml').read_text())
    starts = parameters['development']['localization']['start_poses']
    for robot, pose_id in (('robot_1', 'midterm_robot_1'), ('robot_2', 'midterm_robot_2'),
                           ('robot_3', 'start_robot_3'), ('robot_4', 'start_robot_4')):
        assert starts[pose_id] == poses[robot]
    # Turning in place sweeps 0.36 m; a neighbour's half width (0.175 m) and peer
    # padding (0.08 m) must stay outside that circle.
    for a in poses.values():
        for b in poses.values():
            if a is not b:
                assert math.hypot(a['x'] - b['x'], a['y'] - b['y']) >= 0.36 + 0.175 + 0.08
