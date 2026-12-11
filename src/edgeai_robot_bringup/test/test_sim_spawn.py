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

"""Robot model options: the simulated camera sensor, start poses, camera and LiDAR mounts."""

import importlib.util
import math
from pathlib import Path
import re

import pytest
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


def camera_joint(mappings):
    urdf = xacro.process_file(str(DESCRIPTION / 'urdf' / 'edgeai_robot_real.urdf.xacro'),
                              mappings={'robot_id': 'robot_1', **mappings}).toxml()
    match = re.search(r'<joint name="camera_joint".*?<origin rpy="([^"]+)" xyz="([^"]+)"',
                      urdf, re.S)
    return [float(v) for v in match.group(2).split()], [float(v) for v in match.group(1).split()]


def test_real_camera_mount_falls_back_to_the_robot_file_then_the_organizers(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'real_robot_launch', ROOT / 'src/edgeai_robot_bringup/launch/real_robot.launch.py')
    real_robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(real_robot)
    empty = dict.fromkeys(real_robot.CAMERA_MOUNT, '')
    assert real_robot.camera_mount(tmp_path, 'robot_1', empty) == real_robot.ORGANIZER_MOUNT
    (tmp_path / 'real_robot').mkdir()
    (tmp_path / 'real_robot' / 'robot_1_camera.yaml').write_text(
        'camera_z: 0.12\ncamera_pitch: -0.05\n')
    mount = real_robot.camera_mount(tmp_path, 'robot_1', {**empty, 'camera_pitch': '0.1'})
    assert mount == {'camera_x': '0.090', 'camera_y': '0.0175', 'camera_z': '0.12',
                     'camera_pitch': '0.1'}
    (tmp_path / 'real_robot' / 'robot_1_camera.yaml').write_text('camera_roll: 0.1\n')
    with pytest.raises(RuntimeError):
        real_robot.camera_mount(tmp_path, 'robot_1', empty)


def test_camera_mount_is_given_from_base_footprint():
    # base_link lies wheel_x (0.0875 m) behind and wheel_radius (0.049 m) above
    # base_footprint; the camera joint hangs off base_link.
    xyz, rpy = camera_joint({})
    assert xyz == pytest.approx([0.175, 0.0, 0.051]) and rpy == pytest.approx([0, -0.26, 0])
    xyz, rpy = camera_joint({'camera_x': '0.090', 'camera_y': '0.0175', 'camera_z': '0.105',
                             'camera_pitch': '0.0'})
    assert xyz == pytest.approx([0.090 + 0.0875, 0.0175, 0.105 - 0.049])
    assert rpy == pytest.approx([0, 0, 0])


def lidar_joint(mappings):
    urdf = xacro.process_file(str(DESCRIPTION / 'urdf' / 'edgeai_robot_real.urdf.xacro'),
                              mappings={'robot_id': 'robot_1', **mappings}).toxml()
    match = re.search(r'<joint name="lidar_joint".*?<origin rpy="([^"]+)" xyz="([^"]+)"',
                      urdf, re.S)
    return [float(v) for v in match.group(2).split()], [float(v) for v in match.group(1).split()]


def test_lidar_mount_and_scan_mask_come_from_the_robot_file(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'real_robot_launch', ROOT / 'src/edgeai_robot_bringup/launch/real_robot.launch.py')
    real_robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(real_robot)
    assert real_robot.lidar_settings(tmp_path, 'robot_1') == ({}, [])
    lidar_file = tmp_path / 'real_robot' / 'robot_1_lidar.yaml'
    lidar_file.parent.mkdir()
    lidar_file.write_text('lidar_yaw: 3.1416\nscan_mask_deg: [[170, -170], [-20, -5]]\n')
    assert real_robot.lidar_settings(tmp_path, 'robot_1') == (
        {'lidar_yaw': '3.1416'}, [170.0, -170.0, -20.0, -5.0])
    for wrong in ('lidar_roll: 0.1\n', 'scan_mask_deg: [[10, 20, 30]]\n',
                  'scan_mask_deg: [[0, 200]]\n', 'scan_mask_deg: [10, 20]\n'):
        lidar_file.write_text(wrong)
        with pytest.raises(RuntimeError):
            real_robot.lidar_settings(tmp_path, 'robot_1')


def test_a_scan_mask_the_hardware_cannot_apply_is_reported():
    spec = importlib.util.spec_from_file_location(
        'real_robot_launch', ROOT / 'src/edgeai_robot_bringup/launch/real_robot.launch.py')
    real_robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(real_robot)
    assert real_robot.unused_mask_note('robot_1', 'organizer', [170.0, -170.0]) == ''
    assert real_robot.unused_mask_note('robot_1', 'robp', []) == ''
    assert 'not applied' in real_robot.unused_mask_note('robot_1', 'robp', [170.0, -170.0])


def test_lidar_mount_is_given_from_base_footprint():
    # The defaults keep the modelled post: 0.044 m above the support's centre.
    xyz, rpy = lidar_joint({})
    assert xyz == pytest.approx([0.0, 0.0, 0.044]) and rpy == pytest.approx([0, 0, 0])
    xyz, rpy = lidar_joint({'lidar_x': '0.05', 'lidar_y': '0.0', 'lidar_z': '0.20',
                            'lidar_yaw': '3.1416'})
    assert xyz == pytest.approx([0.05 + 0.0875 - 0.10, -0.08, 0.20 - 0.049 - 0.062])
    assert rpy == pytest.approx([0, 0, 3.1416])


def test_robot_table_gives_the_organizer_domains_and_matches_the_aliases(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'real_robot_launch', ROOT / 'src/edgeai_robot_bringup/launch/real_robot.launch.py')
    real_robot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(real_robot)
    config = ROOT / 'config'
    robots = yaml.safe_load((config / 'real_robot/robots.yaml').read_text())['robots']
    assert {real_robot.robot_domain(config, rid) for rid in robots} == {0, 2, 3, 5}
    assert real_robot.robot_domain(config, 'robot_1', '7') == 7
    aliases = yaml.safe_load((config / 'real_robot/robot_aliases.yaml').read_text())['aliases']
    # Every robot's name is an alias of it; extra aliases (other spellings) name a known robot.
    assert {entry['name']: rid for rid, entry in robots.items()}.items() <= aliases.items()
    assert set(aliases.values()) <= set(robots)
    with pytest.raises(RuntimeError):
        real_robot.robot_domain(tmp_path, 'robot_1')
