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
Hardware side of one real robot in its namespace, below robot_stack.launch.py.

Starts robot_state_publisher (URDF frames prefixed with the robot ID) and
base_driver (cmd_vel -> duty cycles, encoders -> odometry), plus the motors,
encoders and LiDAR depending on hardware:

* robp: the organizers' drivers from robot_drivers.launch.py (robp_phidgets with
  its absolute topics remapped under /<robot_id>, sllidar_node when lidar:=true).
  Needs robp_phidgets and sllidar_ros2 installed in this ROS environment.
* none: nothing; the drivers already run, started from robot_drivers.launch.py in
  the environment they are installed in (docs/real_robot_deploy.md).
* fake: fake_motor_board, to run everything without a robot (no LiDAR).

base_driver reads its calibrated wheel constants and gains from
<config_dir>/real_robot/<robot_id>_base_driver.yaml when that file exists
(tools/base_calibration.py writes it); base_driver_params:=<yaml> names another file.

The camera is not started here: the RealSense node's topic and frame names
differ from what target_detector expects (camera/image, camera/camera_info in
<robot_id>/camera_optical_frame); see docs/real_robot_checklist.md.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from edgeai_common.config import find_config_dir
from edgeai_common.frames import validate_robot_id
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
import xacro


def base_driver_params(config_dir, robot_id, explicit=''):
    """Pick base_driver's calibration file: explicit, else the robot's file if present."""
    if explicit:
        return explicit
    path = Path(config_dir) / 'real_robot' / f'{robot_id}_base_driver.yaml'
    return str(path) if path.is_file() else ''


def _launch_setup(context, *args, **kwargs):
    robot_id = validate_robot_id(LaunchConfiguration('robot_id').perform(context))
    hardware = LaunchConfiguration('hardware').perform(context)
    if hardware not in ('robp', 'none', 'fake'):
        raise RuntimeError(f'hardware must be robp, none or fake, got {hardware!r}')
    config_dir = find_config_dir(LaunchConfiguration('config_dir').perform(context) or None)
    params = base_driver_params(config_dir, robot_id,
                                LaunchConfiguration('base_driver_params').perform(context))
    share = get_package_share_directory('edgeai_robot_bringup')

    description = xacro.process_file(
        os.path.join(get_package_share_directory('edgeai_robot_description'), 'urdf',
                     'edgeai_robot_real.urdf.xacro'),
        mappings={'robot_id': robot_id}).toxml()
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description,
                          'frame_prefix': f'{robot_id}/', 'use_sim_time': False}]),
        Node(package='edgeai_robot_bringup', executable='base_driver', name='base_driver',
             output='screen',
             parameters=[{'robot_id': robot_id, 'use_sim_time': False},
                         *([params] if params else [])]),
    ]
    if hardware == 'fake':
        nodes.append(Node(package='edgeai_robot_bringup', executable='fake_motor_board',
                          name='fake_motor_board', output='screen',
                          parameters=[{'robot_id': robot_id, 'encoders_rate_hz': 50.0}]))
    actions = [GroupAction([PushRosNamespace(robot_id), *nodes])]
    if hardware == 'robp':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                       'robot_drivers.launch.py')),
            launch_arguments={
                'robot_id': robot_id,
                'lidar': LaunchConfiguration('lidar').perform(context),
                'lidar_port': LaunchConfiguration('lidar_port').perform(context),
            }.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='robot_1'),
        DeclareLaunchArgument('hardware', default_value='robp',
                              description="robp: organizers' drivers from this workspace; "
                                          'none: already running; fake: fake_motor_board'),
        DeclareLaunchArgument('lidar', default_value='true', description='hardware:=robp only'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('config_dir', default_value='',
                              description='Repository config directory (default: search)'),
        DeclareLaunchArgument('base_driver_params', default_value='',
                              description='YAML with calibrated base_driver parameters '
                                          '(default: config/real_robot/<robot_id>_base_driver'
                                          '.yaml if present)'),
        OpaqueFunction(function=_launch_setup),
    ])
