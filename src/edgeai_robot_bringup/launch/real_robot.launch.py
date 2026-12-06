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

The camera: robot_drivers.launch.py starts the RealSense (camera:=true). The URDF
places camera_link where camera_x/y/z (from base_footprint) and camera_pitch say;
the defaults are the organizers' mount (robp_launch frames_launch.xml: level,
0.090 m ahead, 0.0175 m left, 0.105 m up), to be measured on each robot.
detector:=true starts target_detector on the RealSense topics (only the exploring
robots need it).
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

# What robot_drivers.launch.py's RealSense publishes, relative to the robot namespace.
REALSENSE = {
    'camera_image_topic': 'camera/color/image_raw',
    'camera_info_topic': 'camera/color/camera_info',
    'camera_depth_topic': 'camera/aligned_depth_to_color/image_raw',
    'image_frame_id': 'camera_color_optical_frame',
}
CAMERA_MOUNT = ('camera_x', 'camera_y', 'camera_z', 'camera_pitch')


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
        mappings={'robot_id': robot_id,
                  **{name: LaunchConfiguration(name).perform(context)
                     for name in CAMERA_MOUNT}}).toxml()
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
    if LaunchConfiguration('detector').perform(context).lower() in ('true', '1'):
        nodes.append(Node(
            package='edgeai_target_perception', executable='target_detector',
            name='target_detector', output='screen',
            parameters=[{'robot_id': robot_id, 'use_sim_time': False,
                         'run_mode': LaunchConfiguration('run_mode').perform(context),
                         'config_dir': str(config_dir),
                         'use_depth': LaunchConfiguration('camera_depth').perform(context)
                         .lower() in ('true', '1'),
                         **REALSENSE}]))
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
                'camera': LaunchConfiguration('camera').perform(context),
                'camera_depth': LaunchConfiguration('camera_depth').perform(context),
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
        DeclareLaunchArgument('camera', default_value='true', description='hardware:=robp only'),
        DeclareLaunchArgument('camera_depth', default_value='false',
                              description='RealSense depth aligned to colour, used by the '
                                          'detector'),
        DeclareLaunchArgument('camera_x', default_value='0.090',
                              description='camera_link ahead of base_footprint [m]'),
        DeclareLaunchArgument('camera_y', default_value='0.0175',
                              description='camera_link left of base_footprint [m]'),
        DeclareLaunchArgument('camera_z', default_value='0.105',
                              description='camera_link above the floor [m]'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0',
                              description='camera pitched up [rad]'),
        DeclareLaunchArgument('detector', default_value='false',
                              description='start target_detector on the RealSense images'),
        DeclareLaunchArgument('run_mode', default_value='development'),
        DeclareLaunchArgument('config_dir', default_value='',
                              description='Repository config directory (default: search)'),
        DeclareLaunchArgument('base_driver_params', default_value='',
                              description='YAML with calibrated base_driver parameters '
                                          '(default: config/real_robot/<robot_id>_base_driver'
                                          '.yaml if present)'),
        OpaqueFunction(function=_launch_setup),
    ])
