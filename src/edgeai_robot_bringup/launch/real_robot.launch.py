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

Starts robot_state_publisher (URDF frames prefixed with the robot ID), the motors
and encoders, base_driver (cmd_vel -> duty cycles, encoders -> odometry) and the
LiDAR:

* hardware:=robp: the organizers' robp_phidgets node (motors, encoders, IMU),
  with the parameters of their phidgets_launch.py. It publishes and subscribes
  absolute topics (/motor/..., /imu/...), so they are remapped under /<robot_id>;
  otherwise four robots on one network would drive each other.
* hardware:=fake: fake_motor_board instead, to run everything without a robot.
* lidar:=true: sllidar_node (RPLIDAR) on lidar_port, scan on /<robot_id>/scan in
  <robot_id>/lidar_link.

The robp_phidgets and sllidar_ros2 packages come from the organizers' robot
software (https://github.com/KTH-CAS-UAV/robp_robot) and must be installed on the
robot. The camera is not started here: the RealSense node's topic and frame names
differ from what target_detector expects (camera/image, camera/camera_info in
<robot_id>/camera_optical_frame); see docs/real_robot_checklist.md.

base_driver_params:=<yaml> overrides the calibrated wheel constants and gains.
"""

import os

from ament_index_python.packages import get_package_share_directory
from edgeai_common.frames import validate_robot_id
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
import xacro

# robp_phidgets topics, all absolute in its source.
ROBP_TOPICS = ('/motor/duty_cycles', '/motor/encoders', '/motor/current_duty_cycles',
               '/imu/data_raw', '/imu/mag', '/imu/temperature')


def _launch_setup(context, *args, **kwargs):
    robot_id = validate_robot_id(LaunchConfiguration('robot_id').perform(context))
    hardware = LaunchConfiguration('hardware').perform(context)
    if hardware not in ('robp', 'fake'):
        raise RuntimeError(f'hardware must be robp or fake, got {hardware!r}')
    lidar = LaunchConfiguration('lidar').perform(context).lower() in ('true', '1')
    driver_params = LaunchConfiguration('base_driver_params').perform(context)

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
                         *([driver_params] if driver_params else [])]),
    ]
    if hardware == 'robp':
        nodes.append(Node(
            package='robp_phidgets', executable='robp_phidgets', name='robp_phidgets',
            output='screen', emulate_tty=True,
            parameters=[{
                'motors_acceleration': 100.0,
                'motors_braking_strength': 1.0,
                'motors_data_rate': 10.0,
                'motors_failsafe_timeout_ms': 500,
                'motors_native_failsafe': True,
                'motors_native_failsafe_extra_timeout_ms': 100,
                # 50 Hz encoder messages: odometry above the stack's 20 Hz minimum.
                'encoders_data_rate': 50.0,
                'spatial_frame_id': f'{robot_id}/imu_link',
                'temperature_frame_id': f'{robot_id}/imu_link',
            }],
            remappings=[(topic, f'/{robot_id}{topic}') for topic in ROBP_TOPICS]))
    else:
        nodes.append(Node(package='edgeai_robot_bringup', executable='fake_motor_board',
                          name='fake_motor_board', output='screen',
                          parameters=[{'robot_id': robot_id, 'encoders_rate_hz': 50.0}]))
    if lidar:
        nodes.append(Node(
            package='sllidar_ros2', executable='sllidar_node', name='rplidar', output='screen',
            emulate_tty=True,
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port').perform(context),
                'serial_baudrate': 115200,
                'frame_id': f'{robot_id}/lidar_link',
                'inverted': False,
                'angle_compensate': True,
            }]))
    return [GroupAction([PushRosNamespace(robot_id), *nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='robot_1'),
        DeclareLaunchArgument('hardware', default_value='robp',
                              description="robp: organizers' robp_phidgets node; fake: "
                                          'fake_motor_board (no robot needed)'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('base_driver_params', default_value='',
                              description='YAML with calibrated base_driver parameters'),
        OpaqueFunction(function=_launch_setup),
    ])
