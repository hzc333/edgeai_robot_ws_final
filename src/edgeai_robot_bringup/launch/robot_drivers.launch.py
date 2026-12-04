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
The organizers' hardware drivers of one robot, renamed into its namespace.

robp_phidgets (motors, encoders, IMU) and sllidar_node (RPLIDAR) come from the
organizers' robot software (https://github.com/KTH-CAS-UAV/robp_robot) and may be
installed in a different ROS environment than this workspace. This file therefore
uses nothing but launch and launch_ros, so it also runs from the source checkout in
that environment:

    cd <checkout>/src/edgeai_robot_bringup/launch
    ros2 launch robot_drivers.launch.py robot_id:=robot_1

Then start real_robot.launch.py hardware:=none in this workspace. With both
drivers installed here, real_robot.launch.py hardware:=robp includes this file.

robp_phidgets publishes and subscribes absolute topics (/motor/..., /imu/...);
they are remapped under /<robot_id>, otherwise four robots on one network would
drive each other. Its parameters are those of the organizers' phidgets_launch.py,
except 50 Hz encoder messages (odometry above the stack's 20 Hz minimum) and
frame names prefixed with the robot ID. The LiDAR publishes scan in the
namespace, in <robot_id>/lidar_link.
"""

import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# robp_phidgets topics, all absolute in its source.
ROBP_TOPICS = ('/motor/duty_cycles', '/motor/encoders', '/motor/current_duty_cycles',
               '/imu/data_raw', '/imu/mag', '/imu/temperature')


def _launch_setup(context, *args, **kwargs):
    robot_id = LaunchConfiguration('robot_id').perform(context)
    if not re.fullmatch(r'robot_[1-4]', robot_id):
        raise RuntimeError(f'robot_id must be robot_1 ... robot_4, got {robot_id!r}')
    nodes = [Node(
        package='robp_phidgets', executable='robp_phidgets', name='robp_phidgets',
        namespace=robot_id, output='screen', emulate_tty=True,
        parameters=[{
            'motors_acceleration': 100.0,
            'motors_braking_strength': 1.0,
            'motors_data_rate': 10.0,
            'motors_failsafe_timeout_ms': 500,
            'motors_native_failsafe': True,
            'motors_native_failsafe_extra_timeout_ms': 100,
            'encoders_data_rate': 50.0,
            'spatial_frame_id': f'{robot_id}/imu_link',
            'temperature_frame_id': f'{robot_id}/imu_link',
        }],
        remappings=[(topic, f'/{robot_id}{topic}') for topic in ROBP_TOPICS])]
    if LaunchConfiguration('lidar').perform(context).lower() in ('true', '1'):
        nodes.append(Node(
            package='sllidar_ros2', executable='sllidar_node', name='rplidar',
            namespace=robot_id, output='screen', emulate_tty=True,
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port').perform(context),
                'serial_baudrate': 115200,
                'frame_id': f'{robot_id}/lidar_link',
                'inverted': False,
                'angle_compensate': True,
            }]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='robot_1'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        OpaqueFunction(function=_launch_setup),
    ])
