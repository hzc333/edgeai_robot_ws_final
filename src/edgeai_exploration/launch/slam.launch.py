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
SLAM Toolbox lifecycle with the map_manager-managed input map topic.

robot_id:=robot_1 (default) maps on /edge/slam_map as node /slam_toolbox. Another
mapping robot (two explorers in Task 1) gets its own node /<robot>/slam_toolbox, its
frames and scan, and publishes on /edge/slam_map_<robot>; its parameters are read from the
file here, because the file's slam_toolbox key names the node without a namespace. Its map
topic is set as map_name: SLAM Toolbox publishes on the absolute /map by default, which a
remapping of 'map' only reaches in the root namespace (robot_1's case).
"""

from edgeai_exploration.slam_runner import slam_map_topic
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import yaml


def _launch_setup(context, *args, **kwargs):
    robot_id = LaunchConfiguration('robot_id').perform(context)
    common = {'use_sim_time': LaunchConfiguration('use_sim_time'),
              'use_lifecycle_manager': False,
              'odom_frame': LaunchConfiguration('odom_frame')}
    if robot_id == 'robot_1':
        parameters = [LaunchConfiguration('slam_params_file'), common]
    else:
        path = LaunchConfiguration('slam_params_file').perform(context)
        with open(path, encoding='utf-8') as stream:
            values = yaml.safe_load(stream)['slam_toolbox']['ros__parameters']
        parameters = [{**values, **common, 'base_frame': f'{robot_id}/base_footprint',
                       'scan_topic': f'/{robot_id}/scan',
                       'map_name': slam_map_topic(robot_id)}]
    topic = slam_map_topic(robot_id)
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        namespace='' if robot_id == 'robot_1' else robot_id, output='screen',
        parameters=parameters,
        remappings=[('map', topic),
                    ('map_metadata', topic.replace('slam_map', 'slam_map_metadata'))])
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                              transition_id=Transition.TRANSITION_ACTIVATE))]))
    return [activate, slam,
            EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                        transition_id=Transition.TRANSITION_CONFIGURE))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('odom_frame', default_value='robot_1/odom'),
        DeclareLaunchArgument('robot_id', default_value='robot_1',
                              description='mapping robot; robot_1 keeps /edge/slam_map'),
        OpaqueFunction(function=_launch_setup)])
