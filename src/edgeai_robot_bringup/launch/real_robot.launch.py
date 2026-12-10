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

Starts robot_state_publisher (URDF frames prefixed with the robot ID) and, depending
on hardware, the way to the motors and sensors:

* organizer (default): the shared robots' own stack (robot_start.sh, started by the
  organizers) already publishes odometry and sensors and drives the motors from
  /cmd_vel, in the robot's ROS domain. organizer_bridge connects it to this system's
  team domain; the domain comes from config/real_robot/robots.yaml (robot_domain:=
  overrides). No base_driver: a second odometry or motor driver must not run there.
* robp: base_driver (cmd_vel -> duty cycles, encoders -> odometry) on the organizers'
  drivers from robot_drivers.launch.py (robp_phidgets with its absolute topics remapped
  under /<robot_id>, sllidar_node when lidar:=true), for a robot without that stack.
* none: base_driver only; the drivers already run, started from robot_drivers.launch.py.
* fake: base_driver on fake_motor_board, to run everything without a robot (no LiDAR).

base_driver reads its calibrated wheel constants and gains from
<config_dir>/real_robot/<robot_id>_base_driver.yaml when that file exists
(tools/base_calibration.py writes it); base_driver_params:=<yaml> names another file.

The camera: robot_drivers.launch.py starts the RealSense (camera:=true). The URDF
places camera_link where camera_x/y/z (from base_footprint) and camera_pitch say.
An argument left empty comes from <config_dir>/real_robot/<robot_id>_camera.yaml
(the robot's measured mount, same keys) when that file has it, else from the
organizers' mount (robp_launch frames_launch.xml: level, 0.090 m ahead, 0.0175 m
left, 0.105 m up).
The LiDAR: <config_dir>/real_robot/<robot_id>_lidar.yaml, when present, gives the
measured mount (lidar_x/y/z from base_footprint, lidar_yaw; the rest keep the URDF's
modelled post) and scan_mask_deg, sectors of the scan that hit the robot itself:
[[start, end], ...] in degrees in the scan's own frame, counter-clockwise from start to
end. organizer_bridge drops those beams (hardware:=organizer only).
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
from launch.actions import LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
import xacro
import yaml

# What robot_drivers.launch.py's RealSense publishes, relative to the robot namespace.
REALSENSE = {
    'camera_image_topic': 'camera/color/image_raw',
    'camera_info_topic': 'camera/color/camera_info',
    'camera_depth_topic': 'camera/aligned_depth_to_color/image_raw',
    'image_frame_id': 'camera_color_optical_frame',
}
# The organizers' mount, used where neither an argument nor the robot's file gives one.
ORGANIZER_MOUNT = {'camera_x': '0.090', 'camera_y': '0.0175', 'camera_z': '0.105',
                   'camera_pitch': '0.0'}
CAMERA_MOUNT = tuple(ORGANIZER_MOUNT)
LIDAR_MOUNT = ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw')


def base_driver_params(config_dir, robot_id, explicit=''):
    """Pick base_driver's calibration file: explicit, else the robot's file if present."""
    if explicit:
        return explicit
    path = Path(config_dir) / 'real_robot' / f'{robot_id}_base_driver.yaml'
    return str(path) if path.is_file() else ''


def camera_mount(config_dir, robot_id, given):
    """Camera mount: the non-empty arguments, else the robot's file, else the organizers'."""
    path = Path(config_dir) / 'real_robot' / f'{robot_id}_camera.yaml'
    measured = (yaml.safe_load(path.read_text()) or {}) if path.is_file() else {}
    unknown = set(measured) - set(CAMERA_MOUNT)
    if unknown:
        raise RuntimeError(f'{path}: unknown keys {sorted(unknown)}')
    return {name: str(given.get(name) or measured.get(name, ORGANIZER_MOUNT[name]))
            for name in CAMERA_MOUNT}


def lidar_settings(config_dir, robot_id):
    """Return the LiDAR mount (xacro mappings) and flat scan_mask_deg from the robot's file."""
    path = Path(config_dir) / 'real_robot' / f'{robot_id}_lidar.yaml'
    settings = (yaml.safe_load(path.read_text()) or {}) if path.is_file() else {}
    unknown = set(settings) - {*LIDAR_MOUNT, 'scan_mask_deg'}
    if unknown:
        raise RuntimeError(f'{path}: unknown keys {sorted(unknown)}')
    mount = {name: str(float(settings[name])) for name in LIDAR_MOUNT if name in settings}
    mask = []
    for sector in settings.get('scan_mask_deg') or []:
        if (not isinstance(sector, (list, tuple)) or len(sector) != 2
                or not all(-180.0 <= float(a) <= 180.0 for a in sector)):
            raise RuntimeError(f'{path}: scan_mask_deg takes [start, end] pairs in '
                               f'-180..180 degrees, got {sector!r}')
        mask.extend(float(a) for a in sector)
    return mount, mask


def unused_mask_note(robot_id, hardware, scan_mask):
    """Return why scan_mask_deg has no effect with this hardware, or '' when it applies."""
    if scan_mask and hardware != 'organizer':
        return (f'{robot_id}: scan_mask_deg in {robot_id}_lidar.yaml is not applied: only '
                f'organizer_bridge (hardware:=organizer) drops scan beams, not {hardware}')
    return ''


def robot_domain(config_dir, robot_id, explicit=''):
    """Return the ROS domain of the robot's organizer stack: explicit, else robots.yaml."""
    if explicit:
        return int(explicit)
    path = Path(config_dir) / 'real_robot' / 'robots.yaml'
    robots = (yaml.safe_load(path.read_text()) or {}).get('robots', {}) if path.is_file() else {}
    if robot_id not in robots or 'ros_domain' not in robots[robot_id]:
        raise RuntimeError(f'{robot_id}: no ros_domain in {path}; pass robot_domain:=')
    return int(robots[robot_id]['ros_domain'])


def _launch_setup(context, *args, **kwargs):
    robot_id = validate_robot_id(LaunchConfiguration('robot_id').perform(context))
    hardware = LaunchConfiguration('hardware').perform(context)
    if hardware not in ('organizer', 'robp', 'none', 'fake'):
        raise RuntimeError(f'hardware must be organizer, robp, none or fake, got {hardware!r}')
    config_dir = find_config_dir(LaunchConfiguration('config_dir').perform(context) or None)
    params = base_driver_params(config_dir, robot_id,
                                LaunchConfiguration('base_driver_params').perform(context))
    share = get_package_share_directory('edgeai_robot_bringup')
    lidar_mount, scan_mask = lidar_settings(config_dir, robot_id)

    description = xacro.process_file(
        os.path.join(get_package_share_directory('edgeai_robot_description'), 'urdf',
                     'edgeai_robot_real.urdf.xacro'),
        mappings={'robot_id': robot_id, **lidar_mount,
                  **camera_mount(config_dir, robot_id,
                                 {name: LaunchConfiguration(name).perform(context)
                                  for name in CAMERA_MOUNT})}).toxml()
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description,
                          'frame_prefix': f'{robot_id}/', 'use_sim_time': False}]),
    ]
    if hardware == 'organizer':
        nodes.append(Node(
            package='edgeai_robot_bringup', executable='organizer_bridge',
            name='organizer_bridge', output='screen',
            parameters=[{'robot_id': robot_id, 'robot_domain': robot_domain(
                config_dir, robot_id, LaunchConfiguration('robot_domain').perform(context)),
                **({'scan_mask_deg': scan_mask} if scan_mask else {})}]))
    else:
        nodes.append(Node(
            package='edgeai_robot_bringup', executable='base_driver', name='base_driver',
            output='screen',
            parameters=[{'robot_id': robot_id, 'use_sim_time': False},
                        *([params] if params else [])]))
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
    note = unused_mask_note(robot_id, hardware, scan_mask)
    if note:
        actions.append(LogInfo(msg=note))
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
        DeclareLaunchArgument('hardware', default_value='organizer',
                              description="organizer: the shared robot's own stack (bridged); "
                                          "robp: organizers' drivers from this workspace; "
                                          'none: drivers already running; fake: '
                                          'fake_motor_board'),
        DeclareLaunchArgument('robot_domain', default_value='',
                              description='hardware:=organizer: ROS domain of the robot stack '
                                          '(default: config/real_robot/robots.yaml)'),
        DeclareLaunchArgument('lidar', default_value='true', description='hardware:=robp only'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('camera', default_value='true', description='hardware:=robp only'),
        DeclareLaunchArgument('camera_depth', default_value='false',
                              description='RealSense depth aligned to colour, used by the '
                                          'detector'),
        *(DeclareLaunchArgument(name, default_value='',
                                description=f'{what}; empty: from <robot_id>_camera.yaml, '
                                            "else the organizers' mount")
          for name, what in (('camera_x', 'camera_link ahead of base_footprint [m]'),
                             ('camera_y', 'camera_link left of base_footprint [m]'),
                             ('camera_z', 'camera_link above the floor [m]'),
                             ('camera_pitch', 'camera pitched up [rad]'))),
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
