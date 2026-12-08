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

"""The organizer bridge between a robot's own ROS domain and the team domain."""

import os
import threading
import time

from edgeai_robot_bringup.organizer_bridge import OrganizerBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

# Separate from the colcon test domain (42) and from each other.
TEAM_DOMAIN, ROBOT_DOMAIN = 93, 94


def wait_for(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


@pytest.fixture
def domains():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    team, robot = rclpy.Context(), rclpy.Context()
    rclpy.init(context=team, domain_id=TEAM_DOMAIN,
               args=['--ros-args', '-p', 'robot_id:=robot_2',
                     '-p', f'robot_domain:={ROBOT_DOMAIN}', '-p', 'cmd_timeout_s:=0.3'])
    rclpy.init(context=robot, domain_id=ROBOT_DOMAIN)
    bridge = OrganizerBridge(team, lambda domain: robot)
    organizer = Node('organizer_stack', context=robot)      # stands in for robot_start.sh
    system = Node('team_side', context=team)                # stands in for our nodes
    executors = []
    for context, nodes in ((team, (bridge.team, system)), (robot, (bridge.robot, organizer))):
        executor = MultiThreadedExecutor(context=context)
        for node in nodes:
            executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        executors.append(executor)
    yield bridge, organizer, system
    for executor in executors:
        executor.shutdown()
    rclpy.try_shutdown(context=team)
    rclpy.try_shutdown(context=robot)


def test_sensors_come_across_in_prefixed_frames(domains):
    _, organizer, system = domains
    odoms, scans, images, tfs = [], [], [], []
    system.create_subscription(Odometry, '/robot_2/odom', odoms.append, 10)
    system.create_subscription(LaserScan, '/robot_2/scan', scans.append, qos_profile_sensor_data)
    system.create_subscription(Image, '/robot_2/camera/color/image_raw', images.append,
                               qos_profile_sensor_data)
    system.create_subscription(TFMessage, '/tf', tfs.append, 10)
    odom_pub = organizer.create_publisher(Odometry, '/odom', 10)
    scan_pub = organizer.create_publisher(LaserScan, '/lidar/scan', qos_profile_sensor_data)
    image_pub = organizer.create_publisher(Image, '/realsense/color/image_raw',
                                           QoSProfile(depth=2))
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
    odom.pose.pose.position.x, odom.pose.pose.orientation.w = 1.25, 1.0

    def publish():
        odom_pub.publish(odom)
        scan_pub.publish(LaserScan(header=Header(frame_id='lidar_link')))
        image_pub.publish(Image(height=1, width=1, encoding='rgb8', step=3, data=[0, 0, 0]))
        return odoms and scans and images and tfs

    assert wait_for(publish, 10.0)
    assert (odoms[-1].header.frame_id, odoms[-1].child_frame_id) == \
        ('robot_2/odom', 'robot_2/base_footprint')
    assert odoms[-1].pose.pose.position.x == 1.25
    assert scans[-1].header.frame_id == 'robot_2/lidar_link'
    assert images[-1].header.frame_id == 'camera_color_optical_frame'
    transform = tfs[-1].transforms[0]
    assert (transform.header.frame_id, transform.child_frame_id) == \
        ('robot_2/odom', 'robot_2/base_footprint')


def test_watchdog_commands_reach_the_velocity_adapter_and_stop_when_they_end(domains):
    _, organizer, system = domains
    commands = []
    organizer.create_subscription(Twist, '/cmd_vel', commands.append, 10)
    cmd_pub = system.create_publisher(Twist, '/robot_2/cmd_vel', 10)
    move = Twist()
    move.linear.x = 0.1

    def publish():
        cmd_pub.publish(move)
        return any(c.linear.x == 0.1 for c in commands)

    assert wait_for(publish, 10.0)
    # The watchdog stops publishing (its process died): one zero command follows.
    assert wait_for(lambda: commands[-1].linear.x == 0.0, 2.0)
    count = len(commands)
    time.sleep(0.5)
    assert len(commands) == count                           # sent once, then silent


def test_same_domain_is_refused():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=ROBOT_DOMAIN,
               args=['--ros-args', '-p', f'robot_domain:={ROBOT_DOMAIN}'])
    try:
        with pytest.raises(ValueError, match='team domain'):
            OrganizerBridge(context, lambda domain: context)
    finally:
        rclpy.try_shutdown(context=context)


def test_parameters_default_to_the_organizer_topics():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=TEAM_DOMAIN,
               args=['--ros-args', '-p', f'robot_domain:={ROBOT_DOMAIN}'])
    robot = rclpy.Context()
    rclpy.init(context=robot, domain_id=ROBOT_DOMAIN)
    try:
        bridge = OrganizerBridge(context, lambda domain: robot)
        assert bridge.topics == {'odom': '/odom', 'scan': '/lidar/scan',
                                 'image': '/realsense/color/image_raw',
                                 'camera_info': '/realsense/color/camera_info',
                                 'cmd_vel': '/cmd_vel'}
        assert bridge.team.get_parameter('robot_id').value == 'robot_1'
    finally:
        rclpy.try_shutdown(context=context)
        rclpy.try_shutdown(context=robot)
