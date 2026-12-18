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
Connect one real robot's shared organizer stack to this system's ROS graph.

The organizers start the robot hardware themselves (robot_startup/robot_start.sh):
odometry on /odom, the LiDAR on /lidar/scan, the RealSense on /realsense/..., and a
velocity adapter that turns /cmd_vel into motor duty cycles. Those topics are absolute and
the frames unprefixed, and each robot runs in its own ROS domain. Their configuration must
not be changed, and no second odometry or motor driver may run beside it.

This node joins that robot domain and this system's team domain (ROS_DOMAIN_ID of the
process, which must differ) in one process:

* robot domain -> team domain: /odom becomes <robot_id>/odom plus the
  <robot_id>/odom -> <robot_id>/base_footprint transform (their base_link is the
  wheel-axle midpoint, our base_footprint); /lidar/scan becomes <robot_id>/scan in
  <robot_id>/lidar_link; the RealSense colour image and camera_info become
  <robot_id>/camera/color/{image_raw,camera_info} in camera_color_optical_frame, as
  target_detector expects them (image_frame_id). The sensor mounts come from our URDF
  (robot_state_publisher); the organizers' static transforms are logged once to compare.
  scan_mask_deg ([start, end, ...] in degrees in the scan's own frame, each sector
  counter-clockwise from start to end) marks beams that hit the robot itself as NaN, an
  invalid reading every consumer skips (SLAM, AMCL, costmaps, the collision monitor).
* team domain -> robot domain: <robot_id>/cmd_vel, which only safety_watchdog publishes
  (ADR-0003), goes to /cmd_vel. When it stops for cmd_timeout_s (watchdog gone) a zero
  command is sent once, and again when this node exits.
"""

import math
import signal
import threading
import time

from edgeai_common.frames import validate_robot_id
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

# The detector maps this incoming frame name to <robot_id>/camera_optical_frame.
CAMERA_FRAME = 'camera_color_optical_frame'
# Seconds without an input before a warning names the missing topic.
INPUT_WARN_S = 5.0


def _yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


def _quaternion_from_yaw(yaw):
    half = 0.5 * yaw
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


def team_odometry(message, robot_id, origin=None):
    """Return the robot's odometry in its prefixed frames and the matching transform."""
    odom = Odometry()
    odom.header.stamp = message.header.stamp
    odom.header.frame_id = f'{robot_id}/odom'
    odom.child_frame_id = f'{robot_id}/base_footprint'
    odom.pose.covariance = message.pose.covariance
    odom.twist = message.twist
    position = message.pose.pose.position
    orientation = message.pose.pose.orientation
    if origin is None:
        odom.pose.pose.position.x = position.x
        odom.pose.pose.position.y = position.y
        odom.pose.pose.position.z = position.z
        odom.pose.pose.orientation = orientation
    else:
        x0, y0, yaw0 = origin
        dx, dy = position.x - x0, position.y - y0
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        odom.pose.pose.position.x = c0 * dx + s0 * dy
        odom.pose.pose.position.y = -s0 * dx + c0 * dy
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = _quaternion_from_yaw(
            _yaw_from_quaternion(orientation) - yaw0)
    transform = TransformStamped()
    transform.header = odom.header
    transform.child_frame_id = odom.child_frame_id
    transform.transform.translation.x = odom.pose.pose.position.x
    transform.transform.translation.y = odom.pose.pose.position.y
    transform.transform.translation.z = 0.0
    transform.transform.rotation = odom.pose.pose.orientation
    return odom, transform


def with_frame(message, frame_id):
    """Return the message with its header frame replaced (the data are not copied)."""
    message.header.frame_id = frame_id
    return message


def masked_beams(count, angle_min, angle_increment, sectors):
    """Return the beams inside any (start, end) sector, in degrees counter-clockwise."""
    return [i for i in range(count)
            if any((math.degrees(angle_min + i * angle_increment) - start) % 360.0
                   <= (end - start) % 360.0 for start, end in sectors)]


def is_zero(twist):
    return not any((twist.linear.x, twist.linear.y, twist.linear.z,
                    twist.angular.x, twist.angular.y, twist.angular.z))


class OrganizerBridge:
    """Two nodes, one per domain, joined by plain callbacks."""

    def __init__(self, team_context, robot_context_for):
        """robot_context_for(domain) returns the initialized context of the robot domain."""
        self.team = Node('organizer_bridge', context=team_context)
        p = self.team.declare_parameter
        self.robot_id = validate_robot_id(p('robot_id', 'robot_1').value)
        self.robot_domain = int(p('robot_domain', 0).value)
        self.cmd_timeout_s = float(p('cmd_timeout_s', 0.5).value)
        mask = p('scan_mask_deg', Parameter.Type.DOUBLE_ARRAY).value or []
        if len(mask) % 2:
            raise ValueError(f'scan_mask_deg needs start, end pairs, got {list(mask)}')
        self.scan_sectors = list(zip(mask[0::2], mask[1::2]))
        self.mask_key = None        # (beams, angle_min, angle_increment) of mask_beams
        self.mask_beams = []
        topics = {name: p(f'{name}_topic', default).value for name, default in (
            ('odom', '/odom'), ('scan', '/lidar/scan'),
            ('image', '/realsense/color/image_raw'),
            ('camera_info', '/realsense/color/camera_info'), ('cmd_vel', '/cmd_vel'))}
        if self.robot_domain == team_context.get_domain_id():
            raise ValueError(
                f'robot_domain {self.robot_domain} equals this process ROS_DOMAIN_ID: run the '
                'system in its own team domain, apart from the shared organizer graph')
        self.robot = Node(f'edgeai_bridge_{self.robot_id}',
                          context=robot_context_for(self.robot_domain))
        rid = self.robot_id
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.odom_pub = self.team.create_publisher(Odometry, f'/{rid}/odom', reliable)
        self.tf = TransformBroadcaster(self.team)
        self.scan_pub = self.team.create_publisher(LaserScan, f'/{rid}/scan', reliable)
        self.image_pub = self.team.create_publisher(
            Image, f'/{rid}/camera/color/image_raw', QoSProfile(depth=2))
        self.info_pub = self.team.create_publisher(
            CameraInfo, f'/{rid}/camera/color/camera_info', reliable)
        self.cmd_pub = self.robot.create_publisher(Twist, topics['cmd_vel'], reliable)
        self.received = set()       # inputs (odom, scan, image, camera_info) seen
        self.warned = False
        self.started = time.monotonic()
        self.last_cmd = None        # monotonic time of the latest team command
        self.sent_zero = True
        self.odom_origin = None
        sensor = qos_profile_sensor_data
        for name, kind, callback in (
                ('odom', Odometry, self._on_odom),
                ('scan', LaserScan, self._on_scan),
                ('image', Image, lambda m: self.image_pub.publish(with_frame(m, CAMERA_FRAME))),
                ('camera_info', CameraInfo, lambda m: self.info_pub.publish(
                    with_frame(m, CAMERA_FRAME)))):
            self.robot.create_subscription(
                kind, topics[name], lambda m, n=name, c=callback: self._input(n, c, m), sensor)
        self.topics = topics
        self.robot.create_subscription(
            TFMessage, '/tf_static', self._on_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.team.create_subscription(Twist, f'/{rid}/cmd_vel', self._on_cmd, reliable)
        self.team.create_timer(0.1, self._watch)
        self.static_logged = set()
        self.team.get_logger().info(
            f'{rid}: organizer stack in ROS domain {self.robot_domain} -> this graph '
            f'({", ".join(sorted(topics.values()))})')
        if self.scan_sectors:
            self.team.get_logger().info(f'{rid}: scan beams dropped in {self.scan_sectors} deg')

    def _input(self, name, callback, message):
        if name not in self.received:
            self.received.add(name)
            self.team.get_logger().info(f'{self.robot_id}: receiving {self.topics[name]}')
        callback(message)

    def _on_odom(self, message):
        if self.odom_origin is None:
            pos = message.pose.pose.position
            yaw = _yaw_from_quaternion(message.pose.pose.orientation)
            self.odom_origin = (pos.x, pos.y, yaw)
            self.team.get_logger().info(
                f'{self.robot_id}: zeroed organizer /odom from '
                f'({pos.x:.3f}, {pos.y:.3f}, {yaw:.3f})')
        odom, transform = team_odometry(message, self.robot_id, origin=self.odom_origin)
        self.odom_pub.publish(odom)
        self.tf.sendTransform(transform)

    def _on_scan(self, message):
        if self.scan_sectors:
            key = (len(message.ranges), message.angle_min, message.angle_increment)
            if key != self.mask_key:
                self.mask_key, self.mask_beams = key, masked_beams(*key, self.scan_sectors)
            for i in self.mask_beams:
                message.ranges[i] = math.nan
        self.scan_pub.publish(with_frame(message, f'{self.robot_id}/lidar_link'))

    def _on_static(self, message):
        for t in message.transforms:
            key = (t.header.frame_id, t.child_frame_id)
            if key in self.static_logged:
                continue
            self.static_logged.add(key)
            v, q = t.transform.translation, t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            self.team.get_logger().info(
                f'{self.robot_id}: organizer static TF {key[0]} -> {key[1]}: '
                f'({v.x:.3f}, {v.y:.3f}, {v.z:.3f}) m, yaw {yaw:.3f} rad')

    def _on_cmd(self, message):
        self.last_cmd = time.monotonic()
        self.sent_zero = is_zero(message)
        self.cmd_pub.publish(message)

    def _watch(self):
        now = time.monotonic()
        if (not self.sent_zero and self.last_cmd is not None
                and now - self.last_cmd > self.cmd_timeout_s):
            self.stop('no velocity command for {:.1f} s'.format(now - self.last_cmd))
        if now - self.started > INPUT_WARN_S and not self.warned:
            self.warned = True
            missing = [self.topics[n] for n in ('odom', 'scan', 'image')
                       if n not in self.received]
            if missing:
                self.team.get_logger().warning(
                    f'{self.robot_id}: nothing on {missing} in ROS domain '
                    f'{self.robot_domain}: robot_start.sh running? the right domain?')

    def leave_stopped(self):
        """On exit: zero commands until the velocity adapter has them (delivery confirmed)."""
        try:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
                time.sleep(0.05)
            if not self.cmd_pub.wait_for_all_acked(Duration(seconds=1.0)):
                self.team.get_logger().warning(f'{self.robot_id}: zero command not confirmed')
        except Exception as error:  # noqa: BLE001 - exiting anyway; say why it failed
            print(f'{self.robot_id}: could not send the final zero command: {error}')

    def stop(self, reason):
        """Send one zero velocity command to the organizer velocity adapter."""
        self.cmd_pub.publish(Twist())
        self.sent_zero = True
        self.team.get_logger().warning(f'{self.robot_id}: sent zero velocity: {reason}')


def main(args=None):
    # rclpy's signal handler would shut down both contexts on Ctrl+C, before the final zero
    # command could go out: Ctrl+C, SIGTERM and SIGHUP (the SSH session it was started from
    # dropped, which ends every process of that terminal) end the spin here instead. Started
    # under nohup, SIGHUP stays ignored so the bridge outlives the session as asked.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if signal.getsignal(signal.SIGHUP) is not signal.SIG_IGN:
        signal.signal(signal.SIGHUP, signal.default_int_handler)
    robot_context = rclpy.Context()

    def robot_context_for(domain):
        rclpy.init(args=[], context=robot_context, domain_id=domain,
                   signal_handler_options=SignalHandlerOptions.NO)
        return robot_context

    try:
        bridge = OrganizerBridge(rclpy.get_default_context(), robot_context_for)
    except ValueError as error:
        rclpy.try_shutdown()
        raise SystemExit(str(error))
    robot_executor = SingleThreadedExecutor(context=robot_context)
    robot_executor.add_node(bridge.robot)

    def spin_robot():
        try:
            robot_executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    thread = threading.Thread(target=spin_robot, daemon=True)
    thread.start()
    try:
        rclpy.spin(bridge.team)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.leave_stopped()
        robot_executor.shutdown()
        bridge.robot.destroy_node()
        bridge.team.destroy_node()
        rclpy.try_shutdown(context=robot_context)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
