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
Differential-drive base of the real robot: cmd_vel -> motor duty cycles, encoders -> odometry.

The organizers' robp_phidgets node takes left/right duty cycles in [-1, 1]
(robp_interfaces/DutyCycles, positive drives forward on both sides) and publishes
encoder ticks (robp_interfaces/Encoders, both sides counting up when driving
forward). It has no velocity loop and no odometry; this node adds both:

* Velocity: the safety_watchdog's cmd_vel (ADR-0003) becomes target wheel speeds;
  each wheel gets feed-forward plus PI on the speed measured from the encoder
  deltas, with a static duty that overcomes the motor deadband and an integrator
  that stops growing while the output saturates. The loop runs on each encoder
  message. A zero command or a cmd_vel older than cmd_timeout_s (watchdog process
  gone) gives zero duty and clears the integrators. Encoders silent for
  encoder_timeout_s while driving stop the robot; from a standstill it may start
  open loop for that long, in case the encoders only report changes. If this node
  dies, robp_phidgets stops the motors by itself after its failsafe timeout
  (500 ms in its launch file).
* Odometry: encoder deltas integrated at the mid-point heading, published as
  nav_msgs/Odometry on odom and as the odom -> base_footprint transform (frames
  prefixed with the robot ID, ADR-0002). While the encoders are silent (standing
  still between events) the last pose is republished at odom_rate_hz so the
  transform stays fresh.

The wheel constants are starting values: ticks_per_rev 3072 (48 x 64, from last
year's reference implementation; the rulebook's encoder note gives 3200), wheel
radius 0.04921 m and wheel separation 0.30 m. Calibrate them on the robot
(docs/real_robot_checklist.md, section 2), and the gains with the wheels lifted.
"""

from dataclasses import dataclass
import math

from edgeai_common.frames import validate_robot_id
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from robp_interfaces.msg import DutyCycles, Encoders
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

# Non-driven URDF joints: published at zero so robot_state_publisher has every link.
CASTER_JOINTS = ('left_caster_swivel_joint', 'left_caster_wheel_joint',
                 'right_caster_swivel_joint', 'right_caster_wheel_joint')


@dataclass(frozen=True)
class WheelGeometry:
    """Differential-drive constants; radians are wheel (output shaft) radians."""

    radius: float
    separation: float
    ticks_per_rev: float

    def __post_init__(self):
        if min(self.radius, self.separation, self.ticks_per_rev) <= 0:
            raise ValueError('wheel radius, separation and ticks_per_rev must be positive')

    def ticks_to_rad(self, ticks):
        return ticks * 2.0 * math.pi / self.ticks_per_rev


def wheel_speeds(linear, angular, geometry):
    """Target (left, right) wheel speeds in rad/s for a body twist."""
    half = angular * geometry.separation / 2.0
    return (linear - half) / geometry.radius, (linear + half) / geometry.radius


def body_twist(left, right, geometry):
    """Body (linear m/s, angular rad/s) for wheel speeds in rad/s."""
    linear = geometry.radius * (left + right) / 2.0
    angular = geometry.radius * (right - left) / geometry.separation
    return linear, angular


def integrate(pose, d_left, d_right, geometry):
    """Advance (x, y, yaw) by wheel rotations in radians, at the mid-point heading."""
    x, y, yaw = pose
    distance = geometry.radius * (d_left + d_right) / 2.0
    turn = geometry.radius * (d_right - d_left) / geometry.separation
    heading = yaw + turn / 2.0
    yaw = math.atan2(math.sin(yaw + turn), math.cos(yaw + turn))
    return x + distance * math.cos(heading), y + distance * math.sin(heading), yaw


@dataclass
class WheelGains:
    """Duty = feedforward * target + static * sign(target) + kp * error + ki * integral."""

    feedforward: float = 0.048      # duty per rad/s: 1.0 duty ~ 21 rad/s (200 rpm no-load)
    static: float = 0.04            # duty that just starts the wheel turning (deadband)
    kp: float = 0.02
    ki: float = 0.15
    max_duty: float = 0.8


class WheelController:
    """Speed loop of one wheel; update() returns the duty cycle for the next period."""

    def __init__(self, gains):
        self.gains = gains
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, target, measured, dt):
        """Duty for target rad/s; measured None (no speed estimate) skips the PI part."""
        g = self.gains
        if target == 0.0:
            self.reset()
            return 0.0
        base = g.feedforward * target + math.copysign(g.static, target)
        if measured is None or dt <= 0.0:
            return max(-g.max_duty, min(g.max_duty, base))
        error = target - measured
        integral = self.integral + error * dt
        duty = base + g.kp * error + g.ki * integral
        clamped = max(-g.max_duty, min(g.max_duty, duty))
        # Anti-windup: keep the new integral only if it does not push further into saturation.
        if clamped == duty or (duty > clamped) != (error > 0.0):
            self.integral = integral
        return clamped


class BaseDriver(Node):
    """cmd_vel + encoders in, duty cycles + odometry out, in the robot's namespace."""

    def __init__(self, **kwargs):
        super().__init__('base_driver', **kwargs)
        p = self.declare_parameter
        self.robot_id = validate_robot_id(p('robot_id', 'robot_1').value)
        self.geometry = WheelGeometry(float(p('wheel_radius_m', 0.04921).value),
                                      float(p('wheel_separation_m', 0.30).value),
                                      float(p('ticks_per_rev', 3072.0).value))
        gains = WheelGains(float(p('feedforward_duty_per_radps', 0.048).value),
                           float(p('static_duty', 0.04).value),
                           float(p('kp', 0.02).value), float(p('ki', 0.15).value),
                           float(p('max_duty', 0.8).value))
        if not 0.0 < gains.max_duty <= 1.0:
            raise ValueError('max_duty must be in (0, 1]')
        self.left, self.right = WheelController(gains), WheelController(gains)
        self.cmd_timeout = float(p('cmd_timeout_s', 0.5).value)
        self.encoder_timeout = float(p('encoder_timeout_s', 0.3).value)
        self.publish_tf = bool(p('publish_tf', True).value)
        self.odom_period = 1.0 / float(p('odom_rate_hz', 30.0).value)

        self.odom_frame = f'{self.robot_id}/odom'
        self.base_frame = f'{self.robot_id}/base_footprint'
        self.pose = (0.0, 0.0, 0.0)
        self.speeds = (0.0, 0.0)            # measured wheel speeds, rad/s
        self.wheel_angles = None            # from the encoder totals, rad
        self.command = None                 # (linear, angular, receipt time in s)
        self.last_encoder = None            # (stamp in s, receipt time in s)
        self.silent_start = None            # open-loop start while the encoders are silent
        self.moved = False                  # the last encoder message saw the wheels turn
        self.last_published_ns = 0
        self.stopped_reason = None

        self.duty_pub = self.create_publisher(DutyCycles, 'motor/duty_cycles', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Encoders, 'motor/encoders', self._on_encoders, 10)
        self.create_timer(self.odom_period, self._tick)
        self.get_logger().info(
            f'{self.robot_id} base_driver: radius {self.geometry.radius} m, separation '
            f'{self.geometry.separation} m, {self.geometry.ticks_per_rev} ticks/rev, '
            f'max duty {gains.max_duty}')

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_cmd(self, msg):
        self.command = (msg.linear.x, msg.angular.z, self._now())

    def _targets(self, now):
        """Target wheel speeds; zero, with the reason, without a fresh cmd_vel."""
        if self.command is None or now - self.command[2] > self.cmd_timeout:
            return (0.0, 0.0), 'cmd_vel timeout'
        return wheel_speeds(self.command[0], self.command[1], self.geometry), None

    def _drive(self, targets, measured, dt, stamp, reason):
        duty = DutyCycles()
        duty.header.stamp = stamp
        duty.duty_cycle_left = self.left.update(targets[0], measured[0], dt)
        duty.duty_cycle_right = self.right.update(targets[1], measured[1], dt)
        self.duty_pub.publish(duty)
        if reason != self.stopped_reason:
            if reason:
                self.get_logger().warning(f'{self.robot_id} base_driver: zero duty ({reason})')
            else:
                self.get_logger().info(f'{self.robot_id} base_driver: following cmd_vel')
            self.stopped_reason = reason

    def _on_encoders(self, msg):
        now = self._now()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        d_left = self.geometry.ticks_to_rad(msg.delta_encoder_left)
        d_right = self.geometry.ticks_to_rad(msg.delta_encoder_right)
        dt = stamp - self.last_encoder[0] if self.last_encoder is not None else 0.0
        fresh = self.last_encoder is not None and 0.0 < dt <= self.encoder_timeout
        self.speeds = (d_left / dt, d_right / dt) if fresh else (0.0, 0.0)
        self.moved = bool(d_left or d_right)
        self.last_encoder = (stamp, now)
        self.silent_start = None
        self.pose = integrate(self.pose, d_left, d_right, self.geometry)
        self.wheel_angles = (self.geometry.ticks_to_rad(msg.encoder_left),
                             self.geometry.ticks_to_rad(msg.encoder_right))
        targets, reason = self._targets(now)
        self._drive(targets, self.speeds if fresh else (None, None), dt,
                    msg.header.stamp, reason)
        self._publish_odometry(msg.header.stamp)

    def _tick(self):
        """Run while the encoders are silent; the loop itself runs on encoder messages."""
        now = self._now()
        silence = now - self.last_encoder[1] if self.last_encoder is not None else math.inf
        if silence > self.encoder_timeout:
            targets, reason = self._targets(now)
            if targets != (0.0, 0.0):
                # Encoders that only report changes stay silent at a standstill, so a
                # robot that stood still may start open loop; if they are still silent
                # encoder_timeout_s later, they are not working: stop.
                if self.silent_start is None and not self.moved:
                    self.silent_start = now
                if self.silent_start is None or now - self.silent_start > self.encoder_timeout:
                    targets, reason = (0.0, 0.0), 'encoders silent'
            self.speeds = (0.0, 0.0)
            self._drive(targets, (None, None), 0.0, self.get_clock().now().to_msg(), reason)
        if silence > 2.0 * self.odom_period:
            # Standing still between encoder events: keep odometry and its transform fresh.
            self._publish_odometry(self.get_clock().now().to_msg())

    def _publish_odometry(self, stamp):
        stamp_ns = Time.from_msg(stamp).nanoseconds
        if stamp_ns <= self.last_published_ns:
            # Keep transform stamps increasing across encoder and timer publications.
            stamp_ns = self.last_published_ns + 1000
            stamp = Time(nanoseconds=stamp_ns).to_msg()
        self.last_published_ns = stamp_ns
        x, y, yaw = self.pose
        linear, angular = body_twist(*self.speeds, self.geometry)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = linear, angular
        for i, variance in zip((0, 7, 14, 21, 28, 35), (1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2)):
            odom.pose.covariance[i] = variance
            odom.twist.covariance[i] = variance
        self.odom_pub.publish(odom)
        if self.tf is not None:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(t)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ['left_wheel_joint', 'right_wheel_joint', *CASTER_JOINTS]
        angles = self.wheel_angles or (0.0, 0.0)
        joints.position = [*angles, *(0.0 for _ in CASTER_JOINTS)]
        self.joint_pub.publish(joints)


def main(args=None):
    rclpy.init(args=args)
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.duty_pub.publish(DutyCycles())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
