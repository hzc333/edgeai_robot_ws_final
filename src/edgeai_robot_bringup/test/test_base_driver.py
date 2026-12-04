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

"""Tests for the real robot's base driver against the fake motor board."""

import math
import threading
import time

from edgeai_robot_bringup.base_driver import (
    BaseDriver, body_twist, integrate, wheel_speeds, WheelController, WheelGains, WheelGeometry)
from edgeai_robot_bringup.fake_motor_board import FakeMotorBoard, MotorModel
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from robp_interfaces.msg import DutyCycles, Encoders
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

GEOMETRY = WheelGeometry(radius=0.05, separation=0.30, ticks_per_rev=3072)


# ---------------------------------------------------------------- pure logic

def test_wheel_speeds_and_body_twist_are_inverse():
    left, right = wheel_speeds(0.2, 0.5, GEOMETRY)
    assert (left, right) == pytest.approx(((0.2 - 0.075) / 0.05, (0.2 + 0.075) / 0.05))
    assert body_twist(left, right, GEOMETRY) == pytest.approx((0.2, 0.5))


def test_odometry_straight_turn_in_place_and_arc():
    one_metre = 1.0 / GEOMETRY.radius
    assert integrate((0, 0, 0), one_metre, one_metre, GEOMETRY) == pytest.approx((1, 0, 0))
    quarter = math.pi / 2 * GEOMETRY.separation / 2 / GEOMETRY.radius
    assert integrate((0, 0, 0), -quarter, quarter, GEOMETRY) == pytest.approx(
        (0, 0, math.pi / 2))
    # A quarter circle of radius 1 m in 100 steps ends near (1, 1) facing +y.
    pose, steps = (0.0, 0.0, 0.0), 100
    arc = math.pi / 2 / steps
    for _ in range(steps):
        pose = integrate(pose, arc * (1 - 0.15) / GEOMETRY.radius,
                         arc * (1 + 0.15) / GEOMETRY.radius, GEOMETRY)
    assert pose == pytest.approx((1.0, 1.0, math.pi / 2), abs=1e-4)


def test_ticks_convert_to_wheel_radians():
    assert GEOMETRY.ticks_to_rad(3072) == pytest.approx(2 * math.pi)
    with pytest.raises(ValueError):
        WheelGeometry(radius=0.05, separation=0.0, ticks_per_rev=3072)


def test_zero_target_gives_zero_duty_and_clears_the_integral():
    controller = WheelController(WheelGains())
    controller.update(4.0, 2.0, 0.05)
    assert controller.integral > 0
    assert controller.update(0.0, 2.0, 0.05) == 0.0 and controller.integral == 0.0


def test_without_a_speed_estimate_only_feedforward_and_static_duty():
    gains = WheelGains(feedforward=0.05, static=0.04, kp=1.0, ki=1.0)
    controller = WheelController(gains)
    assert controller.update(-4.0, None, 0.05) == pytest.approx(-0.24)
    assert controller.integral == 0.0


def test_saturated_output_does_not_wind_up():
    controller = WheelController(WheelGains(max_duty=0.5))
    for _ in range(100):
        assert controller.update(8.0, 0.0, 0.05) == 0.5       # stalled wheel, 5 s
    assert controller.integral == 0.0
    # Once the wheel turns, the output leaves saturation at once instead of unwinding.
    assert controller.update(8.0, 12.0, 0.05) < 0.4


def test_pi_removes_the_speed_error_of_a_weak_motor():
    controller = WheelController(WheelGains())
    motor = MotorModel(speed_per_duty=21.0 * 0.8, deadband=0.06)     # weaker than assumed
    duty, dt = 0.0, 0.05
    for _ in range(80):                                                # 4 s
        delta = motor.step(duty, dt)
        duty = controller.update(4.0, GEOMETRY.ticks_to_rad(delta) / dt, dt)
    assert motor.speed == pytest.approx(4.0, rel=0.03)


# ---------------------------------------------------------------- ROS nodes

class Harness:
    """base_driver and fake_motor_board in robot_1's namespace, plus a probe node."""

    def __init__(self, board=True, **params):
        overrides = [Parameter('robot_id', value='robot_1')]
        self.driver = BaseDriver(namespace='robot_1', parameter_overrides=[
            *overrides, Parameter('wheel_radius_m', value=0.04921),
            *(Parameter(k, value=v) for k, v in params.items())])
        self.board = FakeMotorBoard(namespace='robot_1', parameter_overrides=[
            *overrides, Parameter('right_gain', value=0.9)]) if board else None
        self.node = Node('base_driver_probe')
        self.cmd_pub = self.node.create_publisher(Twist, '/robot_1/cmd_vel', 10)
        self.encoder_pub = self.node.create_publisher(Encoders, '/robot_1/motor/encoders', 10)
        self.odom, self.duties, self.joints, self.tf = [], [], [], []
        self.node.create_subscription(Odometry, '/robot_1/odom', self.odom.append, 10)
        self.node.create_subscription(DutyCycles, '/robot_1/motor/duty_cycles',
                                      self.duties.append, 10)
        self.node.create_subscription(JointState, '/robot_1/joint_states', self.joints.append, 10)
        self.node.create_subscription(TFMessage, '/tf', self.tf.append, 10)
        self.command = None
        self.node.create_timer(0.05, self._feed)
        self.executor = MultiThreadedExecutor(num_threads=4)
        for node in (self.driver, self.board, self.node):
            if node is not None:
                self.executor.add_node(node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def _feed(self):
        if self.command is not None:
            msg = Twist()
            msg.linear.x, msg.angular.z = self.command
            self.cmd_pub.publish(msg)

    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.02)
        return False

    def close(self):
        self.executor.shutdown()
        for node in (self.driver, self.board, self.node):
            if node is not None:
                node.destroy_node()


@pytest.fixture
def harness_factory():
    rclpy.init()
    created = []

    def make(**params):
        created.append(Harness(**params))
        return created[-1]

    yield make
    for harness in created:
        harness.close()
    rclpy.shutdown()


def speed(odom):
    return odom.twist.twist.linear.x, odom.twist.twist.angular.z


def test_drives_at_the_commanded_twist_despite_unequal_motors(harness_factory):
    h = harness_factory()
    h.command = (0.2, 0.0)
    assert h.wait(lambda: h.odom and abs(speed(h.odom[-1])[0] - 0.2) < 0.01
                  and abs(speed(h.odom[-1])[1]) < 0.03, 6.0)
    # The weaker right motor gets the larger duty to keep the robot straight.
    assert h.duties[-1].duty_cycle_right > h.duties[-1].duty_cycle_left > 0
    odom = h.odom[-1]
    assert odom.header.frame_id == 'robot_1/odom'
    assert odom.child_frame_id == 'robot_1/base_footprint'
    assert odom.pose.pose.position.x > 0.1
    h.command = (0.0, 0.8)
    assert h.wait(lambda: abs(speed(h.odom[-1])[1] - 0.8) < 0.04, 6.0)
    names = {(t.header.frame_id, t.child_frame_id) for m in h.tf for t in m.transforms}
    assert ('robot_1/odom', 'robot_1/base_footprint') in names
    assert h.joints[-1].name[:2] == ['left_wheel_joint', 'right_wheel_joint']


def test_stops_when_cmd_vel_stops(harness_factory):
    h = harness_factory()
    h.command = (0.2, 0.0)
    assert h.wait(lambda: h.odom and speed(h.odom[-1])[0] > 0.15, 6.0)
    h.command = None                        # the watchdog process died
    assert h.wait(lambda: h.duties[-1].duty_cycle_left == 0.0
                  and h.duties[-1].duty_cycle_right == 0.0, 1.0)
    assert h.wait(lambda: abs(speed(h.odom[-1])[0]) < 0.01, 2.0)


def test_stops_when_encoders_go_silent_while_driving(harness_factory):
    h = harness_factory(board=False)
    h.command = (0.2, 0.0)
    for i in range(10):                     # encoders report motion, then nothing
        msg = Encoders(delta_encoder_left=100, delta_encoder_right=100,
                       encoder_left=100 * (i + 1), encoder_right=100 * (i + 1))
        msg.header.stamp = h.node.get_clock().now().to_msg()
        h.encoder_pub.publish(msg)
        time.sleep(0.05)
    assert h.wait(lambda: h.duties and h.duties[-1].duty_cycle_left > 0, 1.0)
    assert h.wait(lambda: h.duties[-1].duty_cycle_left == 0.0
                  and h.duties[-1].duty_cycle_right == 0.0, 1.0)


def test_starts_open_loop_from_standstill_and_gives_up_without_encoders(harness_factory):
    h = harness_factory(board=False)
    assert h.wait(lambda: h.odom, 1.0)      # odometry is published without encoders
    h.command = (0.2, 0.0)
    assert h.wait(lambda: h.duties and h.duties[-1].duty_cycle_left > 0, 1.0)
    assert h.wait(lambda: h.duties[-1].duty_cycle_left == 0.0, 1.0)
