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
Stand-in for the organizers' robp_phidgets motors and encoders, for tests without the robot.

Same interface as robp_phidgets (robp_interfaces/DutyCycles in on
motor/duty_cycles, robp_interfaces/Encoders out on motor/encoders, both sides
counting forward), so base_driver can be run and tested on a laptop. Each wheel
is a first-order motor with a deadband: its steady speed is
speed_per_duty * (|duty| - deadband) in the duty's direction, reached with
time constant time_constant_s. right_gain scales the right motor to model two
unequal motors. Like robp_phidgets, the motors stop when no duty cycle arrived
for failsafe_timeout_s.
"""

from dataclasses import dataclass, field
import math

from edgeai_common.frames import validate_robot_id
import rclpy
from rclpy.node import Node
from robp_interfaces.msg import DutyCycles, Encoders


@dataclass
class MotorModel:
    """One wheel: duty in [-1, 1] -> speed (rad/s) -> encoder ticks."""

    speed_per_duty: float = 21.0
    deadband: float = 0.03
    time_constant: float = 0.1
    ticks_per_rev: float = 3072.0
    speed: float = 0.0
    position: float = 0.0           # wheel angle, rad
    ticks: int = field(default=0)

    def steady_speed(self, duty):
        magnitude = max(0.0, abs(duty) - self.deadband) * self.speed_per_duty
        return math.copysign(magnitude, duty)

    def step(self, duty, dt):
        """Advance by dt seconds at the given duty; return the new encoder ticks."""
        target = self.steady_speed(max(-1.0, min(1.0, duty)))
        self.speed += (target - self.speed) * (1.0 - math.exp(-dt / self.time_constant))
        self.position += self.speed * dt
        ticks = int(self.position * self.ticks_per_rev / (2.0 * math.pi))
        delta, self.ticks = ticks - self.ticks, ticks
        return delta


class FakeMotorBoard(Node):
    """Two MotorModels behind the robp_phidgets topics."""

    def __init__(self, **kwargs):
        super().__init__('fake_motor_board', **kwargs)
        p = self.declare_parameter
        validate_robot_id(p('robot_id', 'robot_1').value)
        common = {'speed_per_duty': float(p('speed_per_duty_radps', 21.0).value),
                  'deadband': float(p('deadband_duty', 0.03).value),
                  'time_constant': float(p('time_constant_s', 0.1).value),
                  'ticks_per_rev': float(p('ticks_per_rev', 3072.0).value)}
        self.left = MotorModel(**common)
        self.right = MotorModel(**common)
        self.right.speed_per_duty *= float(p('right_gain', 1.0).value)
        self.failsafe = float(p('failsafe_timeout_s', 0.5).value)
        self.period = 1.0 / float(p('encoders_rate_hz', 20.0).value)
        self.duty = (0.0, 0.0)
        self.duty_time = None
        self.pub = self.create_publisher(Encoders, 'motor/encoders', 1)
        self.create_subscription(DutyCycles, 'motor/duty_cycles', self._on_duty, 1)
        self.create_timer(self.period, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_duty(self, msg):
        if abs(msg.duty_cycle_left) <= 1.0 and abs(msg.duty_cycle_right) <= 1.0:
            self.duty = (msg.duty_cycle_left, msg.duty_cycle_right)
        else:
            self.duty = (0.0, 0.0)      # robp_phidgets stops on out-of-range duty cycles
        self.duty_time = self._now()

    def _tick(self):
        if self.duty_time is None or self._now() - self.duty_time > self.failsafe:
            self.duty = (0.0, 0.0)
        msg = Encoders()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.delta_encoder_left = self.left.step(self.duty[0], self.period)
        msg.delta_encoder_right = self.right.step(self.duty[1], self.period)
        msg.encoder_left, msg.encoder_right = self.left.ticks, self.right.ticks
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeMotorBoard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
