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

"""Tests for the base_driver calibration arithmetic."""

import math

from edgeai_robot_bringup.calibration import (
    fit_motor, load_parameters, save_parameters, straightness, ticks_per_rev, wheel_radius,
    wheel_separation)
from edgeai_robot_bringup.fake_motor_board import MotorModel
import pytest


def test_ticks_per_rev_from_hand_turns():
    assert ticks_per_rev(-30720, 10) == 3072
    with pytest.raises(ValueError):
        ticks_per_rev(0, 10)


def test_radius_and_separation_recover_the_geometry():
    radius, separation, ticks_rev = 0.0492, 0.305, 3072.0
    # 2 m straight: each wheel turns 2 / r rad.
    ticks = 2.0 / radius / (2 * math.pi) * ticks_rev
    assert wheel_radius(2.0, ticks, ticks * 1.01, ticks_rev) == pytest.approx(
        radius / 1.005, rel=1e-9)
    assert wheel_radius(2.0, ticks, ticks, ticks_rev) == pytest.approx(radius)
    # 3 turns in place: each wheel travels 3 * pi * separation, in opposite directions.
    wheel_ticks = 3 * math.pi * separation / radius / (2 * math.pi) * ticks_rev
    assert wheel_separation(3, -wheel_ticks, wheel_ticks, radius, ticks_rev) == pytest.approx(
        separation)


def test_straightness_flags_a_curved_push():
    assert straightness(1000, 1000) == 0.0
    assert straightness(-1000, 1100) == pytest.approx(0.0952, abs=1e-4)


def test_motor_fit_recovers_deadband_and_gain_of_the_model():
    motor = MotorModel(speed_per_duty=19.0, deadband=0.05)
    samples = [(d, motor.steady_speed(d)) for d in (0.02, 0.04, 0.08, 0.12, 0.2, 0.3)]
    static, feedforward = fit_motor(samples)
    assert static == pytest.approx(0.05)
    assert feedforward == pytest.approx(1 / 19.0)
    backwards = [(-d, -s) for d, s in samples]
    assert fit_motor(backwards) == pytest.approx((static, feedforward))
    with pytest.raises(ValueError):
        fit_motor([(0.02, 0.0), (0.04, 0.05), (0.08, 1.0)])


def test_parameter_file_is_merged_not_replaced(tmp_path):
    path = tmp_path / 'real_robot' / 'robot_1_base_driver.yaml'
    save_parameters(path, {'ticks_per_rev': 3072}, 'robot_1 = Grumpy')
    save_parameters(path, {'wheel_radius_m': 0.0491}, 'robot_1 = Grumpy')
    assert load_parameters(path) == {'ticks_per_rev': 3072.0, 'wheel_radius_m': 0.0491}
    assert path.read_text().startswith('# robot_1 = Grumpy\n/**:\n  ros__parameters:')
    assert load_parameters(tmp_path / 'missing.yaml') == {}
