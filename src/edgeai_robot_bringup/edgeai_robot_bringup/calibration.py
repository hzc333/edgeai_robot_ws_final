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
Calibration arithmetic for base_driver, used by tools/base_calibration.py.

Each step turns a measurement into base_driver parameters:

* ticks_per_rev: encoder ticks counted while a lifted wheel is turned a known
  number of times by hand;
* wheel_radius_m: ticks of both wheels while the robot moves a measured straight
  distance;
* wheel_separation_m: ticks while the robot turns a known number of times in place;
* feedforward_duty_per_radps and static_duty: steady wheel speeds at a series of
  duty cycles with the wheels lifted, fitted as speed = (duty - static) / feedforward.

The results are written to the robot's parameter file, which real_robot.launch.py
hands to base_driver.
"""

import math
from pathlib import Path

import yaml

# Wheel speed below which a wheel counts as standing still in the duty sweep [rad/s].
MOVING_RADPS = 0.2


def ticks_per_rev(ticks, turns):
    if turns <= 0:
        raise ValueError('turns must be positive')
    if ticks == 0:
        raise ValueError('no encoder ticks: wrong wheel, or the encoders are not running')
    return abs(ticks) / turns


def wheel_radius(distance_m, left_ticks, right_ticks, ticks_rev):
    """Radius from a straight move: distance over the mean wheel angle."""
    angle = (abs(left_ticks) + abs(right_ticks)) / 2.0 * 2.0 * math.pi / ticks_rev
    if distance_m <= 0 or angle == 0:
        raise ValueError('need a positive distance and encoder ticks')
    return distance_m / angle


def wheel_separation(turns, left_ticks, right_ticks, radius, ticks_rev):
    """Separation from turning in place: each wheel travels pi * separation per turn."""
    angle = (abs(left_ticks) + abs(right_ticks)) * 2.0 * math.pi / ticks_rev
    if turns <= 0 or angle == 0:
        raise ValueError('need a positive number of turns and encoder ticks')
    return radius * angle / (2.0 * math.pi * turns)


def straightness(left_ticks, right_ticks):
    """Relative difference of the two wheels' ticks; large means the move was not straight."""
    mean = (abs(left_ticks) + abs(right_ticks)) / 2.0
    return abs(abs(left_ticks) - abs(right_ticks)) / mean if mean else 0.0


def fit_motor(samples):
    """
    Fit (duty, speed rad/s) samples of one wheel; return (static_duty, duty per rad/s).

    Samples at standstill are left out; the moving ones are fitted by least squares
    as a straight line speed = (duty - static) / feedforward.
    """
    moving = [(d, s) for d, s in samples if abs(s) >= MOVING_RADPS and d * s > 0]
    if len(moving) < 2:
        raise ValueError('fewer than two duty cycles moved the wheel')
    duties = [abs(d) for d, _ in moving]
    speeds = [abs(s) for _, s in moving]
    mean_d, mean_s = sum(duties) / len(duties), sum(speeds) / len(speeds)
    spread = sum((d - mean_d) ** 2 for d in duties)
    if spread == 0:
        raise ValueError('need moving samples at different duty cycles')
    slope = sum((d - mean_d) * (s - mean_s) for d, s in zip(duties, speeds)) / spread
    if slope <= 0:
        raise ValueError('wheel speed does not grow with the duty cycle')
    static = max(0.0, mean_d - mean_s / slope)
    return static, 1.0 / slope


def load_parameters(path):
    """Return the ros__parameters of a base_driver parameter file, or {} without one."""
    path = Path(path)
    if not path.is_file():
        return {}
    document = yaml.safe_load(path.read_text()) or {}
    return dict(document.get('/**', {}).get('ros__parameters', {}))


def save_parameters(path, values, note):
    """Merge values into the parameter file, which applies to any node that loads it."""
    path = Path(path)
    parameters = load_parameters(path)
    parameters.update({k: float(v) for k, v in values.items()})
    path.parent.mkdir(parents=True, exist_ok=True)
    text = yaml.safe_dump({'/**': {'ros__parameters': dict(sorted(parameters.items()))}},
                          sort_keys=False)
    path.write_text(f'# {note}\n' + text)
    return parameters
