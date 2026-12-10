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

"""tools/robot_preflight.py: returns on the robot itself and the LiDAR direction."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('robot_preflight',
                                              ROOT / 'tools' / 'robot_preflight.py')
preflight = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preflight)

# The modelled mount: 0.0125 m ahead of and 0.08 m left of base_footprint.
LIDAR = (0.0125, 0.08, 0.0)


def stop_zone():
    document = yaml.safe_load(
        (ROOT / 'src/edgeai_robot_navigation/config/nav2_sim.yaml').read_text())
    for key in preflight.STOP_ZONE:
        document = document[key]
    return [tuple(p) for p in yaml.safe_load(document)]


def scan(ranges):
    """One beam per degree from -180, walls at 2 m except the given beams."""
    beams = [2.0] * 360
    for index, distance in ranges.items():
        beams[index] = distance
    return SimpleNamespace(ranges=beams, angle_min=-math.pi, angle_increment=math.radians(1),
                           range_min=0.05, range_max=12.0)


def rows(report, check):
    return [(r['level'], r['detail']) for r in report.rows if r['check'] == check]


def test_returns_on_the_robot_fail_and_name_the_sector_to_mask():
    # A post 0.10 m behind the LiDAR, across the seam of the scan at +-180 degrees.
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan(dict.fromkeys(
        (358, 359, 0, 1, 2), 0.10)), LIDAR, stop_zone())
    (level, detail), (_, nearest) = rows(report, 'self')
    assert level == 'FAIL' and '[[176, -176]]' in detail and 'robot_1_lidar.yaml' in detail
    assert report.failed()
    assert nearest.startswith('nearest return 1.9')


def test_a_clear_scan_passes_and_names_an_object_ahead():
    report = preflight.Report()
    # An object 0.5 m ahead of base_footprint, 0.494 m from the LiDAR at -9 degrees.
    preflight.check_scan_footprint(report, 'robot_1', scan({171: 0.494}), LIDAR, stop_zone())
    (level, _), (_, nearest) = rows(report, 'self')
    assert level == 'PASS' and not report.failed()
    assert nearest.startswith('nearest return 0.50 m at +0 deg')


def test_a_backwards_lidar_sees_the_object_ahead_only_with_its_yaw():
    # Mounted turned round: the same object is at +171 degrees in the scan.
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan({351: 0.494}),
                                   (0.0125, 0.08, math.pi), stop_zone())
    assert rows(report, 'self')[1][1].startswith('nearest return 0.50 m at +0 deg')
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan({351: 0.494}), LIDAR, stop_zone())
    bearing = float(rows(report, 'self')[1][1].split(' at ')[1].split(' deg')[0])
    assert abs(bearing) > 150                               # behind the robot


def test_masked_beams_are_not_returns():
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan(dict.fromkeys(
        (358, 359, 0, 1, 2), math.nan)), LIDAR, stop_zone())
    assert rows(report, 'self')[0][0] == 'PASS'


def test_the_organizer_odometry_rate_passes():
    assert preflight.MIN_RATE_HZ['odom'] <= 18.0
