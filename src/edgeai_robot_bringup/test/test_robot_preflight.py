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

from edgeai_robot_bringup.organizer_bridge import masked_beams
import yaml

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('robot_preflight',
                                              ROOT / 'tools' / 'robot_preflight.py')
preflight = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preflight)

# The modelled mount: 0.0125 m ahead of and 0.08 m left of base_footprint.
LIDAR = (0.0125, 0.08, 0.0)


def zone():
    """Return the stop zone's polygon and min_points, as preflight reads them."""
    return preflight.stop_zone(yaml.safe_load(
        (ROOT / 'src/edgeai_robot_navigation/config/nav2_sim.yaml').read_text()))


def scan(ranges, angle_min=-math.pi, step_deg=1.0):
    """One beam per degree (from -180 by default), walls at 2 m except the given beams."""
    beams = [2.0] * 360
    for index, distance in ranges.items():
        beams[index] = distance
    return SimpleNamespace(ranges=beams, angle_min=angle_min,
                           angle_increment=math.radians(step_deg), range_min=0.05,
                           range_max=12.0)


def rows(report, check):
    return [(r['level'], r['detail']) for r in report.rows if r['check'] == check]


def test_returns_on_the_robot_fail_and_name_the_sector_to_mask():
    # A post 0.10 m behind the LiDAR, across the seam of the scan at +-180 degrees.
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan(dict.fromkeys(
        (358, 359, 0, 1, 2), 0.10)), LIDAR, *zone())
    (level, detail), (_, nearest) = rows(report, 'self')
    assert level == 'FAIL' and '[[176, -176]]' in detail and 'robot_1_lidar.yaml' in detail
    assert report.failed()
    assert nearest.startswith('nearest return 1.9')


def test_a_clear_scan_passes_and_names_an_object_ahead():
    report = preflight.Report()
    # An object 0.5 m ahead of base_footprint, 0.494 m from the LiDAR at -9 degrees.
    preflight.check_scan_footprint(report, 'robot_1', scan({171: 0.494}), LIDAR, *zone())
    (level, _), (_, nearest) = rows(report, 'self')
    assert level == 'PASS' and not report.failed()
    assert nearest.startswith('nearest return 0.50 m at +0 deg')


def test_a_backwards_lidar_sees_the_object_ahead_only_with_its_yaw():
    # Mounted turned round: the same object is at +171 degrees in the scan.
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan({351: 0.494}),
                                   (0.0125, 0.08, math.pi), *zone())
    assert rows(report, 'self')[1][1].startswith('nearest return 0.50 m at +0 deg')
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan({351: 0.494}), LIDAR, *zone())
    bearing = float(rows(report, 'self')[1][1].split(' at ')[1].split(' deg')[0])
    assert abs(bearing) > 150                               # behind the robot


def test_masked_beams_are_not_returns():
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', scan(dict.fromkeys(
        (358, 359, 0, 1, 2), math.nan)), LIDAR, *zone())
    assert rows(report, 'self')[0][0] == 'PASS'


def test_the_organizer_odometry_rate_passes():
    assert preflight.MIN_RATE_HZ['odom'] <= 18.0


def masks(sample, sector_list):
    """Return the beams organizer_bridge would drop for these scan_mask_deg sectors."""
    return set(masked_beams(len(sample.ranges), sample.angle_min, sample.angle_increment,
                            [tuple(sector) for sector in sector_list]))


def test_sectors_stay_within_plus_minus_180_and_cover_the_hits():
    sample = scan({})
    for hits, expected in (([355, 356, 357, 358, 359], [[173, -179]]),
                           ([0, 1, 2, 3], [[178, -175]]),
                           ([358, 359, 0, 1, 2], [[176, -176]])):
        found = preflight.sectors(sample, hits)
        assert found == expected
        assert all(-180 <= a <= 180 for sector in found for a in sector)
        assert set(hits) <= masks(sample, found)


def test_sectors_follow_a_scan_with_decreasing_angles():
    # From +180 down: beams 10-12 are at 170..168 degrees.
    sample = scan({}, angle_min=math.pi, step_deg=-1.0)
    found = preflight.sectors(sample, [10, 11, 12])
    assert found == [[166, 172]]
    # The hits and at most the 2-degree margin each side (a beam right on an edge may fall
    # either way in floating point).
    assert {10, 11, 12} <= masks(sample, found) <= set(range(8, 15))


def test_the_stop_zone_and_its_minimum_come_from_the_nav2_parameters():
    polygon, min_points = zone()
    assert min_points == 4 and len(polygon) == 4
    three = scan(dict.fromkeys((0, 1, 2), 0.10))
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', three, LIDAR, polygon, min_points)
    assert rows(report, 'self')[0][0] == 'WARN'
    report = preflight.Report()
    preflight.check_scan_footprint(report, 'robot_1', three, LIDAR, polygon, 3)
    assert rows(report, 'self')[0][0] == 'FAIL'
