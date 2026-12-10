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
Check that one robot provides what the software stack expects from its drivers.

Run it on the robot, or on the edge node to also check the clocks, while the drivers
run (the stack may run too; the robot must stand still):

    pixi run bash -c 'source install/setup.bash && python tools/robot_preflight.py --robot robot_1'

Checks (docs/real_robot_checklist.md lists where each expectation comes from):

  topics   /<robot>/scan, odom, the camera image and camera_info with their types
  rates    scan, odom and image at least the minimum rate
  frames   scan in <robot>/lidar_link, image in the camera's frame, odom from
           <robot>/odom to <robot>/base_footprint
  tf       base_footprint -> lidar_link and -> camera_optical_frame exist; odom ->
           base_footprint is current
  lidar    the scan covers the full circle and most beams return a range
  self     no returns inside the collision monitor's stop zone (the robot standing in the
           open, they are the robot itself and would hold it for good: the scan angles go
           into scan_mask_deg of config/real_robot/<robot>_lidar.yaml); the nearest other
           return is named so an object put ahead or to the left checks the LiDAR direction
  camera   camera_info has intrinsics and matches the image size
  cmd_vel  a driver subscribes; at most one publisher, the safety_watchdog (ADR-0003)
  clock    message stamps are within --max-clock-offset of this machine's clock
           (skipped with --use-sim-time)

--camera realsense (the default on the real robot) expects the RealSense from
robot_drivers.launch.py: camera/color/image_raw and camera_info in
camera_color_optical_frame; --camera sim (default with --use-sim-time) the simulated
camera: camera/image and camera_info in <robot>/camera_optical_frame; --camera none
leaves the images out (on the edge node over Wi-Fi, where one colour stream is about
18 MB/s and would hold up everything else, the clock check included).

Exit status 1 when any check fails; warnings do not fail.
"""

import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time

import yaml

# The organizers' odometry runs at about 20 Hz, a little under it on some robots.
MIN_RATE_HZ = {'scan': 5.0, 'odom': 15.0, 'image': 10.0}
# The collision monitor's stop zone in nav2_sim.yaml: its largest polygon (turning or
# standing) and how many points in it make the monitor stop.
STOP_ZONE = ('collision_monitor', 'ros__parameters', 'StopZone')
# Image topic, camera_info topic (in the robot namespace) and image frame; {robot} is
# replaced by the robot ID.
CAMERAS = {
    'realsense': ('camera/color/image_raw', 'camera/color/camera_info',
                  'camera_color_optical_frame'),
    'sim': ('camera/image', 'camera/camera_info', '{robot}/camera_optical_frame'),
}


class Report:
    def __init__(self):
        self.rows = []

    def add(self, level, check, detail):
        self.rows.append({'level': level, 'check': check, 'detail': detail})

    def failed(self):
        return any(r['level'] == 'FAIL' for r in self.rows)

    def print(self):
        for row in self.rows:
            print(f'{row["level"]:5} {row["check"]:8} {row["detail"]}')


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def check_scan(report, robot, scans):
    if not scans:
        return
    scan = scans[-1]
    span = scan.angle_increment * (len(scan.ranges) - 1)
    if span < math.radians(350):
        report.add('FAIL', 'lidar', f'scan covers {math.degrees(span):.0f} deg, expected 360')
    valid = [r for r in scan.ranges if scan.range_min < r < scan.range_max]
    share = len(valid) / max(len(scan.ranges), 1)
    level = 'PASS' if share >= 0.5 else 'WARN'
    report.add(level, 'lidar', f'{len(scan.ranges)} beams, {share:.0%} return a range '
               f'({scan.range_min:.2f}-{scan.range_max:.1f} m)')
    expected = f'{robot}/lidar_link'
    report.add('PASS' if scan.header.frame_id == expected else 'FAIL', 'frames',
               f'scan frame {scan.header.frame_id!r} (expected {expected!r})')


def inside(point, polygon):
    """Return True if the (x, y) point lies inside the polygon (even-odd rule)."""
    x, y = point
    result = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            result = not result
    return result


def scan_points(scan, pose):
    """(beam, x, y) of every valid return in base_footprint; pose = LiDAR (x, y, yaw)."""
    tx, ty, yaw = pose
    points = []
    for i, r in enumerate(scan.ranges):
        if math.isfinite(r) and scan.range_min < r < scan.range_max:
            a = scan.angle_min + i * scan.angle_increment
            points.append((i, tx + r * math.cos(a + yaw), ty + r * math.sin(a + yaw)))
    return points


def stop_zone(document):
    """Return the stop zone's largest polygon and its min_points from nav2_sim.yaml."""
    zone = document
    for key in STOP_ZONE:
        zone = zone[key]
    return [tuple(p) for p in yaml.safe_load(zone['turning']['points'])], int(zone['min_points'])


def sectors(scan, beams, margin_deg=2.0):
    """
    Group beam indices into [start, end] sectors in degrees in the scan's own frame.

    Each sector runs counter-clockwise from start to end, as organizer_bridge reads
    scan_mask_deg, widened by margin_deg on both sides and wrapped into -180..180.
    """
    if not beams:
        return []
    count = len(scan.ranges)
    beams = sorted(beams)
    runs = [[beams[0], beams[0]]]
    for i in beams[1:]:
        if i - runs[-1][1] <= 2:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    if len(runs) > 1 and runs[0][0] + count - runs[-1][1] <= 2:  # one run across the seam
        runs[0][0] = runs.pop()[0]
    step = math.degrees(scan.angle_increment)

    def degrees(i, offset):
        return round((math.degrees(scan.angle_min) + i * step + offset + 180.0) % 360.0 - 180.0)

    # With decreasing angles a run's last beam is where it starts counter-clockwise.
    return [[degrees(a, -margin_deg), degrees(b, margin_deg)] if step > 0
            else [degrees(b, -margin_deg), degrees(a, margin_deg)] for a, b in runs]


def check_scan_footprint(report, robot, scan, pose, polygon, min_points):
    hits, others = [], []
    for i, x, y in scan_points(scan, pose):
        if inside((x, y), polygon):
            hits.append(i)
        else:
            others.append((math.hypot(x, y), math.degrees(math.atan2(y, x))))
    if hits:
        level = 'FAIL' if len(hits) >= min_points else 'WARN'
        report.add(level, 'self', f'{len(hits)} returns inside the stop zone, scan angles '
                   f'{sectors(scan, hits)} deg: with nothing near the robot these are the robot '
                   'itself and the collision monitor holds it; write them as scan_mask_deg in '
                   f'config/real_robot/{robot}_lidar.yaml')
    else:
        report.add('PASS', 'self', 'no returns inside the stop zone')
    if others:
        distance, bearing = min(others)
        report.add('INFO', 'self', f'nearest return {distance:.2f} m at {bearing:+.0f} deg '
                   '(base_footprint: 0 ahead, +90 left)')


def check_camera(report, expected, images, infos):
    if images:
        frame = images[-1].header.frame_id
        report.add('PASS' if frame == expected else 'FAIL', 'frames',
                   f'image frame {frame!r} (expected {expected!r})')
    if not infos:
        report.add('FAIL', 'camera', 'no camera_info')
        return
    info = infos[-1]
    if not any(info.k) or info.k[0] <= 0 or info.k[4] <= 0:
        report.add('FAIL', 'camera', 'camera_info has no intrinsics (K is zero)')
    elif images and (info.width, info.height) != (images[-1].width, images[-1].height):
        report.add('FAIL', 'camera', f'camera_info {info.width}x{info.height} but image '
                   f'{images[-1].width}x{images[-1].height}')
    else:
        report.add('PASS', 'camera', f'{info.width}x{info.height}, fx {info.k[0]:.1f}, '
                   f'fy {info.k[4]:.1f}')


def check_odom(report, robot, odoms):
    if not odoms:
        return
    odom = odoms[-1]
    expected = (f'{robot}/odom', f'{robot}/base_footprint')
    got = (odom.header.frame_id, odom.child_frame_id)
    report.add('PASS' if got == expected else 'FAIL', 'frames',
               f'odom {got[0]!r} -> {got[1]!r} (expected {expected[0]!r} -> {expected[1]!r})')
    speed = math.hypot(odom.twist.twist.linear.x, odom.twist.twist.linear.y)
    if speed > 0.02 or abs(odom.twist.twist.angular.z) > 0.05:
        report.add('WARN', 'odom', f'robot reports motion ({speed:.2f} m/s, '
                   f'{odom.twist.twist.angular.z:.2f} rad/s); checks assume it stands still')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', default='robot_1')
    parser.add_argument('--seconds', type=float, default=5.0, help='listening time [s]')
    parser.add_argument('--use-sim-time', action='store_true',
                        help='simulation: skip the clock check')
    parser.add_argument('--max-clock-offset', type=float, default=0.1,
                        help='largest accepted |local clock - message stamp| [s]')
    parser.add_argument('--camera', choices=sorted(CAMERAS) + ['none'], default=None,
                        help='camera driver (default: realsense, sim with --use-sim-time); '
                             'none: skip the images')
    parser.add_argument('--json', default=None, help='also write the report as JSON')
    options = parser.parse_args()
    camera = options.camera or ('sim' if options.use_sim_time else 'realsense')
    os.environ.setdefault('CYCLONEDDS_URI', '<CycloneDDS><Domain><Discovery>'
                          '<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>'
                          '</Discovery></Domain></CycloneDDS>')

    from ament_index_python.packages import get_package_share_directory
    from edgeai_exploration.ros_grid import yaw_of
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node('robot_preflight')
    robot = options.robot
    topics = {'scan': (f'/{robot}/scan', LaserScan), 'odom': (f'/{robot}/odom', Odometry)}
    if camera != 'none':
        image_topic, info_topic, image_frame = CAMERAS[camera]
        topics.update(image=(f'/{robot}/{image_topic}', Image),
                      camera_info=(f'/{robot}/{info_topic}', CameraInfo))
    received = {key: [] for key in topics}
    arrivals = {key: [] for key in topics}
    offsets = []

    def keep(key):
        def callback(message):
            received[key] = received[key][-1:] + [message]   # newest two are enough
            now = time.time()
            arrivals[key].append(now)
            if hasattr(message, 'header') and not options.use_sim_time:
                offsets.append(now - stamp_s(message.header))
        return callback

    for key, (topic, kind) in topics.items():
        node.create_subscription(kind, topic, keep(key), qos_profile_sensor_data)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    end = time.monotonic() + options.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    report = Report()
    published = dict(node.get_topic_names_and_types())
    for key, (topic, kind) in topics.items():
        expected = f'{kind.__module__.split(".")[0]}/msg/{kind.__name__}'
        types = published.get(topic)
        if not node.count_publishers(topic):     # our own subscription lists the topic too
            report.add('FAIL', 'topics', f'{topic} not published')
        elif expected not in types:
            report.add('FAIL', 'topics', f'{topic} has type {types}, expected {expected}')
        elif not received[key]:
            report.add('FAIL', 'topics', f'{topic} published but nothing received')
        if key in MIN_RATE_HZ and len(arrivals[key]) >= 2:
            rate = (len(arrivals[key]) - 1) / (arrivals[key][-1] - arrivals[key][0])
            report.add('PASS' if rate >= MIN_RATE_HZ[key] else 'FAIL', 'rates',
                       f'{topic} {rate:.1f} Hz (at least {MIN_RATE_HZ[key]:.0f})')
    check_scan(report, robot, received['scan'])
    if camera != 'none':
        check_camera(report, image_frame.format(robot=robot), received['image'],
                     received['camera_info'])
    check_odom(report, robot, received['odom'])

    base = f'{robot}/base_footprint'
    lidar_pose = None
    for child in (f'{robot}/lidar_link', f'{robot}/camera_optical_frame'):
        try:
            t = tf_buffer.lookup_transform(base, child, Time())
            p, q = t.transform.translation, t.transform.rotation
            detail = f'{base} -> {child} at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})'
            if child.endswith('lidar_link'):
                yaw = yaw_of(q)
                lidar_pose = (p.x, p.y, yaw)
                detail += f', yaw {math.degrees(yaw):+.0f} deg'
            report.add('PASS', 'tf', detail)
        except TransformException as error:
            report.add('FAIL', 'tf', f'{base} -> {child}: {error}')
    if lidar_pose and received['scan']:
        nav2 = Path(get_package_share_directory('edgeai_robot_navigation'), 'config',
                    'nav2_sim.yaml')
        polygon, min_points = stop_zone(yaml.safe_load(nav2.read_text()))
        check_scan_footprint(report, robot, received['scan'][-1], lidar_pose, polygon,
                             min_points)
    try:
        t = tf_buffer.lookup_transform(f'{robot}/odom', base, Time())
        age = node.get_clock().now().nanoseconds * 1e-9 - stamp_s(t.header)
        level = 'PASS' if options.use_sim_time or abs(age) < 0.5 else 'FAIL'
        report.add(level, 'tf', f'{robot}/odom -> {base} present'
                   + ('' if options.use_sim_time else f', {age:.2f} s old'))
    except TransformException as error:
        report.add('FAIL', 'tf', f'{robot}/odom -> {base}: {error}')

    cmd_vel = f'/{robot}/cmd_vel'
    publishers = [i.node_name for i in node.get_publishers_info_by_topic(cmd_vel)]
    subscribers = [i.node_name for i in node.get_subscriptions_info_by_topic(cmd_vel)]
    report.add('PASS' if subscribers else 'FAIL', 'cmd_vel',
               f'subscribers {subscribers or "none (no driver listens)"}')
    if len(publishers) > 1 or any(n != 'safety_watchdog' for n in publishers):
        report.add('FAIL', 'cmd_vel', f'publishers {publishers}: only the safety_watchdog '
                   'may publish (ADR-0003)')
    else:
        report.add('PASS', 'cmd_vel', f'publishers {publishers or "none (stack not running)"}')

    if not options.use_sim_time:
        if offsets:
            median = statistics.median(offsets)
            level = 'PASS' if abs(median) <= options.max_clock_offset else 'FAIL'
            limit_ms = options.max_clock_offset * 1000
            report.add(level, 'clock', f'local clock - message stamp: median {median * 1000:.0f} '
                       f'ms over {len(offsets)} messages (limit {limit_ms:.0f} ms; includes '
                       'transport delay)')
        else:
            report.add('WARN', 'clock', 'no stamped messages to compare')

    report.print()
    if options.json:
        with open(options.json, 'w', encoding='utf-8') as stream:
            json.dump({'robot': robot, 'failed': report.failed(), 'checks': report.rows},
                      stream, indent=1)
    node.destroy_node()
    rclpy.shutdown()
    return 1 if report.failed() else 0


if __name__ == '__main__':
    raise SystemExit(main())
