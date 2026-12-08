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
Name the dictionary and IDs of the markers a robot's camera sees, for an arena file.

Point the camera at the arena's markers (one or several at a time, 0.5-2 m away) while
the RealSense runs, then:

    pixi run bash -c 'source install/setup.bash && python tools/marker_probe.py --robot robot_1'

or read saved images instead of the camera: --images a.png b.png. It prints, per
dictionary family seen, the dictionary to configure, the IDs and an aruco section for
config/arenas/*.yaml (marker_size_m: measure the black square without the white margin).
"""

import argparse
import sys
import time


def main():
    """Read images from the camera or files and print what the markers are."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--robot', help='read /<robot>/camera/color/image_raw')
    source.add_argument('--images', nargs='+', help='image files instead of the camera')
    parser.add_argument('--topic', help="image topic (default: the robot's RealSense colour)")
    parser.add_argument('--seconds', type=float, default=10.0,
                        help='how long to read the camera (default 10)')
    parser.add_argument('--marker-size', type=float,
                        help='measured black square side [m], written into the snippet')
    options = parser.parse_args()

    import cv2
    from edgeai_target_perception.marker_probe import arena_snippet, MarkerProbe
    probe = MarkerProbe()
    if options.images:
        for path in options.images:
            image = cv2.imread(path)
            if image is None:
                sys.exit(f'cannot read {path}')
            print(f'{path}: {probe.add(image) or "no marker"}')
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge
        topic = options.topic or f'/{options.robot}/camera/color/image_raw'
        rclpy.init()
        node = rclpy.create_node('marker_probe')
        bridge = CvBridge()
        frames = []

        def on_image(message):
            frames.append(1)
            found = probe.add(bridge.imgmsg_to_cv2(message, 'bgr8'))
            if found:
                print(f'frame {len(frames)}: {found}')

        node.create_subscription(Image, topic, on_image, qos_profile_sensor_data)
        end = time.monotonic() + options.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
        if not frames:
            sys.exit(f'no image on {topic} in {options.seconds:.0f} s')
        print(f'{len(frames)} frames from {topic}')

    report = probe.report()
    if not report:
        sys.exit('no marker of any dictionary seen')
    for entry in report:
        print(f'\n{entry["family"]}: IDs {entry["ids"]}, largest side in pixels '
              f'{entry["side_px"]}')
        print(arena_snippet(entry, options.marker_size))
    if len(report) > 1:
        print('\nSeveral families: the first has the most markers; the others may be '
              'false detections.')


if __name__ == '__main__':
    main()
