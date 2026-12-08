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

"""Synthetic images of markers from unknown dictionaries; run with unittest discovery."""

from pathlib import Path
import sys
import unittest

import cv2

PACKAGE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PACKAGE)]

from edgeai_target_perception.marker_probe import arena_snippet, MarkerProbe  # noqa: E402
import numpy as np  # noqa: E402


def scene(markers):
    """White 640x480 image with (dictionary name, ID, x, y) markers of 120 px."""
    image = np.full((480, 640), 255, np.uint8)
    for name, marker, x, y in markers:
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        image[y:y + 120, x:x + 120] = cv2.aruco.generateImageMarker(dictionary, marker, 120)
    return image


class MarkerProbeTests(unittest.TestCase):
    def test_names_the_smallest_dictionary_holding_every_id(self):
        probe = MarkerProbe()
        self.assertEqual(probe.add(scene([('DICT_5X5_100', 7, 60, 60),
                                          ('DICT_5X5_100', 63, 360, 60)])),
                         {'5X5': [7, 63]})
        [entry] = probe.report()
        self.assertEqual(entry['dictionary'], 'DICT_5X5_100')    # 63 is beyond 5X5_50
        self.assertEqual(entry['ids'], [7, 63])
        self.assertGreater(entry['side_px'][7], 100)

    def test_ids_accumulate_over_frames_and_families_stay_apart(self):
        probe = MarkerProbe()
        probe.add(scene([('DICT_4X4_50', 3, 60, 60)]))
        probe.add(scene([('DICT_4X4_50', 12, 60, 60), ('DICT_APRILTAG_36h11', 5, 360, 200)]))
        families = {entry['family']: entry for entry in probe.report()}
        self.assertEqual(families['4X4']['ids'], [3, 12])
        self.assertEqual(families['4X4']['dictionary'], 'DICT_4X4_50')
        self.assertEqual(families['APRILTAG_36h11']['ids'], [5])
        # ARUCO_MIP_36h12 decodes both kinds as IDs of its own: not counted.
        self.assertEqual(set(families), {'4X4', 'APRILTAG_36h11'})

    def test_no_marker_and_the_snippet(self):
        probe = MarkerProbe()
        self.assertEqual(probe.add(np.full((480, 640, 3), 255, np.uint8)), {})
        self.assertEqual(probe.report(), [])
        snippet = arena_snippet({'dictionary': 'DICT_4X4_50', 'ids': [1, 2]}, 0.16)
        self.assertIn('dictionary: "DICT_4X4_50"', snippet)
        self.assertIn('marker_size_m: 0.16', snippet)
        self.assertIn('    2: {target_id:', snippet)


if __name__ == '__main__':
    unittest.main()
