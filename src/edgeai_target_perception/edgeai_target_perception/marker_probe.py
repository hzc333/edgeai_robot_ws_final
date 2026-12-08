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
Name the dictionary and IDs of unknown markers in camera images (tools/marker_probe.py).

The detector reads one dictionary only (aruco.dictionary), so markers of another one are
never seen. Each family is searched with its largest dictionary; the smallest
dictionary of the family that holds every ID seen is the one to configure (the smaller
ones of a family are prefixes of the larger, so either reads the marker). Some families
also decode other families' markers (ARUCO_MIP_36h12 reads 4X4, 6X6 and AprilTag 36h11
markers as IDs of its own): a marker found by several families counts for the first of
FAMILIES only, which lists the common ones first.
"""

import cv2

# Families of OpenCV's predefined dictionaries, each smallest first; the families in
# order of precedence when several decode the same marker.
FAMILIES = {
    '4X4': ('DICT_4X4_50', 'DICT_4X4_100', 'DICT_4X4_250', 'DICT_4X4_1000'),
    '5X5': ('DICT_5X5_50', 'DICT_5X5_100', 'DICT_5X5_250', 'DICT_5X5_1000'),
    '6X6': ('DICT_6X6_50', 'DICT_6X6_100', 'DICT_6X6_250', 'DICT_6X6_1000'),
    '7X7': ('DICT_7X7_50', 'DICT_7X7_100', 'DICT_7X7_250', 'DICT_7X7_1000'),
    'APRILTAG_36h11': ('DICT_APRILTAG_36h11',),
    'ARUCO_ORIGINAL': ('DICT_ARUCO_ORIGINAL',),
    'APRILTAG_25h9': ('DICT_APRILTAG_25h9',),
    'APRILTAG_36h10': ('DICT_APRILTAG_36h10',),
    'APRILTAG_16h5': ('DICT_APRILTAG_16h5',),
    'ARUCO_MIP_36h12': ('DICT_ARUCO_MIP_36h12',),
}


def _size(name):
    return len(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)).bytesList)


class MarkerProbe:
    """Search every dictionary family; accumulate the IDs seen per family."""

    def __init__(self):
        self.detectors = {}
        for family, names in FAMILIES.items():
            dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, names[-1]))
            self.detectors[family] = cv2.aruco.ArucoDetector(
                dictionary, cv2.aruco.DetectorParameters())
        self.seen = {}          # family -> {marker ID: largest side seen [px]}

    def add(self, image):
        """Detect in one grey or BGR image; return {family: sorted IDs} found in it."""
        grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found = {}
        claimed = []            # (centre, side) of the markers already counted
        for family, detector in self.detectors.items():
            corners, ids, _ = detector.detectMarkers(grey)
            if ids is None:
                continue
            for marker, points in zip(ids.flatten().tolist(), corners):
                points = points.reshape(4, 2)
                side = max(float(cv2.norm(points[i] - points[(i + 1) % 4])) for i in range(4))
                centre = points.mean(axis=0)
                if any(float(cv2.norm(centre - other)) < max(side, size) / 2
                       for other, size in claimed):
                    continue    # read by a family before this one
                claimed.append((centre, side))
                known = self.seen.setdefault(family, {})
                known[marker] = max(side, known.get(marker, 0.0))
                found.setdefault(family, set()).add(marker)
        return {family: sorted(ids) for family, ids in found.items()}

    def report(self):
        """Return one entry per family seen: dictionary to configure, IDs and sizes."""
        entries = []
        for family, markers in self.seen.items():
            dictionary = next((name for name in FAMILIES[family]
                               if _size(name) > max(markers)), FAMILIES[family][-1])
            entries.append({'family': family, 'dictionary': dictionary,
                            'ids': sorted(markers),
                            'side_px': {m: round(s, 1) for m, s in sorted(markers.items())}})
        # Most markers first: a stray false detection of another family comes last.
        return sorted(entries, key=lambda entry: -len(entry['ids']))


def arena_snippet(entry, marker_size_m=None):
    """Return the aruco section of an arena file for one report entry, to fill in."""
    lines = ['aruco:', f'  dictionary: "{entry["dictionary"]}"',
             f'  marker_size_m: {marker_size_m if marker_size_m else "<measure>"}',
             '  id_mapping:']
    lines += [f'    {m}: {{target_id: "<T?>", type: "<normal|cooperative>"}}'
              for m in entry['ids']]
    return '\n'.join(lines)
