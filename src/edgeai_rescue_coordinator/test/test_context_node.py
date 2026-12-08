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

"""The interpreter and validator follow an organizer target recovery after the freeze."""

import json
import os

from edgeai_rescue_coordinator.ros_support import ContextNode
import rclpy


def registry(path, revision):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({'run_id': 'run-1', 'revision': revision, 'targets': [],
                                'map': {'map_id': 'map-1', 'revision': 2}}))
    # A rewrite within the same clock tick must still be seen as a change.
    os.utime(path, ns=(revision * 10**9, revision * 10**9))


def test_registry_loads_after_freeze_and_switches_to_the_recovery(tmp_path):
    task1 = tmp_path / 'task1' / 'targets.json'
    rclpy.init(args=['--ros-args', '-p', f'frozen_targets:={task1}'])
    try:
        node = ContextNode('context_test')
        assert not node.context_ready()                     # before finalize_task1
        registry(task1, 1)
        assert node.context_ready() and node.run_context['target_revision'] == 1
        registry(tmp_path / 'recovery' / 'targets.json', 2)
        assert node.context_ready() and node.run_context['target_revision'] == 2
        registry(tmp_path / 'recovery' / 'targets.json', 3)  # a second recovery
        assert node.context_ready() and node.run_context['target_revision'] == 3
        node.destroy_node()
    finally:
        rclpy.shutdown()
