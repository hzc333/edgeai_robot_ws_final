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

"""Card 10c: the system launch starts the interpreter on the Stage 3 path by default."""

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / 'src/edgeai_system_manager/launch/task1.launch.py'
launch = pytest.importorskip('launch')
launch_ros = pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')


def interpreter_env(tmp_path, monkeypatch, value=None):
    if value is None:
        monkeypatch.delenv('EDGEAI_OUTPUT', raising=False)
    else:
        monkeypatch.setenv('EDGEAI_OUTPUT', value)
    spec = importlib.util.spec_from_file_location('task1_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = launch.LaunchContext()
    for action in module.generate_launch_description().entities:
        name = getattr(action, 'name', None)
        if name is not None and hasattr(action, 'default_value'):
            context.launch_configurations[name] = ''.join(
                s.perform(context) for s in action.default_value)
    context.launch_configurations.update(
        {'runs_root': str(tmp_path), 'run_id': 'run-20261022T120000Z-1a2b3c4d',
         'config_dir': str(ROOT / 'config'), 'scenario': 'midterm', 'rescue': 'frozen'})
    nodes = [a for a in module.setup(context) if isinstance(a, launch_ros.actions.Node)]
    found = {}
    for node in nodes:
        env = {''.join(s.perform(context) for s in k): ''.join(s.perform(context) for s in v)
               for k, v in (getattr(node, '_ExecuteProcess__additional_env', None) or [])}
        found[node.node_executable] = env
    return found


def test_the_interpreter_sends_rescue_updates_by_default(tmp_path, monkeypatch):
    found = interpreter_env(tmp_path, monkeypatch)
    assert found['mission_interpreter'] == {'EDGEAI_OUTPUT': 'rescue_update'}
    assert 'EDGEAI_OUTPUT' not in found['mission_validator']


def test_the_operator_may_keep_the_task2b_path(tmp_path, monkeypatch):
    found = interpreter_env(tmp_path, monkeypatch, 'mission_plan')
    assert found['mission_interpreter'] == {'EDGEAI_OUTPUT': 'mission_plan'}
