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

import copy
from pathlib import Path

from edgeai_common.config import (
    ConfigurationError,
    current_target_list,
    DEVELOPMENT_ARENA_ENV,
    MissingOfficialParameters,
    relocalization_poses,
    resolve_parameters,
    speed_limits,
)
import pytest
import yaml


def _repo_config_dir():
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'config' / 'competition_parameters.yaml'
        if candidate.is_file():
            return candidate.parent
    return None


def _write(tmp_path, document):
    (tmp_path / 'competition_parameters.yaml').write_text(yaml.safe_dump(document))
    return tmp_path


SYNTHETIC = {
    'run_modes': {'required_for_motion': ['motion.max_linear_speed_mps', 'aruco.id_mapping']},
    'official': {
        'motion': {'max_linear_speed_mps': None, 'max_angular_speed_radps': 0.5},
        'aruco': {'id_mapping': {}},
    },
    'development': {
        'motion': {'max_linear_speed_mps': 0.15, 'max_angular_speed_radps': 0.3,
                   'command_timeout_s': 0.5},
        'aruco': {'id_mapping': {1: {'target_id': 'T1', 'type': 'normal'}}},
    },
}


def test_official_value_wins_and_fallbacks_are_recorded(tmp_path):
    resolved = resolve_parameters('rehearsal', _write(tmp_path, SYNTHETIC))
    assert resolved.get('motion.max_angular_speed_radps') == 0.5
    assert resolved.get('motion.max_linear_speed_mps') == 0.15
    assert resolved.get('aruco.id_mapping') == {1: {'target_id': 'T1', 'type': 'normal'}}
    assert resolved.fallbacks == [
        'aruco.id_mapping', 'motion.command_timeout_s', 'motion.max_linear_speed_mps']
    assert resolved.missing_for_motion == []
    assert len(resolved.sha256) == 64


def test_competition_uses_only_official_values(tmp_path):
    with pytest.raises(MissingOfficialParameters) as info:
        resolve_parameters('competition', _write(tmp_path, SYNTHETIC))
    assert info.value.missing == ['motion.max_linear_speed_mps', 'aruco.id_mapping']


def test_speed_caps_only_lower_the_motion_limits(tmp_path):
    resolved = resolve_parameters('development', _write(tmp_path, SYNTHETIC))
    assert speed_limits(resolved) == (0.15, 0.5)      # the official angular limit wins
    assert speed_limits(resolved, '0.1', '') == (0.1, 0.5)
    assert speed_limits(resolved, '0.5', '0.2') == (0.15, 0.2)     # never raised
    for cap in ('0', '-0.1', 'fast'):
        with pytest.raises(ConfigurationError):
            speed_limits(resolved, cap)


def test_development_allows_missing_required_values(tmp_path):
    document = {
        'run_modes': {'required_for_motion': ['timing.task1_s']},
        'official': {'timing': {'task1_s': None}},
        'development': {},
    }
    resolved = resolve_parameters('development', _write(tmp_path, document))
    assert resolved.missing_for_motion == ['timing.task1_s']
    with pytest.raises(ConfigurationError):
        resolved.require('timing.task1_s')
    with pytest.raises(MissingOfficialParameters):
        resolve_parameters('rehearsal', tmp_path)


def test_arena_id_mapping_replaces_only_the_development_table(tmp_path, monkeypatch):
    table = tmp_path / 'id_mapping.yaml'
    table.write_text(yaml.safe_dump({1: {'target_id': 'T2', 'type': 'normal'},
                                     2: {'target_id': 'TC1', 'type': 'cooperative'}}))
    monkeypatch.setenv('EDGEAI_DEVELOPMENT_ID_MAPPING', str(table))
    config = _write(tmp_path, SYNTHETIC)
    resolved = resolve_parameters('development', config)
    assert resolved.get('aruco.id_mapping') == {1: {'target_id': 'T2', 'type': 'normal'},
                                                2: {'target_id': 'TC1', 'type': 'cooperative'}}
    assert resolved.get('motion.max_linear_speed_mps') == 0.15
    official = {1: {'target_id': 'T9', 'type': 'normal'}}
    document = dict(SYNTHETIC, official=dict(SYNTHETIC['official'],
                                             aruco={'id_mapping': official}))
    assert resolve_parameters('development', _write(tmp_path, document)).get(
        'aruco.id_mapping') == official


def test_arena_file_replaces_development_values_only(tmp_path, monkeypatch):
    arena = tmp_path / 'arena.yaml'
    arena.write_text(yaml.safe_dump({
        'aruco': {'dictionary': 'DICT_5X5_100', 'marker_size_m': 0.2,
                  'id_mapping': {7: {'target_id': 'T7', 'type': 'normal'}}},
        'motion': {'max_angular_speed_radps': 0.1}}))
    document = copy.deepcopy(SYNTHETIC)
    document['development']['aruco'].update(dictionary='DICT_4X4_50', marker_size_m=0.16)
    document['development']['motion']['max_linear_speed_mps'] = 0.15
    config = _write(tmp_path, document)
    monkeypatch.setenv(DEVELOPMENT_ARENA_ENV, str(arena))
    resolved = resolve_parameters('development', config)
    assert resolved.get('aruco.dictionary') == 'DICT_5X5_100'
    assert resolved.get('aruco.marker_size_m') == 0.2
    assert resolved.get('aruco.id_mapping') == {7: {'target_id': 'T7', 'type': 'normal'}}
    assert resolved.get('motion.max_linear_speed_mps') == 0.15      # not in the file
    assert resolved.get('motion.max_angular_speed_radps') == 0.5    # official still wins
    arena.write_text(yaml.safe_dump({'aruco': {'marker_size': 0.2}}))
    with pytest.raises(ConfigurationError):
        resolve_parameters('development', config)


def test_unknown_run_mode_is_rejected(tmp_path):
    with pytest.raises(ConfigurationError):
        resolve_parameters('race', _write(tmp_path, SYNTHETIC))


@pytest.mark.skipif(_repo_config_dir() is None, reason='repository config not available')
def test_repository_config_resolves_per_mode():
    config_dir = _repo_config_dir()
    development = resolve_parameters('development', config_dir)
    assert development.get('motion.max_linear_speed_mps') == 0.30   # raised for the midterm check
    assert development.get('localization.start_poses')['task1_start']['x'] == -1.5
    resolve_parameters('rehearsal', config_dir)
    # Official values are still TBD, so competition mode must refuse motion.
    with pytest.raises(MissingOfficialParameters):
        resolve_parameters('competition', config_dir)


def test_relocalization_poses_join_start_and_task2b_poses(tmp_path):
    pose = {'x': 0.5, 'y': 0.5, 'yaw': 0.0}
    document = {'official': {'localization': {'start_poses': {}, 'task2b_start_poses': {}}},
                'development': {'localization': {'start_poses': {'a': pose},
                                                 'task2b_start_poses': {'b': pose}}}}
    resolved = resolve_parameters('development', _write(tmp_path, document))
    assert set(relocalization_poses(resolved)) == {'a', 'b'}
    document['development']['localization']['task2b_start_poses'] = {'a': pose}
    resolved = resolve_parameters('development', _write(tmp_path, document))
    with pytest.raises(ConfigurationError, match='both'):
        relocalization_poses(resolved)


def test_current_target_list_prefers_the_recovery(tmp_path):
    task1 = tmp_path / 'task1' / 'targets.json'
    assert current_target_list(task1) == task1
    recovered = tmp_path / 'recovery' / 'targets.json'
    recovered.parent.mkdir()
    recovered.write_text('{}')
    assert current_target_list(task1) == recovered
