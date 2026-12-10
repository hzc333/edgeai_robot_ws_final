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

"""Frozen publication and durable snapshot failure regression checks."""

import json
import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

from edgeai_common.config import load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_exploration.frontier import Grid
from edgeai_exploration.map_manager import (
    add_scan_hits, center_karto_cells, clear_discs, complete_max_edges, MapManager,
    merge_grids, SlamSource)
from edgeai_robot_interfaces.msg import CompetitionState
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def test_clear_discs_frees_only_cells_near_the_robots():
    # 10 x 10 cells of 0.1 m, all occupied; a parked robot at (0.55, 0.55).
    grid = Grid(10, 10, 0.1, 0.0, 0.0, 0.0, [100] * 100)
    cleared = clear_discs(grid, [(0.55, 0.55)], 0.15)
    free = {(i % 10, i // 10) for i, v in enumerate(cleared.data) if v == 0}
    assert (5, 5) in free and (4, 5) in free and (5, 6) in free
    assert (3, 5) not in free and (0, 0) not in free and (9, 9) not in free
    assert grid.data[55] == 100        # the input grid is unchanged


def test_center_karto_cells_moves_the_origin_back_half_a_cell():
    # Karto puts x = 0.24 in cell round(2.4) = 2, centred on 0.2: after the correction
    # cell 2 spans 0.15..0.25 as in ROS.
    grid = center_karto_cells(Grid(4, 3, 0.1, 0.0, 1.0, 0.0, (0,) * 12))
    assert (grid.origin_x, grid.origin_y) == (-0.05, 0.95)
    assert math.floor((0.24 - grid.origin_x) / grid.resolution) == round(0.24 / 0.1)
    # A grid turned by 90 degrees moves along its own axes.
    turned = center_karto_cells(Grid(4, 3, 0.1, 0.0, 0.0, math.pi / 2, (0,) * 12))
    assert turned.origin_x == pytest.approx(0.05) and turned.origin_y == pytest.approx(-0.05)


def _wall_hits(points, repeat=5):
    hits = {}
    for _ in range(repeat):
        add_scan_hits(hits, points, 0.01)
    return hits


def test_complete_max_edges_restores_a_dropped_far_column():
    # 4 x 3 free cells of 0.1 m; the east wall at x = 0.41 fell one cell past the grid.
    grid = Grid(4, 3, 0.1, 0.0, 0.0, 0.0, (0,) * 12)
    done = complete_max_edges(grid, _wall_hits([(0.41, y) for y in (0.05, 0.15, 0.25)]),
                              0.01, 3)
    assert (done.width, done.height) == (5, 3)
    assert [done.data[j * 5 + 4] for j in range(3)] == [100, 100, 100]
    assert all(done.data[j * 5 + i] == 0 for j in range(3) for i in range(4))
    assert grid.width == 4               # the input grid is unchanged


def test_complete_max_edges_restores_a_dropped_top_row():
    grid = Grid(3, 2, 0.1, 1.0, 2.0, 0.0, (0,) * 6)
    # North wall hits only over the first two columns; the third new cell stays unknown.
    done = complete_max_edges(grid, _wall_hits([(1.05, 2.21), (1.15, 2.21)]), 0.01, 3)
    assert (done.width, done.height) == (3, 3)
    assert done.data[6:] == (100, 100, -1)


def test_complete_max_edges_leaves_a_complete_map_alone():
    grid = Grid(4, 3, 0.1, 0.0, 0.0, 0.0, (0,) * 12)
    # Hits inside the grid, too few hits past it, and hits two cells past it.
    hits = _wall_hits([(0.35, 0.15), (0.25, 0.05)])
    add_scan_hits(hits, [(0.45, 0.15)], 0.01)
    hits.update(_wall_hits([(0.55, 0.15)]))
    assert complete_max_edges(grid, hits, 0.01, 3) is grid


def test_complete_max_edges_ignores_hits_spilling_past_a_drawn_wall():
    # SLAM drew the east wall in its last column; most hits are there, a few spill past.
    data = tuple(100 if i == 3 else 0 for j in range(3) for i in range(4))
    grid = Grid(4, 3, 0.1, 0.0, 0.0, 0.0, data)
    hits = _wall_hits([(0.38, y) for y in (0.05, 0.15, 0.25)])
    hits.update(_wall_hits([(0.405, 0.15)], repeat=3))
    assert complete_max_edges(grid, hits, 0.01, 3) is grid


def test_frozen_map_is_latched_once_while_metadata_stays_live():
    node = SimpleNamespace(
        grid=Grid(2, 2, 0.1, 0.0, 0.0, 0.0, [0] * 4),
        frozen=True, frozen_published=False, meta_pub=Mock(), map_pub=Mock(),
        metadata=lambda: {}, get_clock=Mock())
    from builtin_interfaces.msg import Time
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    MapManager.publish(node)
    MapManager.publish(node)
    assert node.map_pub.publish.call_count == 1
    assert node.meta_pub.publish.call_count == 2


def test_failed_snapshot_does_not_acknowledge_freeze():
    node = SimpleNamespace(
        state=SimpleNamespace(phase=CompetitionState.PHASE_HANDOVER), grid=object(),
        frozen=False, revision=1, stop_slam=Mock(),
        persist=Mock(side_effect=OSError('disk full')), publish=Mock(), metadata=lambda: {},
        robot_xy={})
    response = MapManager.freeze(node, Trigger.Request(), Trigger.Response())
    assert not response.success
    assert not node.frozen and node.revision == 1
    node.publish.assert_not_called()
    node.persist.side_effect = None
    response = MapManager.freeze(node, Trigger.Request(), Trigger.Response())
    assert response.success and node.revision == 2


def test_reference_map_replaces_the_frozen_map_as_a_new_revision(tmp_path):
    (tmp_path / 'system').mkdir()
    replacement = {'width': 3, 'height': 1, 'resolution': 0.05, 'origin_x': 0.0,
                   'origin_y': 0.0, 'origin_yaw': 0.0, 'data': [0, 100, -1]}
    node = SimpleNamespace(
        state=SimpleNamespace(phase=CompetitionState.PHASE_TASK1), directory=tmp_path,
        grid=Grid(2, 2, 0.1, 0.0, 0.0, 0.0, [0] * 4), frozen=False, frozen_published=True,
        revision=2, persist=Mock(), publish=Mock(), metadata=lambda: {'revision': node.revision})
    assert not MapManager.replace(node, Trigger.Request(), Trigger.Response()).success
    node.state.phase = CompetitionState.PHASE_HANDOVER
    assert not MapManager.replace(node, Trigger.Request(), Trigger.Response()).success
    node.frozen = True
    assert not MapManager.replace(node, Trigger.Request(), Trigger.Response()).success  # no file
    (tmp_path / 'system/map_replacement.json').write_text(json.dumps(replacement))
    node.persist.side_effect = OSError('disk full')
    assert not MapManager.replace(node, Trigger.Request(), Trigger.Response()).success
    assert node.revision == 2 and node.grid.width == 2
    node.persist.side_effect = None
    response = MapManager.replace(node, Trigger.Request(), Trigger.Response())
    assert response.success, response.message
    assert node.revision == 3 and list(node.grid.data) == [0, 100, -1]
    assert not node.frozen_published        # the new map goes out on /map once more
    node.publish.assert_called_once()


def test_reloaded_frozen_map_reaches_late_subscriber(tmp_path):
    system = tmp_path / 'system'
    system.mkdir()
    (system / 'identity.json').write_text('{}')
    snapshot = {'run_id': tmp_path.name, 'map_id': 'map-12345678', 'revision': 2,
                'frozen': True, 'grid': {
                    'width': 2, 'height': 2, 'resolution': 0.1,
                    'origin_x': -1.0, 'origin_y': 2.0, 'origin_yaw': 0.0,
                    'data': [0, 100, -1, 0]}}
    (system / 'map_snapshot.json').write_text(json.dumps(snapshot))
    rclpy.init()
    manager = MapManager(parameter_overrides=[
        Parameter('run_directory', value=str(tmp_path)), Parameter('start_slam', value=False)])
    consumer = Node('late_map_consumer')
    received = []
    consumer.create_subscription(OccupancyGrid, '/map', received.append,
                                 qos_from_contract(load_runtime_contract(), 'snapshot'))
    executor = SingleThreadedExecutor()
    executor.add_node(manager)
    executor.add_node(consumer)
    try:
        deadline = time.monotonic() + 5
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert received
        assert list(received[0].data) == snapshot['grid']['data']
        assert received[0].info.origin.position.x == -1.0
        assert manager.frozen and manager.revision == 2 and not manager.slam_running()
    finally:
        executor.shutdown()
        consumer.destroy_node()
        manager.destroy_node()
        rclpy.shutdown()


def _run_directory(tmp_path):
    run = tmp_path / 'run-20261120T120000Z-12345678'
    (run / 'system').mkdir(parents=True)
    (run / 'system/identity.json').write_text('{}')
    return run


def test_remote_slam_is_started_while_mapping_and_stopped_by_the_freeze(tmp_path):
    run = _run_directory(tmp_path)
    rclpy.init()
    manager = MapManager(parameter_overrides=[
        Parameter('run_directory', value=str(run)),
        Parameter('slam_runner', value='/robot_1/slam_runner')])
    runner = Node('slam_runner', namespace='/robot_1')
    calls = []
    status = runner.create_publisher(
        String, '~/status', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def service(name, running):
        def handle(request, response):
            calls.append(name)
            status.publish(String(data=json.dumps({'running': running})))
            response.success = True
            return response
        runner.create_service(Trigger, '~/' + name, handle)
    service('start', True)
    service('stop', False)
    harness = Node('competition_harness')
    state_pub = harness.create_publisher(
        CompetitionState, '/competition/state',
        qos_from_contract(load_runtime_contract(), 'control_state'))
    executor = MultiThreadedExecutor(num_threads=4)
    for node in (manager, runner, harness):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def wait_for(predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline:
            time.sleep(0.05)
        return predicate()

    try:
        def publish(phase):
            state_pub.publish(CompetitionState(run_id=run.name, phase=phase))
        publish(CompetitionState.PHASE_TASK1)
        assert wait_for(lambda: manager.slam_running() or publish(1))
        assert calls.count('start') == 1
        manager.grid = Grid(2, 2, 0.1, 0.0, 0.0, 0.0, [0] * 4)
        publish(CompetitionState.PHASE_HANDOVER)
        assert wait_for(lambda: manager.state.phase == CompetitionState.PHASE_HANDOVER)
        response = manager.freeze(Trigger.Request(), Trigger.Response())
        assert response.success, response.message
        assert calls[-1] == 'stop' and not manager.slam_running()
        publish(CompetitionState.PHASE_TASK1)    # frozen: never restarted
        time.sleep(0.3)
        assert calls.count('start') == 1
    finally:
        executor.shutdown()
        thread.join(timeout=5)
        for node in (harness, runner, manager):
            node.destroy_node()
        rclpy.shutdown()


def test_freeze_fails_when_the_remote_slam_cannot_be_stopped(tmp_path):
    node = SimpleNamespace(
        state=SimpleNamespace(phase=CompetitionState.PHASE_HANDOVER), grid=object(),
        frozen=False, revision=1, persist=Mock(), publish=Mock(), metadata=lambda: {},
        robot_xy={}, runner='/robot_1/slam_runner', extra_slams=[],
        stop_client=SimpleNamespace(wait_for_service=lambda timeout_sec: False))
    node.stop_slam = lambda: MapManager.stop_slam(node)
    response = MapManager.freeze(node, Trigger.Request(), Trigger.Response())
    assert not response.success and 'unavailable' in response.message
    assert not node.frozen and node.revision == 1


def test_remote_slam_status_survives_a_short_link_loss():
    node = SimpleNamespace(runner='/robot_1/slam_runner', extra_slams=[],
                           contract={'timeouts_s': {'link_loss_grace_s': 10.0}})
    node.remote_status = (True, time.monotonic() - 8.0)
    assert MapManager.slam_running(node)
    node.remote_status = (True, time.monotonic() - 14.0)
    assert not MapManager.slam_running(node)


def test_merge_keeps_robot_1_and_fills_its_unknown_cells_from_robot_2():
    base = Grid(3, 2, 0.1, 0.0, 0.0, 0.0, (0, 100, -1,
                                           -1, 0, -1))
    # Two cells to the right: overlaps base columns 2, adds two columns past it.
    extra = Grid(3, 2, 0.1, 0.2, 0.0, 0.0, (100, 0, 0,
                                            0, -1, 100))
    merged = merge_grids(base, extra)
    assert (merged.width, merged.height) == (5, 2)
    assert (merged.origin_x, merged.origin_y) == pytest.approx((0.0, 0.0))
    assert list(merged.data) == [0, 100, 100, 0, 0,
                                 -1, 0, 0, -1, 100]


def test_merge_grows_towards_a_map_below_and_left_of_robot_1s():
    base = Grid(2, 1, 0.1, 0.0, 0.0, 0.0, (0, 0))
    extra = Grid(1, 1, 0.1, -0.1, -0.1, 0.0, (100,))
    merged = merge_grids(base, extra)
    assert (merged.width, merged.height) == (3, 2)
    assert (merged.origin_x, merged.origin_y) == pytest.approx((-0.1, -0.1))
    assert list(merged.data) == [100, -1, -1,
                                 -1, 0, 0]


def test_merge_refuses_maps_of_another_resolution():
    with pytest.raises(ValueError):
        merge_grids(Grid(1, 1, 0.1, 0.0, 0.0, 0.0, (0,)),
                    Grid(1, 1, 0.05, 0.0, 0.0, 0.0, (0,)))


def test_the_merged_map_is_published_until_the_freeze():
    published = []
    node = SimpleNamespace(
        frozen=False, grid=None, primary_grid=Grid(1, 1, 0.1, 0.0, 0.0, 0.0, (0,)),
        extra_slams=[SimpleNamespace(robot_id='robot_2',
                                     grid=Grid(1, 1, 0.1, 0.1, 0.0, 0.0, (100,)))],
        robot_xy={}, robot_start_xy={}, get_logger=Mock,
        get_parameter=lambda name: SimpleNamespace(value=0.05))
    node.publish = lambda: published.append(node.grid)
    MapManager.merge(node)
    assert [list(g.data) for g in published] == [[0, 100]]
    node.frozen = True
    MapManager.merge(node)
    assert len(published) == 1


def test_slam_runs_only_while_every_explorer_maps_and_all_are_stopped():
    extra = SimpleNamespace(running=lambda: False, stop=Mock())
    node = SimpleNamespace(runner='', slam=SimpleNamespace(running=lambda: True, stop=Mock()),
                           extra_slams=[extra])
    assert not MapManager.slam_running(node)
    extra.running = lambda: True
    assert MapManager.slam_running(node)
    MapManager.stop_slam(node)
    extra.stop.assert_called_once()
    node.slam.stop.assert_called_once()


def test_a_remote_explorer_slam_status_survives_a_short_link_loss():
    source = SimpleNamespace(process=None,
                             manager=SimpleNamespace(
                                 contract={'timeouts_s': {'link_loss_grace_s': 10.0}}))
    source.status = (True, time.monotonic() - 8.0)
    assert SlamSource.running(source)
    source.status = (True, time.monotonic() - 14.0)
    assert not SlamSource.running(source)


def test_both_explorers_are_cleared_from_the_live_map_where_they_started_and_stand():
    # robot_2's LiDAR post where it started (0.25, 0.05) and stands (0.45, 0.05), and
    # robot_1's, seen by robot_2 at robot_1's start (0.05, 0.05), unknown in its own map.
    published = []
    node = SimpleNamespace(
        frozen=False, grid=None,
        primary_grid=Grid(7, 1, 0.1, 0.0, 0.0, 0.0, (-1, 0, 100, 0, 100, 100, 0)),
        extra_slams=[SimpleNamespace(robot_id='robot_2',
                                     grid=Grid(1, 1, 0.1, 0.0, 0.0, 0.0, (100,)))],
        robot_xy={'robot_1': (0.65, 0.05), 'robot_2': (0.45, 0.05)},
        robot_start_xy={'robot_1': (0.05, 0.05), 'robot_2': (0.25, 0.05)},
        get_logger=Mock, get_parameter=lambda name: SimpleNamespace(value=0.05))
    node.publish = lambda: published.append(node.grid)
    MapManager.merge(node)
    assert list(published[-1].data) == [0, 0, 0, 0, 0, 100, 0]


def test_a_robot_state_sets_its_position_and_its_first_localized_one():
    node = SimpleNamespace(robot_xy={}, robot_start_xy={})

    def state(x, localized):
        return SimpleNamespace(localized=localized, pose=SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0.0))))
    MapManager.on_robot_state(node, 'robot_2', state(9.0, False))
    MapManager.on_robot_state(node, 'robot_2', state(1.2, True))
    MapManager.on_robot_state(node, 'robot_2', state(2.0, True))
    assert node.robot_xy == {'robot_2': (2.0, 0.0)}
    assert node.robot_start_xy == {'robot_2': (1.2, 0.0)}


def test_shutdown_interrupts_every_local_slam_before_waiting_for_any():
    calls = []

    def process(name):
        return SimpleNamespace(interrupt=lambda: calls.append(('interrupt', name)),
                               stop=lambda: calls.append(('stop', name)))
    node = SimpleNamespace(runner='', slam=process('robot_1'), lease=Mock(),
                           extra_slams=[SimpleNamespace(process=process('robot_2'))])
    try:
        MapManager.destroy_node(node)
    except (AttributeError, TypeError):
        pass                    # Node.destroy_node of the mock; the SLAM part ran first
    assert calls[:4] == [('interrupt', 'robot_1'), ('interrupt', 'robot_2'),
                         ('stop', 'robot_1'), ('stop', 'robot_2')]
