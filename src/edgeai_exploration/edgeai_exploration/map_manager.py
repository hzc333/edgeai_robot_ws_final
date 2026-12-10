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

"""Own the authoritative map stream and SLAM lifetime.

Internal metadata uses std_msgs/String JSON, not a replacement public interface.
SLAM's map topic is remapped; its TF is stopped before frozen metadata is emitted.
SLAM runs as a subprocess here, or with slam_runner:=/robot_1/slam_runner on the
mapping robot's computer (slam_runner.py, ADR-0004), started and stopped over services.
With two explorers (extra_slam_robots) robot_2 maps with its own SLAM, in the same map
frame from its start pose: its map fills in what robot_1's has not seen (merge_grids).
"""

from dataclasses import asdict, replace
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time
import uuid

from edgeai_common.config import find_config_dir, load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_robot_interfaces.msg import CompetitionState, RobotState
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .frontier import Grid
from .ros_grid import from_message, to_message, yaw_of
from .slam_runner import slam_map_topic, SlamProcess

# A remote SLAM runner reports every second; status older than this plus the contract's
# link_loss_grace_s counts as not running.
REMOTE_STATUS_STALE_S = 3.0
REMOTE_STOP_TIMEOUT_S = 16.0

# Lattice [m] on which the mapping robot's scan end points are counted (edge completion).
EDGE_LATTICE_M = 0.01


def clear_discs(grid, centers, radius):
    """Mark cells within radius of each (x, y) map point free (robots are not walls)."""
    data = list(grid.data)
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    reach = int(math.ceil(radius / grid.resolution))
    for x, y in centers:
        dx, dy = x - grid.origin_x, y - grid.origin_y
        cx = math.floor((c * dx + s * dy) / grid.resolution)
        cy = math.floor((-s * dx + c * dy) / grid.resolution)
        for j in range(cy - reach, cy + reach + 1):
            for i in range(cx - reach, cx + reach + 1):
                if (0 <= i < grid.width and 0 <= j < grid.height and math.hypot(
                        (i - cx) * grid.resolution, (j - cy) * grid.resolution) <= radius):
                    data[j * grid.width + i] = 0
    return replace(grid, data=tuple(data))


def center_karto_cells(grid):
    """
    Move the origin of a SLAM Toolbox grid back by half a cell along both grid axes.

    Karto rounds a point to the cell whose centre is origin + k * resolution, but SLAM
    Toolbox publishes that origin as the corner of cell 0 (the ROS convention), so its
    maps lie half a cell (2.5 cm at 0.05 m) towards +x/+y of the world. On the midterm
    maps this alone marked 2.8 % of the free cells next to walls as occupied.
    """
    half = grid.resolution / 2
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    return replace(grid, origin_x=grid.origin_x - half * (c - s),
                   origin_y=grid.origin_y - half * (s + c))


def add_scan_hits(hits, points, lattice):
    """Count scan end points (map x, y) per lattice cell of `lattice` metres."""
    for x, y in points:
        key = (math.floor(x / lattice), math.floor(y / lattice))
        hits[key] = hits.get(key, 0) + 1


def complete_max_edges(grid, hits, lattice, min_hits):
    """
    Add the column past +x and the row past +y that SLAM Toolbox can drop.

    Karto sizes its grid as round(extent / resolution) and rounds each point to the
    nearest cell, so the hits on the far (+x, +y) edge can round to the index one past
    the grid and are dropped: the east or north wall was missing from about half the
    midterm maps. Expects a grid whose origin is the corner of cell 0
    (center_karto_cells).
    A side is extended only when more hits fall just past it than in its last column
    (row): then the wall lies outside. Hits registered through the live TF also spill a
    cell past a wall SLAM did draw, and those leave the grid alone. In a new column/row,
    cells hit at least min_hits times become occupied, the rest unknown; the input grid
    is unchanged.
    """
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    cells = {}
    for (kx, ky), count in hits.items():
        dx = (kx + 0.5) * lattice - grid.origin_x
        dy = (ky + 0.5) * lattice - grid.origin_y
        cell = (math.floor((c * dx + s * dy) / grid.resolution),
                math.floor((-s * dx + c * dy) / grid.resolution))
        if 0 <= cell[0] <= grid.width and 0 <= cell[1] <= grid.height:
            cells[cell] = cells.get(cell, 0) + count

    def line(index, axis):
        return sum(n for cell, n in cells.items() if cell[axis] == index)

    extra_x = line(grid.width, 0) > line(grid.width - 1, 0)
    extra_y = line(grid.height, 1) > line(grid.height - 1, 1)
    walls = {(i, j) for (i, j), n in cells.items() if n >= min_hits and (
        (extra_x and i == grid.width) or (extra_y and j == grid.height))}
    if not walls:
        return grid
    extra_x = any(i == grid.width for i, _ in walls)
    extra_y = any(j == grid.height for _, j in walls)
    width, height = grid.width + extra_x, grid.height + extra_y
    data = [grid.data[j * grid.width + i] if i < grid.width and j < grid.height
            else 100 if (i, j) in walls else -1
            for j in range(height) for i in range(width)]
    return replace(grid, width=width, height=height, data=tuple(data))


def merge_grids(base, extra):
    """
    Return base with extra's knowledge where base is unknown, on base's cells.

    Two explorers map with their own SLAM, both in the map frame from their start poses:
    robot_1's map stays as it is and robot_2's fills in what robot_1 has not seen. The
    grids share resolution and orientation (SLAM Toolbox's are axis-aligned); the result
    covers both. Each output cell takes the extra cell under its centre.
    """
    if extra.resolution != base.resolution or extra.origin_yaw != base.origin_yaw:
        raise ValueError('merged maps need the same resolution and orientation')
    r = base.resolution
    c, s = math.cos(base.origin_yaw), math.sin(base.origin_yaw)
    ox, oy = extra.origin_x - base.origin_x, extra.origin_y - base.origin_y
    # Extra's origin in base cells; rounded so that 0.2 / 0.1 is 2, not 2.0000000000000004.
    dx, dy = round((c * ox + s * oy) / r, 6), round((-s * ox + c * oy) / r, 6)
    x0, y0 = min(0, math.floor(dx)), min(0, math.floor(dy))
    width = max(base.width, math.ceil(dx + extra.width)) - x0
    height = max(base.height, math.ceil(dy + extra.height)) - y0

    def cells(count, offset, size):
        """For each output column (row): the source column (row) under it, or None."""
        return [n if 0 <= n < size else None
                for n in (math.floor(k + offset) for k in range(count))]

    base_i, base_j = cells(width, x0, base.width), cells(height, y0, base.height)
    extra_i = cells(width, x0 + 0.5 - dx, extra.width)
    extra_j = cells(height, y0 + 0.5 - dy, extra.height)
    data = []
    for bj, ej in zip(base_j, extra_j):
        for bi, ei in zip(base_i, extra_i):
            value = -1 if bj is None or bi is None else base.data[bj * base.width + bi]
            if value == -1 and ej is not None and ei is not None:
                value = extra.data[ej * extra.width + ei]
            data.append(value)
    return Grid(width, height, r, base.origin_x + r * (c * x0 - s * y0),
                base.origin_y + r * (s * x0 + c * y0), base.origin_yaw, tuple(data))


class SlamSource:
    """
    Another mapping robot's SLAM (two explorers): a local process or its slam_runner.

    The primary (robot_1) SLAM stays in MapManager itself; this mirrors it for the others.
    """

    def __init__(self, manager, robot_id, odom_frame, remote):
        self.manager, self.robot_id = manager, robot_id
        self.grid = None
        self.status = None                  # (running, monotonic time received)
        self.pending = False
        self.process = None if remote else SlamProcess(
            manager.get_parameter('slam_params').value, odom_frame,
            manager.get_parameter('use_sim_time').value,
            manager.directory / f'system/slam_{robot_id}.log', robot_id)
        if remote:
            runner = f'/{robot_id}/slam_runner'
            group = ReentrantCallbackGroup()
            self.start_client = manager.create_client(Trigger, runner + '/start',
                                                      callback_group=group)
            self.stop_client = manager.create_client(Trigger, runner + '/stop',
                                                     callback_group=group)
            manager.create_subscription(
                String, runner + '/status', self.on_status,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=group)
        manager.create_subscription(OccupancyGrid, slam_map_topic(robot_id), self.on_map,
                                    qos_from_contract(manager.contract, 'snapshot'))

    def on_status(self, message):
        self.status = (json.loads(message.data).get('running', False), time.monotonic())

    def on_map(self, message):
        manager = self.manager
        if manager.frozen:
            return
        try:
            grid = from_message(message)
            if manager.get_parameter('center_slam_cells').value:
                grid = center_karto_cells(grid)
        except ValueError as error:
            manager.get_logger().error(f'{self.robot_id}: {error}')
            return
        self.grid = grid
        manager.merge()

    def running(self):
        if self.process is not None:
            return self.process.running()
        limit = (REMOTE_STATUS_STALE_S
                 + self.manager.contract['timeouts_s'].get('link_loss_grace_s', 0.0))
        return bool(self.status and self.status[0]
                    and time.monotonic() - self.status[1] <= limit)

    def start(self):
        logger = self.manager.get_logger()
        if self.process is not None:
            try:
                self.process.start()
            except (OSError, subprocess.SubprocessError) as error:
                logger.error(f'cannot start {self.robot_id} SLAM: {error}',
                             throttle_duration_sec=5)
        elif not self.pending and self.start_client.service_is_ready():
            self.pending = True
            self.start_client.call_async(Trigger.Request()).add_done_callback(self.started)

    def started(self, future):
        self.pending = False
        result = future.result()
        if result is None or not result.success:
            self.manager.get_logger().error(
                f'remote {self.robot_id} SLAM did not start: '
                + (result.message if result else 'no response'))

    def stop(self):
        """Stop this SLAM; raise OSError when a remote one cannot confirm."""
        if self.process is not None:
            self.process.stop()
            return
        if not self.stop_client.wait_for_service(timeout_sec=2.0):
            raise OSError(f'{self.robot_id} SLAM runner unavailable; it may still publish '
                          'map -> odom')
        done = threading.Event()
        future = self.stop_client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(REMOTE_STOP_TIMEOUT_S) or not future.result().success:
            raise OSError(f'remote {self.robot_id} SLAM did not confirm the stop')
        self.status = (False, time.monotonic())


class MapManager(Node):
    def __init__(self, **kwargs):
        super().__init__('map_manager', namespace='/edge', **kwargs)
        # odom_frame: SLAM's odometry frame. robot_1/arena_odom (robot stack odom_origin_pose_id)
        # makes the SLAM map the arena frame from the start.
        # clear_robot_ids: robots that stood still in the mapping robot's view (robot_2
        # parked in the start area); their bodies are cleared from the frozen map so the
        # Task 2 planners do not see them as walls.
        # edge_scan_topic: the mapping robot's scan; its end points put back the map edge
        # SLAM Toolbox can drop (complete_max_edges). Empty disables edge completion.
        # center_slam_cells: undo SLAM Toolbox's half-cell map offset (center_karto_cells).
        # extra_slam_robots: 'robot_2:robot_2/arena_odom' for a second explorer with its own
        # SLAM (robot:odom_frame pairs); with slam_runner set it runs on that robot too.
        for name, value in [('run_directory', ''), ('config_dir', ''), ('slam_params', ''),
                            ('start_slam', True), ('odom_frame', 'robot_1/odom'),
                            ('clear_robot_ids', ''), ('clear_robot_radius_m', 0.25),
                            ('edge_scan_topic', ''), ('edge_min_hits', 3),
                            ('center_slam_cells', False), ('slam_runner', ''),
                            ('extra_slam_robots', '')]:
            self.declare_parameter(name, value)
        self.directory = Path(self.get_parameter('run_directory').value).resolve()
        if not (self.directory / 'system/identity.json').is_file():
            raise ValueError('run_directory must contain system_manager identity')
        self.lease = (self.directory / 'system/map_owner.lock').open('a')
        fcntl.flock(self.lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.run_id = self.directory.name
        self.config = find_config_dir(self.get_parameter('config_dir').value)
        self.contract = load_runtime_contract(self.config)
        self.state = None
        self.grid = None
        self.primary_grid = None            # robot_1's corrected SLAM map, before merging
        self.map_received = None
        self.slam = SlamProcess(self.get_parameter('slam_params').value,
                                self.get_parameter('odom_frame').value,
                                self.get_parameter('use_sim_time').value,
                                self.directory / 'system/slam.log')
        self.runner = self.get_parameter('slam_runner').value.rstrip('/')
        self.remote_status = None           # (running, monotonic time received)
        self.start_pending = False
        self.frozen = False
        self.frozen_published = False
        self.revision = 0
        self.map_id = 'map-' + uuid.uuid4().hex[:8]
        self.snapshot_path = self.directory / 'system/map_snapshot.json'
        if self.snapshot_path.exists():
            saved = json.loads(self.snapshot_path.read_text())
            if saved['run_id'] != self.run_id:
                raise ValueError('saved map belongs to another run')
            self.map_id, self.revision = saved['map_id'], saved['revision']
            self.frozen = saved['frozen']
            if saved['grid'] is not None:
                self.grid = Grid(**saved['grid'])
            # Never silently restart a previously running mapping session.
            if not self.frozen and self.grid is not None:
                raise ValueError('interrupted SLAM session requires explicit recovery/new run')
        else:
            self.persist()
        qos = qos_from_contract(self.contract, 'snapshot')
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.meta_pub = self.create_publisher(String, '/edge/map_metadata', qos)
        self.create_subscription(OccupancyGrid, '/edge/slam_map', self.on_map, qos)
        self.create_subscription(CompetitionState, '/competition/state', self.on_state,
                                 qos_from_contract(self.contract, 'control_state'))
        self.robot_xy = {}
        self.robot_start_xy = {}            # first localized position of each of them
        for robot in filter(None, self.get_parameter('clear_robot_ids').value.split(',')):
            self.create_subscription(
                RobotState, f'/{robot}/state',
                lambda m, r=robot: self.on_robot_state(r, m),
                qos_from_contract(self.contract, 'robot_state'))
        self.edge_hits = {}
        if self.get_parameter('edge_scan_topic').value:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(LaserScan, self.get_parameter('edge_scan_topic').value,
                                     self.on_scan, qos_profile_sensor_data)
        if self.runner:
            # The freeze service waits for the stop response: a separate group lets the
            # multi-threaded executor deliver it meanwhile.
            group = ReentrantCallbackGroup()
            self.start_client = self.create_client(Trigger, self.runner + '/start',
                                                   callback_group=group)
            self.stop_client = self.create_client(Trigger, self.runner + '/stop',
                                                  callback_group=group)
            self.create_subscription(
                String, self.runner + '/status', self.on_remote_status,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=group)
        self.extra_slams = [
            SlamSource(self, robot, frame, bool(self.runner)) for robot, frame in (
                pair.split(':', 1) for pair in
                filter(None, self.get_parameter('extra_slam_robots').value.split(',')))]
        self.create_service(Trigger, '/edge/map_manager/freeze', self.freeze)
        self.create_service(Trigger, '/edge/map_manager/replace', self.replace)
        # system_manager checks this heartbeat against the wall clock (3 s): a sim-time
        # timer would miss it whenever the simulation runs slower than about 0.33x.
        self.create_timer(1.0, self.publish_metadata,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish()

    def persist(self):
        value = {'run_id': self.run_id, 'map_id': self.map_id, 'revision': self.revision,
                 'frozen': self.frozen, 'grid': asdict(self.grid) if self.grid else None}
        temporary = self.snapshot_path.with_suffix('.tmp')
        with temporary.open('w') as stream:
            json.dump(value, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, self.snapshot_path)
        fd = os.open(self.snapshot_path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def on_state(self, message):
        if message.run_id != self.run_id:
            return
        self.state = message
        if (self.frozen or self.slam_running() or message.phase not in (0, 1)
                or not self.get_parameter('start_slam').value):
            return
        if not self.runner:
            try:
                self.slam.start()
            except (OSError, subprocess.SubprocessError) as error:
                self.get_logger().error(f'cannot start SLAM: {error}', throttle_duration_sec=5)
        elif not self.start_pending and self.start_client.service_is_ready():
            self.start_pending = True
            self.start_client.call_async(Trigger.Request()).add_done_callback(self.on_started)
        for source in self.extra_slams:
            source.start()

    def on_started(self, future):
        self.start_pending = False
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error('remote SLAM did not start: '
                                    + (result.message if result else 'no response'))

    def on_robot_state(self, robot, message):
        xy = (message.pose.pose.position.x, message.pose.pose.position.y)
        self.robot_xy[robot] = xy
        if message.localized:
            self.robot_start_xy.setdefault(robot, xy)

    def on_remote_status(self, message):
        self.remote_status = (json.loads(message.data).get('running', False), time.monotonic())

    def slam_running(self):
        """Return True while every mapping robot's SLAM runs."""
        if not all(source.running() for source in self.extra_slams):
            return False
        if not self.runner:
            return self.slam.running()
        limit = REMOTE_STATUS_STALE_S + self.contract['timeouts_s'].get('link_loss_grace_s', 0.0)
        return bool(self.remote_status and self.remote_status[0]
                    and time.monotonic() - self.remote_status[1] <= limit)

    def on_scan(self, scan):
        """Count the mapping robot's scan end points in the map frame while mapping."""
        if self.frozen:
            return
        try:
            t = self.tf_buffer.lookup_transform('map', scan.header.frame_id,
                                                Time.from_msg(scan.header.stamp))
        except TransformException:
            return                      # before SLAM publishes map -> odom
        x, y = t.transform.translation.x, t.transform.translation.y
        yaw = yaw_of(t.transform.rotation)
        add_scan_hits(self.edge_hits, [
            (x + r * math.cos(yaw + scan.angle_min + k * scan.angle_increment),
             y + r * math.sin(yaw + scan.angle_min + k * scan.angle_increment))
            for k, r in enumerate(scan.ranges) if scan.range_min < r < scan.range_max],
            EDGE_LATTICE_M)

    def on_map(self, message):
        if self.frozen:
            return
        try:
            grid = from_message(message)
            if self.get_parameter('center_slam_cells').value:
                grid = center_karto_cells(grid)
            if self.edge_hits:
                grid = complete_max_edges(grid, self.edge_hits, EDGE_LATTICE_M,
                                          self.get_parameter('edge_min_hits').value)
            self.primary_grid = grid
            self.map_received = time.monotonic()
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        # A durable initial snapshot makes a running session detectable after crash.
        if self.revision == 0:
            self.revision = 1
            self.persist()
        self.merge()

    def merge(self):
        """
        Publish robot_1's map with the other explorers' maps merged in.

        Each explorer's LiDAR draws the other one (its LiDAR post) into its map, most
        where it stood the longest, at its start, and an explorer's own cells are unknown
        in its own map: robot_2's view of robot_1 fills them in, and either robot would
        plan from inside a wall. Every explorer's start and current position are cleared
        from the live map; the robots themselves reach Nav2 as peer footprints.
        """
        if self.frozen or self.primary_grid is None:
            return
        grid = self.primary_grid
        for source in self.extra_slams:
            if source.grid is not None:
                try:
                    grid = merge_grids(grid, source.grid)
                except ValueError as error:
                    self.get_logger().error(f'{source.robot_id} map not merged: {error}',
                                            throttle_duration_sec=5)
        explorers = ['robot_1'] + [s.robot_id for s in self.extra_slams] if self.extra_slams else []
        spots = [xy for robot in explorers
                 for xy in (self.robot_start_xy.get(robot), self.robot_xy.get(robot)) if xy]
        if spots:
            grid = clear_discs(grid, spots, self.get_parameter('clear_robot_radius_m').value)
        self.grid = grid
        self.publish()

    def stop_slam(self):
        """Stop SLAM and its map -> odom; raise OSError when a remote SLAM cannot confirm."""
        for source in self.extra_slams:
            source.stop()
        if not self.runner:
            self.slam.stop()
            return
        if not self.stop_client.wait_for_service(timeout_sec=2.0):
            raise OSError('remote SLAM runner unavailable; SLAM may still publish map -> odom')
        done = threading.Event()
        future = self.stop_client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(REMOTE_STOP_TIMEOUT_S) or not future.result().success:
            raise OSError('remote SLAM did not confirm the stop')
        self.remote_status = (False, time.monotonic())

    def freeze(self, request, response):
        del request
        if not self.state or self.state.phase != CompetitionState.PHASE_HANDOVER:
            response.message = 'freeze requires HANDOVER'
            return response
        if self.grid is None:
            response.message = 'no valid map'
            return response
        try:
            if not self.frozen:
                self.stop_slam()
                if self.robot_xy:
                    self.grid = clear_discs(self.grid, self.robot_xy.values(),
                                            self.get_parameter('clear_robot_radius_m').value)
                self.frozen = True
                self.revision += 1
                try:
                    self.persist()
                except OSError:
                    self.frozen = False
                    self.revision -= 1
                    raise
            self.publish()
            response.success = True
            response.message = json.dumps(self.metadata())
        except (OSError, subprocess.SubprocessError) as error:
            response.message = str(error)
        return response

    def replace(self, request, response):
        """
        Serve the organizers' reference map (system/map_replacement.json) as a new revision.

        Organizer-approved map recovery (final rulebook section 9): system_manager checks
        the approval and the phase, converts the map and writes the grid there; this only
        swaps the frozen map, so Nav2, AMCL and the rescue coordinator receive it on /map.
        """
        del request
        if not self.state or self.state.phase != CompetitionState.PHASE_HANDOVER:
            response.message = 'map replacement requires HANDOVER'
            return response
        if not self.frozen:
            response.message = 'map replacement requires the frozen Task 1 map'
            return response
        try:
            grid = Grid(**json.loads((self.directory / 'system/map_replacement.json').read_text()))
            previous = self.grid
            self.grid, self.revision = grid, self.revision + 1
            try:
                self.persist()
            except OSError:
                self.grid, self.revision = previous, self.revision - 1
                raise
            self.frozen_published = False
            self.publish()
            response.success = True
            response.message = json.dumps(self.metadata())
        except (OSError, ValueError, TypeError) as error:
            response.message = str(error)
        return response

    def metadata(self):
        return {'run_id': self.run_id, 'map_id': self.map_id, 'revision': self.revision,
                'frozen': self.frozen, 'has_map': self.grid is not None,
                'slam_running': self.slam_running(),
                'map_age_s': (time.monotonic() - self.map_received
                              if self.map_received is not None else None),
                'received_monotonic': time.monotonic()}

    def publish_metadata(self):
        self.meta_pub.publish(String(data=json.dumps(self.metadata())))

    def publish(self):
        self.meta_pub.publish(String(data=json.dumps(self.metadata())))
        if self.grid and not (self.frozen and self.frozen_published):
            self.map_pub.publish(to_message(self.grid, self.get_clock().now().to_msg()))
            self.frozen_published = self.frozen

    def destroy_node(self):
        if not self.runner:          # a remote runner stops SLAM when it shuts down itself
            # Interrupt every SLAM before waiting for any: launch ends this node a few
            # seconds after asking, and a SLAM not yet told would outlive the run.
            local = [self.slam] + [source.process for source in self.extra_slams]
            for process in local:
                process.interrupt()
            for process in local:
                process.stop()
        self.lease.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MapManager()
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
