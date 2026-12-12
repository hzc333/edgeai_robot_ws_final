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
ROS action client driving deterministic Frontier exploration of one robot.

With two explorers each robot has its own coordinator (partner_robot_ids names the
other): each publishes its goal on /edge/exploration_goal/<robot> and keeps its frontier
choice away from the partner's goal and position while it can. robot_1's coordinator
publishes /edge/exploration_status and ends Task 1 once its partners are done; another
robot's publishes /edge/exploration_status_<robot> and only stops.
"""

import math
from pathlib import Path
import time
import uuid

from edgeai_common.config import find_config_dir, load_runtime_contract, resolve_parameters
from edgeai_common.qos import qos_from_contract
from edgeai_robot_interfaces.action import ExecuteNavigationGoal
from edgeai_robot_interfaces.msg import (CompetitionState, ExplorationStatus, RobotState,
                                         TargetObservation)
from edgeai_robot_interfaces.srv import SetCompetitionPhase
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import yaml

from .coverage import CameraCoverage, plan_views
from .frontier import ExplorationProgress, FrontierPlanner
from .ros_grid import from_message, yaw_of

# Seconds after which a partner's goal, pose or status no longer counts (it may have
# stopped or lost its link): this robot then explores and ends without it.
PARTNER_STALE_S = 5.0


def status_topic(robot_id):
    """Return the exploration status topic of a robot's coordinator."""
    return ('/edge/exploration_status' if robot_id == 'robot_1'
            else f'/edge/exploration_status_{robot_id}')


class ExplorationCoordinator(Node):
    def __init__(self, **kwargs):
        super().__init__('exploration_coordinator', namespace='/edge', **kwargs)
        for name, value in [('robot_id', 'robot_1'), ('config_dir', ''),
                            ('run_mode', 'development'), ('clearance_m', 0.30),
                            ('goal_margin_m', 0.30), ('fallback_goal_margin_m', 0.20),
                            ('unknown_clearance_m', 0.15), ('escape_m', 0.30),
                            ('minimum_frontier_cells', 3), ('approach_m', 0.8),
                            ('no_frontiers_s', 15.0), ('reference_area_m2', 0.0),
                            ('goal_timeout_s', 90.0), ('visited_radius_m', 0.25),
                            ('viewpoints_file', ''), ('viewpoint_dwell_s', 2.0),
                            ('return_pose_id', ''), ('return_retries', 3),
                            ('camera_coverage', True), ('coverage_fov_deg', 50.0),
                            ('coverage_range_m', 2.0), ('coverage_min_range_m', 0.0),
                            ('coverage_max_views', 10),
                            ('coverage_min_cells', 3), ('coverage_reserve_s', 90.0),
                            ('coverage_rounds', 4), ('coverage_spacing_m', 0.15),
                            ('partner_robot_ids', ''), ('partner_separation_m', 1.0),
                            ('no_progress_timeout_s', 0.0)]:
            self.declare_parameter(name, value)
        # After the frontier search: optionally look at every marker not yet detected from
        # given viewpoints (viewpoints_file, empty by default), then drive back to the start
        # pose return_pose_id, and only then request HANDOVER. Part 2 starts from the start
        # area, so a failed return is retried return_retries times.
        path = self.get_parameter('viewpoints_file').value
        self.viewpoints = (yaml.safe_load(Path(path).read_text())['markers']
                           if path else {})
        self.robot_id = self.get_parameter('robot_id').value
        self.partners = [r for r in self.get_parameter('partner_robot_ids').value.split(',')
                         if r and r != self.robot_id]
        if self.robot_id != 'robot_1' and 'robot_1' not in self.partners:
            raise ValueError('another robot explores only beside robot_1 (partner_robot_ids)')
        config = find_config_dir(self.get_parameter('config_dir').value)
        self.contract = load_runtime_contract(config)
        self.resolved = resolve_parameters(self.get_parameter('run_mode').value, config)
        planner = {name: self.get_parameter(name).value
                   for name in ('clearance_m', 'approach_m', 'unknown_clearance_m', 'escape_m')}
        minimum = self.get_parameter('minimum_frontier_cells').value
        self.planner = FrontierPlanner(minimum_cells=minimum, **planner,
                                       goal_margin_m=self.get_parameter('goal_margin_m').value)
        # Only when the planner finds nothing: goals with less margin. SLAM Toolbox adds a
        # scan only after the robot has moved (0.1 m; turning on the spot adds none) and
        # marks a cell free once two rays crossed it, so the first map is one sparse scan;
        # the start area, between the walls and the parked robot_2, then has no goal with
        # the full margin. A short first move fills the map in.
        self.fallback = FrontierPlanner(
            minimum_cells=minimum, **planner,
            goal_margin_m=self.get_parameter('fallback_goal_margin_m').value)
        self.progress = None
        self.state, self.robot, self.grid = None, None, None
        self.robot_received = 0.0
        self.map_received = 0.0
        self.goal_handle = None
        self.pending = False
        self.cancelling = False
        self.current = None
        self.visited = []
        self.reason = None
        self.end_future = None
        self.start_ns = None
        self.last_ns = None
        self.last_run = None
        self.count = 0
        self.detected = set()
        self.extra = None
        self.extra_goal = None
        self.dwell_until = None
        self.home_retries = 0
        self.coverage_rounds = 0
        control = qos_from_contract(self.contract, 'control_state')
        self.status_pub = self.create_publisher(
            ExplorationStatus, status_topic(self.robot_id),
            qos_from_contract(self.contract, 'snapshot'))
        # Two explorers: this robot's goal for its partners, and theirs (latest, received).
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(
            PointStamped, f'/edge/exploration_goal/{self.robot_id}', latched)
        self.partner_goals, self.partner_poses, self.partner_states = {}, {}, {}
        for partner in self.partners:
            self.create_subscription(
                PointStamped, f'/edge/exploration_goal/{partner}',
                lambda m, r=partner: self.partner_goals.__setitem__(
                    r, (m.point.x, m.point.y, time.monotonic())), latched)
            self.create_subscription(
                RobotState, f'/{partner}/state',
                lambda m, r=partner: self.partner_poses.__setitem__(
                    r, (m.pose.pose.position.x, m.pose.pose.position.y, time.monotonic())),
                qos_from_contract(self.contract, 'robot_state'))
            if self.robot_id == 'robot_1':
                self.create_subscription(
                    ExplorationStatus, status_topic(partner),
                    lambda m, r=partner: self.partner_states.__setitem__(
                        r, (m.state, time.monotonic())),
                    qos_from_contract(self.contract, 'snapshot'))
        self.create_subscription(CompetitionState, '/competition/state', self.on_state, control)
        self.create_subscription(RobotState, f'/{self.robot_id}/state', self.on_robot,
                                 qos_from_contract(self.contract, 'robot_state'))
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 qos_from_contract(self.contract, 'snapshot'))
        self.create_subscription(TargetObservation, f'/{self.robot_id}/target_observations',
                                 self.on_observation,
                                 qos_from_contract(self.contract, 'sensor_data'))
        self.action = ActionClient(self, ExecuteNavigationGoal,
                                   f'/{self.robot_id}/execute_navigation_goal')
        self.phase_client = self.create_client(SetCompetitionPhase, '/competition/set_phase')
        self.create_timer(1.0, self.tick)
        # Camera coverage: what the camera saw during the frontier search decides where
        # robot_1 looks afterwards (coverage.py).
        self.coverage = None
        self.create_timer(0.2, self.observe)

    def on_state(self, message):
        self.state = message
        if message.phase != 1 or message.estop_active:
            self.cancel()

    def on_robot(self, message):
        if message.robot_id == self.robot_id:
            self.robot, self.robot_received = message, time.monotonic()

    def on_observation(self, message):
        if self.state is not None and message.run_id == self.state.run_id:
            self.detected.add(message.target_id)

    def on_map(self, message):
        try:
            self.grid = from_message(message)
            self.map_received = time.monotonic()
        except ValueError as error:
            self.get_logger().error(str(error))

    def cancel(self):
        if self.goal_handle is not None and not self.cancelling:
            self.cancelling = True
            self.goal_handle.cancel_goal_async()

    def start_run(self):
        self.progress = ExplorationProgress(
            self.resolved.get('timing.task1_s', 600.0),
            # 0: exploration.no_progress_timeout_s of the competition parameters.
            self.get_parameter('no_progress_timeout_s').value
            or self.resolved.get('exploration.no_progress_timeout_s', 20.0),
            self.get_parameter('no_frontiers_s').value,
            self.resolved.get('exploration.frontier_blacklist_radius_m', 0.3))
        self.visited = []
        self.reason = None
        self.detected = set()
        self.extra = None
        self.extra_goal = None
        self.dwell_until = None
        self.home_retries = 0
        self.coverage_rounds = 0
        self.coverage = CameraCoverage(
            math.radians(self.get_parameter('coverage_fov_deg').value),
            self.get_parameter('coverage_range_m').value,
            min_range_m=self.get_parameter('coverage_min_range_m').value)
        self.start_ns = self.get_clock().now().nanoseconds
        self.last_ns = self.start_ns
        self.last_run = self.state.run_id

    def publish(self, status, detail):
        message = ExplorationStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        if self.state:
            message.run_id, message.map_id = self.state.run_id, self.state.map_id
            message.map_revision = self.state.map_revision
        message.state = status
        message.active_robot_ids = [self.robot_id] if status == 1 else []
        reference = self.get_parameter('reference_area_m2').value or None
        message.coverage_fraction = float(self.grid.metrics(reference)['coverage_fraction']) if (
            self.grid is not None) else float('nan')
        message.active_frontier_count = self.count
        elapsed = max(0, self.get_clock().now().nanoseconds - (self.start_ns or 0))
        message.elapsed.sec, message.elapsed.nanosec = divmod(elapsed, 1000000000)
        message.reason.detail = detail
        self.status_pub.publish(message)

    def partner_discs(self):
        """Return (x, y, radius) around each partner's fresh goal and position."""
        now, radius = time.monotonic(), self.get_parameter('partner_separation_m').value
        return [(x, y, radius) for x, y, received in (
            *self.partner_goals.values(), *self.partner_poses.values())
            if math.isfinite(x) and math.isfinite(y) and now - received <= PARTNER_STALE_S]

    def partners_exploring(self):
        """Return True while a partner's coordinator reports a running search."""
        now = time.monotonic()
        return any(state in (ExplorationStatus.STATE_RUNNING, ExplorationStatus.STATE_PAUSED)
                   and now - received <= PARTNER_STALE_S
                   for state, received in self.partner_states.values())

    def candidates(self, avoid):
        xy = self.robot.pose.pose.position
        return (self.planner.candidates(self.grid, (xy.x, xy.y), avoid)
                or self.fallback.candidates(self.grid, (xy.x, xy.y), avoid))

    def frontier_candidates(self, avoid):
        """Return candidates away from the partners, else any: a partner is no reason to stop."""
        partner = self.partner_discs()
        return (partner and self.candidates(avoid + partner)) or self.candidates(avoid)

    def finish(self):
        self.cancel()
        if self.pending or self.goal_handle is not None:
            return
        # Only robot_1's coordinator ends Task 1, once its partners have stopped too.
        if self.robot_id != 'robot_1' or self.partners_exploring():
            return
        if self.end_future is not None:
            if not self.end_future.done():
                return
            self.end_future = None
        if not self.phase_client.service_is_ready():
            return
        request = SetCompetitionPhase.Request()
        request.run_id = self.state.run_id
        request.requested_phase, request.requester_type = 2, 2
        request.requester_node = '/edge/exploration_coordinator'
        request.reason = self.reason
        self.end_future = self.phase_client.call_async(request)

    def tick(self):
        if self.state is None or self.state.phase != 1 or self.state.estop_active:
            self.publish(2 if self.last_run else 0, 'waiting_for_task1')
            return
        if self.last_run != self.state.run_id:
            if self.pending or self.goal_handle:
                self.cancel()
                return
            self.start_run()
        now = self.get_clock().now().nanoseconds
        if now < self.last_ns:
            self.reason = 'clock_reset'
        self.last_ns = now
        if self.reason:
            if self.after_exploration():
                return
            self.publish(4 if self.reason == 'clock_reset' else 3, self.reason)
            self.finish()
            return
        elapsed = (now - self.start_ns) / 1e9
        if elapsed >= self.progress.time_limit:
            self.reason = 'time_limit'
            if not self.after_exploration():
                self.finish()
            return
        stale = self.contract['timeouts_s']['robot_state_stale']
        if (self.robot is None or self.robot.run_id != self.state.run_id
                or time.monotonic() - self.robot_received > stale
                or not self.robot.localized or not self.robot.navigation_available
                or self.grid is None or time.monotonic() - self.map_received > 10):
            self.cancel()
            self.publish(2, 'waiting_for_fresh_map_localization_and_navigation')
            return
        if self.pending or self.goal_handle:
            self.publish(1, 'navigating')
            return
        candidates = self.frontier_candidates(self.progress.blacklist() + self.visited)
        self.count = len(candidates)
        self.reason = self.progress.update(elapsed, self.grid.metrics()['known_area_m2'],
                                           self.count)
        if self.reason:
            if not self.after_exploration():
                self.finish()
            return
        self.publish(1, 'selecting_frontier' if candidates else 'no_reachable_frontiers')
        if not candidates or not self.action.server_is_ready():
            return
        self.current = candidates[0]
        self.send(self.current.x, self.current.y, self.current.yaw, 'explore-')

    def send(self, x, y, yaw, prefix):
        goal = ExecuteNavigationGoal.Goal()
        goal.run_id, goal.map_id = self.state.run_id, self.state.map_id
        goal.map_revision = self.state.map_revision
        goal.request_id = prefix + uuid.uuid4().hex
        goal.purpose = ExecuteNavigationGoal.Goal.PURPOSE_EXPLORATION
        goal.goal_pose.header.frame_id = 'map'
        # Map-fixed waypoints use latest TF throughout long Nav2 replanning.
        goal.goal_pose.header.stamp.sec = 0
        goal.goal_pose.header.stamp.nanosec = 0
        goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y = x, y
        goal.goal_pose.pose.orientation.z = math.sin(yaw / 2)
        goal.goal_pose.pose.orientation.w = math.cos(yaw / 2)
        goal.xy_tolerance_m, goal.yaw_tolerance_rad = 0.10, 0.0
        goal.timeout.sec = int(self.get_parameter('goal_timeout_s').value)
        self.pending = True
        self.publish_goal(x, y)
        self.action.send_goal_async(goal).add_done_callback(self.accepted)

    def publish_goal(self, x=math.nan, y=math.nan):
        """Tell the partners where this robot is heading (NaN: nowhere)."""
        if self.partners:
            message = PointStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'map'
            message.point.x, message.point.y = float(x), float(y)
            self.goal_pub.publish(message)

    def after_exploration(self):
        """Visit viewpoints of undetected markers, then return home; True while busy."""
        if self.reason == 'clock_reset':
            return False
        if self.extra is None:
            self.extra = []
            if self.reason != 'time_limit':
                for target_id, marker in sorted(self.viewpoints.items()):
                    # Transit points first: SLAM maps the way, so viewpoints are on the map.
                    self.extra += [('route', target_id, r['x'], r['y'], None)
                                   for r in marker.get('route', [])]
                    self.extra += [('view', target_id, v['x'], v['y'], v['yaw'])
                                   for v in marker['viewpoints']]
                self.extra += self.coverage_views()
                self.coverage_rounds = 1
            home_id = self.get_parameter('return_pose_id').value
            if home_id:
                home = self.resolved.require('localization.start_poses')[home_id]
                self.extra.append(('home', home_id, home['x'], home['y'], None))
        if self.pending or self.goal_handle is not None:
            if self.extra_goal is None:
                self.cancel()       # the frontier goal still running when the search ended
            else:
                self.publish(1, 'post_exploration_' + self.extra_goal[0])
            return True
        if self.dwell_until is not None and time.monotonic() < self.dwell_until:
            return True
        self.dwell_until = None
        # Route points always run: they also map the rescue slots near each marker.
        while self.extra and self.extra[0][0] == 'view' and self.extra[0][1] in self.detected:
            self.extra.pop(0)
        # Coverage viewpoints only while coverage_reserve_s of Task 1 remain for the way home;
        # without a way home they run until the time limit.
        elapsed = (self.get_clock().now().nanoseconds - self.start_ns) / 1e9
        reserve = (self.get_parameter('coverage_reserve_s').value
                   if self.get_parameter('return_pose_id').value else 0.0)
        if elapsed > self.progress.time_limit - reserve:
            skipped = [e for e in self.extra if e[1].startswith('coverage-')]
            if skipped:
                self.get_logger().warning(
                    f'Task 1 time nearly up: skipping {len(skipped)} coverage viewpoints')
                self.extra = [e for e in self.extra if not e[1].startswith('coverage-')]
        # Another round once a batch is done: its views change what is still unseen, and
        # one batch of coverage_max_views rarely faces every side of every free stand.
        elif (0 < self.coverage_rounds < self.get_parameter('coverage_rounds').value
              and not any(e[1].startswith('coverage-') for e in self.extra)):
            views = self.coverage_views()
            self.coverage_rounds = (self.coverage_rounds + 1 if views
                                    else self.get_parameter('coverage_rounds').value)
            self.extra = views + self.extra
        if not self.extra:
            return False
        stale = self.contract['timeouts_s']['robot_state_stale']
        if (self.robot is None or time.monotonic() - self.robot_received > stale
                or not self.robot.localized or not self.robot.navigation_available
                or not self.action.server_is_ready()):
            self.publish(2, 'waiting_for_localization_and_navigation')
            return True
        self.extra_goal = kind, target_id, x, y, yaw = self.extra.pop(0)
        if yaw is None:
            # Arrive in the driving direction: no turn in place at transit points, and the
            # start area has no room to turn around.
            xy = self.robot.pose.pose.position
            yaw = math.atan2(y - xy.y, x - xy.x)
        self.get_logger().info(f'post-exploration goal: {kind} {target_id} ({x:.2f}, {y:.2f})')
        self.send(x, y, yaw, kind + '-')
        return True

    def observe(self):
        stale = self.contract['timeouts_s']['robot_state_stale']
        if (self.coverage is None or self.state is None or self.state.phase != 1
                or self.grid is None or self.robot is None or not self.robot.localized
                or time.monotonic() - self.robot_received > stale):
            return
        p = self.robot.pose.pose
        self.coverage.observe(self.grid, p.position.x, p.position.y, yaw_of(p.orientation))

    def coverage_views(self):
        """Viewpoints for the surfaces the camera has not seen yet, nearest first."""
        if (not self.get_parameter('camera_coverage').value or self.coverage is None
                or self.grid is None or self.robot is None):
            return []
        xy = self.robot.pose.pose.position
        _, goal_safe, distances = self.planner.reachable(self.grid, (xy.x, xy.y))
        views = plan_views(self.grid, self.coverage, goal_safe & distances.keys(),
                           (xy.x, xy.y),
                           spacing_m=self.get_parameter('coverage_spacing_m').value,
                           min_cells=self.get_parameter('coverage_min_cells').value,
                           max_views=self.get_parameter('coverage_max_views').value)
        round_ = self.coverage_rounds + 1
        self.get_logger().info(
            f'camera coverage round {round_}: {len(self.coverage.unseen(self.grid))} surface '
            f'cells unseen; {len(views)} viewpoints')
        return [('view', f'coverage-{round_}.{index + 1}', x, y, yaw)
                for index, (x, y, yaw, _) in enumerate(views)]

    def accepted(self, future):
        self.pending = False
        try:
            handle = future.result()
            if not handle.accepted:
                self.publish_goal()
                if self.extra_goal is None:
                    self.progress.failed(self.current.x, self.current.y)
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.completed)
            if self.state.phase != 1 or (self.reason and self.extra_goal is None):
                self.cancel()
        except Exception as error:
            self.get_logger().error('navigation acceptance failed: ' + str(error))
            self.progress.failed(self.current.x, self.current.y)

    def completed(self, future):
        self.publish_goal()
        if self.extra_goal is not None:
            try:
                success = future.result().result.success
                if success and self.extra_goal[0] == 'view':
                    self.dwell_until = (time.monotonic()
                                        + self.get_parameter('viewpoint_dwell_s').value)
                elif (not success and self.extra_goal[0] == 'home' and not self.cancelling
                      and self.home_retries < self.get_parameter('return_retries').value):
                    # e.g. a brief localization loss on the way; after_exploration waits
                    # for localization before sending it again.
                    self.home_retries += 1
                    self.extra.insert(0, self.extra_goal)
                    self.get_logger().warning(
                        f'return to the start area failed; retry {self.home_retries}')
            finally:
                self.goal_handle = None
                self.cancelling = False
            return
        try:
            result = future.result().result
            if result.success:
                self.visited.append((self.current.x, self.current.y,
                                     self.get_parameter('visited_radius_m').value))
            elif not self.cancelling:
                self.progress.failed(self.current.x, self.current.y)
        except Exception as error:
            self.get_logger().error('navigation result failed: ' + str(error))
            self.progress.failed(self.current.x, self.current.y)
        finally:
            self.goal_handle = None
            self.cancelling = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ExplorationCoordinator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.cancel()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
