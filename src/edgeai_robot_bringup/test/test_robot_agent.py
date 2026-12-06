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

"""Tests for robot_agent with a fake Nav2, TF, odometry and AMCL."""

import math
from pathlib import Path
import threading
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from edgeai_common.config import load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_robot_bringup.robot_agent import (
    alignment_turn,
    compensated_aim,
    covariance_ok,
    escape_direction,
    escape_move,
    map_nav2_failure,
    ModeInputs,
    RobotAgent,
    select_mode,
    straight_line_move,
    travelled_along,
    WALL_TIMEOUT_FACTOR,
    within_tolerance,
)
from edgeai_robot_interfaces.action import ExecuteNavigationGoal, ExecuteRescueTask
from edgeai_robot_interfaces.msg import (
    CompetitionState,
    EmergencyStop,
    RobotPhaseAck,
    RobotState,
    SystemFault,
    TaskReason,
)
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time as RosTime
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

Result = ExecuteNavigationGoal.Result
RescueResult = ExecuteRescueTask.Result
RUN_ID, MAP_ID = 'run-test', 'map-test'


# ---------------------------------------------------------------- pure logic

def test_mode_priority():
    base = {'estop_active': False, 'motion_allowed': True, 'fatal_fault': False,
            'active_kind': None, 'holding': False, 'exploring': False}

    def mode(**changes):
        return select_mode(ModeInputs(**{**base, **changes}))

    assert mode() == RobotState.MODE_STANDBY
    assert mode(active_kind='navigation') == RobotState.MODE_NAVIGATING
    assert mode(active_kind='navigation', exploring=True) == RobotState.MODE_EXPLORING
    assert mode(active_kind='rescue', holding=True) == RobotState.MODE_HOLDING
    assert mode(active_kind='navigation', fatal_fault=True) == RobotState.MODE_ERROR
    assert mode(active_kind='navigation', motion_allowed=False) == RobotState.MODE_SAFE
    assert mode(estop_active=True, motion_allowed=False) == RobotState.MODE_ESTOP


def test_nav2_failure_mapping():
    assert map_nav2_failure(6, 105)[:2] == (Result.TERMINAL_BLOCKED,
                                            TaskReason.NAVIGATION_FAILED)
    assert map_nav2_failure(6, 104)[0] == Result.TERMINAL_BLOCKED
    assert map_nav2_failure(6, 208)[:2] == (Result.TERMINAL_FAILED,
                                            TaskReason.NAVIGATION_FAILED)
    assert map_nav2_failure(6, 207)[1] == TaskReason.NAVIGATION_TIMEOUT


def test_tolerance_and_covariance_checks():
    assert within_tolerance((1.0, 1.0, 0.0), (1.05, 1.0, 3.0), 0.10, 0.0)
    assert not within_tolerance((1.0, 1.0, 0.0), (1.05, 1.0, 3.0), 0.10, 0.25)
    assert not within_tolerance((1.0, 1.0, 0.0), (1.2, 1.0, 0.0), 0.10, 0.0)
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.01
    cov[35] = 0.01
    assert covariance_ok(cov, 0.15, 0.15)
    cov[0] = 0.04
    assert not covariance_ok(cov, 0.15, 0.15)


def test_straight_line_move():
    # Pushed forward along the heading: back up; pushed backward: drive forward.
    assert straight_line_move((1.3, 0.0, 0.0), (1.0, 0.0), 0.6, 0.04) == pytest.approx(-0.3)
    assert straight_line_move((0.0, 0.7, -math.pi / 2), (0.0, 1.0), 0.6, 0.04) == \
        pytest.approx(-0.3)
    assert straight_line_move((0.7, 0.0, 0.0), (1.0, 0.0), 0.6, 0.04) == pytest.approx(0.3)
    assert straight_line_move((1.0, 0.3, 0.0), (1.0, 0.0), 0.6, 0.04) is None   # sideways
    assert straight_line_move((2.0, 0.0, 0.0), (1.0, 0.0), 0.6, 0.04) is None   # too far


def test_alignment_turn():
    # Slot 0.55 m behind and 0.1 m to the left (+y) of a robot facing +x: turn so the
    # rear points at it (heading away from the slot), here a small clockwise turn.
    turn = alignment_turn((1.70, 4.56, 0.0), (1.15, 4.46), 0.6, 0.6)
    assert turn == pytest.approx(math.atan2(0.1, 0.55))
    assert straight_line_move((1.70, 4.56, turn), (1.15, 4.46), 0.6, 0.04) == \
        pytest.approx(-math.hypot(0.55, 0.1))
    # Slot 0.8 m ahead and 0.1 m to the right: a small clockwise turn, then forward.
    turn = alignment_turn((0.0, 0.0, 0.0), (0.8, -0.1), 0.85, 0.6)
    assert turn == pytest.approx(math.atan2(-0.1, 0.8))
    assert straight_line_move((0.0, 0.0, turn), (0.8, -0.1), 0.85, 0.04) == \
        pytest.approx(math.hypot(0.8, 0.1))
    assert alignment_turn((2.0, 0.0, 0.0), (1.0, 0.0), 0.6, 0.6) is None   # too far
    assert alignment_turn((1.0, 0.4, 0.0), (0.7, 0.0), 0.6, 0.6) is None   # big turn


def test_travelled_along():
    assert travelled_along((0.0, 0.0), (0.8, 0.1, 0.0)) == pytest.approx(0.8)
    # Reversed 0.45 m into a slot while facing +x.
    assert travelled_along((1.6, 4.48), (1.15, 4.48, 0.0)) == pytest.approx(-0.45)
    assert travelled_along((3.94, 2.34), (3.94, 1.54, -math.pi / 2)) == pytest.approx(0.8)


def test_compensated_aim():
    # Ended 0.1 m west of the slot: aim 0.1 m east of it next time.
    assert compensated_aim((3.9, 1.5), (3.9, 1.5), (3.8, 1.55), 0.2) == \
        pytest.approx((4.0, 1.45))
    # A second miss adds to the first correction.
    assert compensated_aim((3.9, 1.5), (4.0, 1.45), (3.95, 1.5), 0.2) == \
        pytest.approx((3.95, 1.45))
    # The shift from the slot is capped.
    aim = compensated_aim((0.0, 0.0), (0.0, 0.0), (-0.5, 0.0), 0.2)
    assert aim == pytest.approx((0.2, 0.0))


# ---------------------------------------------------------------- fake robot

def _config_dir():
    for parent in Path(__file__).resolve().parents:
        if (parent / 'config' / 'interface_runtime.yaml').is_file():
            return str(parent / 'config')
    pytest.skip('repository config directory not found')


class FakeRobot(Node):
    """Nav2 navigate_to_pose, lifecycle is_active, TF, odometry, AMCL pose, scan, cmd_vel_nav."""

    def __init__(self, use_sim_time=False):
        super().__init__('fake_robot', namespace='robot_1', parameter_overrides=[
            Parameter('use_sim_time', value=use_sim_time)])
        group = ReentrantCallbackGroup()
        self.pose = [0.0, 0.0, 0.0]
        self.behaviour = 'succeed'      # succeed | fail | hang
        self.error_code = 0
        self.arrival_offset = 0.0
        self.moving = False
        self.force_moving = False       # odometry reports motion regardless of Nav2
        self.nav_active = True
        self.scan_enabled = True
        self.covariance = [0.0] * 36
        self.covariance[0] = self.covariance[7] = self.covariance[35] = 0.01
        self.nav_goals = 0
        self.straight_goals = 0
        self.spin_goals = 0
        self.straight_drift = 0.0       # straight moves travel this many rad off the heading
        self.spin_errors = []           # added to the next spins, one per spin
        self.cancelled = 0
        self.collision_stop = False     # collision_monitor_state reports STOP
        self.peer_points = []           # peer_footprints points in base_footprint
        self.straight_distances = []    # straight moves and drives on cmd_vel_nav
        self.on_straight = None         # called after each straight move
        self.drive = None               # distance of the drive on cmd_vel_nav so far
        self.drive_held = False         # cmd_vel_nav moves nothing (the monitor holds it)
        self.last_command = None        # linear.x of the latest cmd_vel_nav
        self.straight_refusals = 0      # straight moves refused on the costmap until cleared
        self.costmap_clears = 0
        self.clear_costmap_keeps_refusing = False   # a real obstacle: marked again at once
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        # Same QoS as Nav2 AMCL's amcl_pose publisher.
        self.amcl_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'amcl_pose',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.collision_pub = self.create_publisher(CollisionMonitorState,
                                                   'collision_monitor_state', 10)
        self.peers_pub = self.create_publisher(PointCloud2, 'peer_footprints', 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self._on_command, 10,
                                 callback_group=group)
        self.create_service(Trigger, 'lifecycle_manager_navigation/is_active',
                            lambda _req, res: self._is_active(res), callback_group=group)
        self.create_service(ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap',
                            lambda _req, res: self._clear_costmap(res), callback_group=group)
        ActionServer(self, NavigateToPose, 'navigate_to_pose', execute_callback=self._navigate,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        for action, name, sign in ((BackUp, 'backup', -1.0),
                                   (DriveOnHeading, 'drive_on_heading', 1.0)):
            ActionServer(self, action, name,
                         execute_callback=lambda h, a=action, s=sign: self._straight(h, a, s),
                         cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        ActionServer(self, Spin, 'spin', execute_callback=self._spin,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.create_timer(0.05, self._publish, callback_group=group)

    def _is_active(self, response):
        response.success = self.nav_active
        return response

    def _navigate(self, goal_handle):
        self.nav_goals += 1
        target = goal_handle.request.pose.pose.position
        self.moving = True
        end = time.monotonic() + (60.0 if self.behaviour == 'hang' else 0.4)
        while time.monotonic() < end:
            if goal_handle.is_cancel_requested:
                self.cancelled += 1
                self.moving = False
                goal_handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.02)
        self.moving = False
        result = NavigateToPose.Result()
        if self.behaviour == 'fail':
            result.error_code = self.error_code
            goal_handle.abort()
            return result
        self.pose = [target.x + self.arrival_offset, target.y, 0.0]
        goal_handle.succeed()
        return result

    def _clear_costmap(self, response):
        self.costmap_clears += 1
        if not self.clear_costmap_keeps_refusing:
            self.straight_refusals = 0
        return response

    def _straight(self, goal_handle, action, sign):
        self.straight_goals += 1
        if self.straight_refusals:
            # Stale marks on the local costmap: the behaviour refuses before moving.
            goal_handle.abort()
            return action.Result(error_code=action.Result.COLLISION_AHEAD)
        distance = sign * goal_handle.request.target.x
        self.moving = True
        time.sleep(0.2)
        self.moving = False
        x, y, yaw = self.pose
        travel = yaw + self.straight_drift
        self.pose = [x + distance * math.cos(travel), y + distance * math.sin(travel), yaw]
        self.straight_distances.append(distance)
        if self.on_straight:
            self.on_straight()
        goal_handle.succeed()
        return action.Result()

    def _on_command(self, msg):
        self.last_command = msg.linear.x
        if msg.linear.x == 0.0:
            if self.drive is not None:
                self.moving = False
                self.straight_distances.append(self.drive)
                self.drive = None
                if self.on_straight:
                    self.on_straight()
            return
        if self.drive_held:
            return
        step = msg.linear.x * 0.05      # the agent commands at 20 Hz
        x, y, yaw = self.pose
        travel = yaw + self.straight_drift
        self.pose = [x + step * math.cos(travel), y + step * math.sin(travel), yaw]
        self.drive = (self.drive or 0.0) + step
        self.moving = True

    def _spin(self, goal_handle):
        self.spin_goals += 1
        self.moving = True
        time.sleep(0.2)
        self.moving = False
        self.pose[2] += goal_handle.request.target_yaw + (
            self.spin_errors.pop(0) if self.spin_errors else 0.0)
        goal_handle.succeed()
        return Spin.Result()

    def _publish(self):
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id = now, 'map'
        t.child_frame_id = 'robot_1/base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.pose[0], self.pose[1]
        t.transform.rotation.z = math.sin(self.pose[2] / 2.0)
        t.transform.rotation.w = math.cos(self.pose[2] / 2.0)
        self.tf.sendTransform(t)
        odom = Odometry()
        odom.header.stamp = now
        odom.twist.twist.linear.x = 0.1 if (self.moving or self.force_moving) else 0.0
        self.odom_pub.publish(odom)
        amcl = PoseWithCovarianceStamped()
        amcl.header.stamp, amcl.header.frame_id = now, 'map'
        amcl.pose.covariance = self.covariance
        self.amcl_pub.publish(amcl)
        if self.scan_enabled:
            self.scan_pub.publish(LaserScan(
                header=Header(stamp=now, frame_id='robot_1/base_footprint')))
        # Driving straight out, the monitor checks the straight-motion zone, which the
        # escape found clear: no stop until the robot stands (and turns) again.
        stop = self.collision_stop and (self.drive is None or self.drive_held)
        self.collision_pub.publish(CollisionMonitorState(
            action_type=CollisionMonitorState.STOP if stop
            else CollisionMonitorState.DO_NOTHING, polygon_name='StopZone'))
        self.peers_pub.publish(point_cloud2.create_cloud_xyz32(
            Header(stamp=now, frame_id='robot_1/base_footprint'),
            [(x, y, 0.1) for x, y in self.peer_points]))


class Harness:

    def __init__(self, clock_rate=None, **params):
        config_dir = _config_dir()
        values = {'robot_id': 'robot_1', 'config_dir': config_dir}
        values.update(params)
        sim = clock_rate is not None
        if sim:
            values['use_sim_time'] = True
        self.agent = RobotAgent(namespace='robot_1', parameter_overrides=[
            Parameter(k, value=v) for k, v in values.items()])
        self.robot = FakeRobot(use_sim_time=sim)
        self.edge = Node('edge_harness')
        if sim:
            # A simulation clock running at clock_rate times real time, from 100 s.
            self.sim_time, self.clock_rate = 100.0, clock_rate
            clock_pub = self.edge.create_publisher(Clock, '/clock', 10)

            def tick():
                self.sim_time += 0.01 * self.clock_rate
                clock_pub.publish(Clock(clock=RosTime(seconds=self.sim_time).to_msg()))
            self.edge.create_timer(0.01, tick)
        qos = qos_from_contract(load_runtime_contract(config_dir), 'control_state')
        self.state_pub = self.edge.create_publisher(CompetitionState, '/competition/state', qos)
        self.estop_pub = self.edge.create_publisher(EmergencyStop, '/competition/estop', qos)
        self.states, self.acks = [], []
        self.edge.create_subscription(RobotState, '/robot_1/state', self.states.append, 10)
        self.edge.create_subscription(RobotPhaseAck, '/robot_1/phase_ack', self.acks.append, 10)
        self.client = ActionClient(self.edge, ExecuteNavigationGoal,
                                   '/robot_1/execute_navigation_goal')
        self.rescue_client = ActionClient(self.edge, ExecuteRescueTask,
                                          '/robot_1/execute_rescue_task')
        self.rescue_feedback = []
        self.phase, self.sequence = CompetitionState.PHASE_TASK2A, 1
        self.edge.create_timer(0.2, self.heartbeat)
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in (self.agent, self.robot, self.edge):
            self.executor.add_node(node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.client.wait_for_server(timeout_sec=5.0)
        assert self.rescue_client.wait_for_server(timeout_sec=5.0)
        assert wait_for(lambda: self.states and self.states[-1].localized and
                        self.states[-1].navigation_available, 10.0), 'agent never ready'

    def heartbeat(self):
        self.state_pub.publish(CompetitionState(run_id=RUN_ID, map_id=MAP_ID, map_revision=1,
                                                phase=self.phase,
                                                phase_sequence=self.sequence))

    def set_phase(self, phase):
        self.phase, self.sequence = phase, self.sequence + 1
        self.heartbeat()

    def send(self, x, y, **fields):
        goal = ExecuteNavigationGoal.Goal(run_id=RUN_ID, request_id='nav-1', map_id=MAP_ID,
                                          map_revision=1, xy_tolerance_m=0.10)
        goal.goal_pose.header.frame_id = 'map'
        goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y = x, y
        goal.goal_pose.pose.orientation.w = 1.0
        for key, value in fields.items():
            setattr(goal, key, value)
        future = self.client.send_goal_async(goal)
        assert wait_for(future.done, 5.0)
        return future.result()

    def send_rescue(self, x, y, tolerance=0.08, hold_timeout_s=0, yaw=0.0):
        goal = ExecuteRescueTask.Goal(run_id=RUN_ID, task_id='task-1', target_id='T1',
                                      map_id=MAP_ID, map_revision=1,
                                      target_type=ExecuteRescueTask.Goal.TYPE_NORMAL,
                                      arrival_xy_tolerance_m=tolerance,
                                      hold_timeout=Duration(sec=hold_timeout_s))
        goal.rescue_pose.header.frame_id = 'map'
        goal.rescue_pose.pose.position.x, goal.rescue_pose.pose.position.y = x, y
        goal.rescue_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.rescue_pose.pose.orientation.w = math.cos(yaw / 2.0)
        future = self.rescue_client.send_goal_async(
            goal, feedback_callback=lambda m: self.rescue_feedback.append(m.feedback))
        assert wait_for(future.done, 5.0)
        return future.result()

    @staticmethod
    def result(handle, timeout=15.0):
        future = handle.get_result_async()
        assert wait_for(future.done, timeout)
        return future.result()

    def close(self):
        self.executor.shutdown()
        for node in (self.agent, self.robot, self.edge):
            node.destroy_node()


def wait_for(predicate, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def harness_factory():
    rclpy.init()
    created = []

    def make(**params):
        harness = Harness(**params)
        created.append(harness)
        return harness

    yield make
    for harness in created:
        harness.close()
    rclpy.shutdown()


# --------------------------------------------------------------- behaviour

def test_state_reports_pose_and_standby(harness_factory):
    h = harness_factory()
    state = h.states[-1]
    assert state.header.frame_id == 'map' and state.robot_id == 'robot_1'
    assert state.run_id == RUN_ID and state.mode == RobotState.MODE_STANDBY
    assert math.isnan(state.battery_percentage)


def test_navigation_succeeds_and_reports_navigating(harness_factory):
    h = harness_factory()
    handle = h.send(1.0, 0.5)
    assert handle.accepted
    assert wait_for(lambda: h.states[-1].mode == RobotState.MODE_NAVIGATING and
                    h.states[-1].active_task_id == 'nav-1', 3.0)
    outcome = h.result(handle)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert outcome.result.terminal_state == Result.TERMINAL_SUCCEEDED and outcome.result.success
    assert outcome.result.final_pose.pose.position.x == pytest.approx(1.0, abs=0.01)
    assert wait_for(lambda: h.states[-1].mode == RobotState.MODE_STANDBY, 2.0)


def test_exploration_purpose_reports_exploring(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    handle = h.send(1.0, 0.0, purpose=ExecuteNavigationGoal.Goal.PURPOSE_EXPLORATION)
    assert wait_for(lambda: h.states[-1].mode == RobotState.MODE_EXPLORING, 3.0)
    handle.cancel_goal_async()
    h.result(handle)


def test_rejections(harness_factory):
    h = harness_factory()
    assert not h.send(1.0, 0.0, run_id='other-run').accepted
    assert not h.send(1.0, 0.0, map_revision=2).accepted
    h.robot.covariance = [0.0] * 36
    h.robot.covariance[0] = h.robot.covariance[7] = 0.5   # std 0.7 m: not localized
    assert wait_for(lambda: not h.states[-1].localized, 3.0)
    assert not h.send(1.0, 0.0).accepted
    assert any(f.code == SystemFault.CODE_LOCALIZATION_LOST for f in h.states[-1].faults)


def test_rejected_when_navigation_inactive_or_phase_frozen(harness_factory):
    h = harness_factory()
    h.robot.nav_active = False
    assert wait_for(lambda: not h.states[-1].navigation_available, 3.0)
    assert not h.send(1.0, 0.0).accepted
    h.robot.nav_active = True
    assert wait_for(lambda: h.states[-1].navigation_available, 3.0)
    h.set_phase(CompetitionState.PHASE_FROZEN)
    assert wait_for(lambda: h.states[-1].mode == RobotState.MODE_SAFE, 2.0)
    assert not h.send(1.0, 0.0).accepted


@pytest.mark.parametrize('error_code, terminal, reason', [
    (105, Result.TERMINAL_BLOCKED, TaskReason.NAVIGATION_FAILED),
    (208, Result.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED),
])
def test_nav2_failures_are_mapped(harness_factory, error_code, terminal, reason):
    h = harness_factory()
    h.robot.behaviour, h.robot.error_code = 'fail', error_code
    outcome = h.result(h.send(1.0, 0.0))
    assert outcome.result.terminal_state == terminal
    assert outcome.result.reason.code == reason


def test_precise_approach_then_fail_outside_tolerance(harness_factory):
    h = harness_factory()
    h.robot.arrival_offset = 0.3
    outcome = h.result(h.send(1.0, 0.0))
    assert h.robot.nav_goals == 2
    assert outcome.result.terminal_state == Result.TERMINAL_FAILED
    assert 'tolerance' in outcome.result.reason.detail


def test_arrival_just_outside_the_tolerance_is_not_sent_again(harness_factory):
    # Nav2 reported arrival 0.12 m from the goal (tolerance 0.10 m): accepted, no second
    # Nav2 goal that would turn the robot on the spot.
    h = harness_factory()
    h.robot.arrival_offset = 0.12
    outcome = h.result(h.send(1.0, 0.0))
    assert h.robot.nav_goals == 1
    assert outcome.result.terminal_state == Result.TERMINAL_SUCCEEDED


def test_cancel_stops_nav2(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    handle = h.send(1.0, 0.0)
    time.sleep(0.5)
    handle.cancel_goal_async()
    outcome = h.result(handle)
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.terminal_state == Result.TERMINAL_CANCELLED
    assert outcome.result.reason.code == TaskReason.USER_REQUEST
    assert h.robot.cancelled == 1


def test_phase_change_cancels_and_acknowledges(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    handle = h.send(1.0, 0.0)
    time.sleep(0.5)
    h.set_phase(CompetitionState.PHASE_FROZEN)
    outcome = h.result(handle)
    assert outcome.result.terminal_state == Result.TERMINAL_CANCELLED
    assert outcome.result.reason.code == TaskReason.PHASE_CHANGED
    assert wait_for(lambda: any(a.phase_sequence == h.sequence and a.safe and
                                a.actions_cancelled and a.zero_velocity_commanded
                                for a in h.acks), 3.0)


def test_estop_cancels_and_old_generation_is_ignored(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    handle = h.send(1.0, 0.0)
    time.sleep(0.5)
    h.estop_pub.publish(EmergencyStop(run_id=RUN_ID, generation=3, active=True))
    outcome = h.result(handle)
    assert outcome.result.reason.code == TaskReason.SAFETY_STOP
    h.estop_pub.publish(EmergencyStop(run_id=RUN_ID, generation=2, active=False))
    time.sleep(0.4)
    assert h.states[-1].mode == RobotState.MODE_ESTOP


def test_navigation_timeout(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    goal = h.send(1.0, 0.0, timeout=Duration(sec=1))
    outcome = h.result(goal)
    assert outcome.result.terminal_state == Result.TERMINAL_FAILED
    assert outcome.result.reason.code == TaskReason.NAVIGATION_TIMEOUT


def test_navigation_timeout_counts_simulation_time(harness_factory):
    # At a quarter of real time, a 1 s limit lasts about 4 s of wall time.
    h = harness_factory(clock_rate=0.25)
    h.robot.behaviour = 'hang'
    goal = h.send(1.0, 0.0, timeout=Duration(sec=1))
    future = goal.get_result_async()
    time.sleep(2.0)
    assert not future.done()
    outcome = h.result(goal, timeout=10.0)
    assert outcome.result.reason.code == TaskReason.NAVIGATION_TIMEOUT


def test_navigation_timeout_still_ends_when_the_clock_stalls(harness_factory):
    h = harness_factory(clock_rate=0.25)
    h.robot.behaviour = 'hang'
    goal = h.send(1.0, 0.0, timeout=Duration(sec=1))
    started = time.monotonic()
    h.clock_rate = 0.0      # the simulation clock stops
    outcome = h.result(goal, timeout=10.0)
    assert outcome.result.reason.code == TaskReason.NAVIGATION_TIMEOUT
    assert time.monotonic() - started <= WALL_TIMEOUT_FACTOR + 2.0


def test_no_standstill_raises_command_timeout_fault(harness_factory):
    h = harness_factory()
    h.robot.behaviour = 'hang'
    handle = h.send(1.0, 0.0)
    time.sleep(0.5)
    # Odometry keeps reporting motion after the cancel: the agent must still return a
    # result, but report that the robot did not stop.
    h.robot.force_moving = True
    handle.cancel_goal_async()
    outcome = h.result(handle, timeout=10.0)
    assert outcome.result.terminal_state == Result.TERMINAL_CANCELLED
    assert wait_for(lambda: any(f.code == SystemFault.CODE_COMMAND_TIMEOUT
                                for f in h.states[-1].faults), 2.0)
    h.robot.force_moving = False


def holding(h):
    return (h.states[-1].mode == RobotState.MODE_HOLDING and h.rescue_feedback and
            h.rescue_feedback[-1].execution_state == ExecuteRescueTask.Feedback.STATE_HOLDING)


def test_rescue_reaches_holds_and_is_released(harness_factory):
    h = harness_factory()
    handle = h.send_rescue(1.0, 0.5)
    assert handle.accepted
    assert wait_for(lambda: holding(h), 5.0)
    assert h.states[-1].active_task_id == 'task-1'
    time.sleep(1.0)
    assert holding(h)          # the robot never completes a rescue by itself
    handle.cancel_goal_async()
    outcome = h.result(handle)
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.terminal_state == RescueResult.TERMINAL_CANCELLED
    assert outcome.result.reason.code == TaskReason.RELEASED_BY_COORDINATOR
    assert wait_for(lambda: h.states[-1].mode == RobotState.MODE_STANDBY, 2.0)


def test_rescue_hold_timeout(harness_factory):
    h = harness_factory()
    outcome = h.result(h.send_rescue(1.0, 0.0, hold_timeout_s=1))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_HOLD_TIMEOUT
    assert outcome.result.reason.code == TaskReason.HOLD_TIMEOUT


def test_rescue_reapproaches_when_pushed_away(harness_factory):
    h = harness_factory()
    handle = h.send_rescue(1.0, 0.0)
    assert wait_for(lambda: holding(h), 5.0)
    nav_goals = h.robot.nav_goals
    h.robot.pose = [1.3, 0.0, 0.0]            # pushed 0.3 m forward: backs up, no turn
    assert wait_for(lambda: h.robot.straight_goals == 1, 3.0)
    assert wait_for(lambda: holding(h) and h.robot.pose[0] == pytest.approx(1.0), 5.0)
    assert h.robot.nav_goals == nav_goals
    h.robot.pose = [1.0, 0.3, 0.0]            # pushed sideways: Nav2 re-approach
    assert wait_for(lambda: h.robot.nav_goals > nav_goals, 3.0)
    assert wait_for(lambda: holding(h) and h.robot.pose[1] == pytest.approx(0.0), 5.0)
    assert h.robot.straight_goals == 1
    handle.cancel_goal_async()
    h.result(handle)


def test_rescue_straight_entry_backs_out_and_compensates_drift(harness_factory):
    h = harness_factory()
    # Every straight move drifts 0.2 rad to the left: the first entry ends 0.1 m beside
    # the slot. The agent backs out along the same line and re-aims to the right instead
    # of letting Nav2 turn the robot next to the slot.
    h.robot.straight_drift = 0.2
    handle = h.send_rescue(0.5, 0.0)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.nav_goals == 0
    assert h.robot.straight_goals == 3         # in, back out, in again
    assert h.robot.spin_goals == 1             # the re-aim, at the start of the entry
    assert math.hypot(h.robot.pose[0] - 0.5, h.robot.pose[1]) <= 0.08
    handle.cancel_goal_async()
    h.result(handle)


def test_rescue_already_within_tolerance_holds_without_moving(harness_factory):
    h = harness_factory()
    handle = h.send_rescue(0.05, 0.0, tolerance=0.08)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.nav_goals == 0 and h.robot.straight_goals == 0
    assert h.robot.pose[:2] == pytest.approx([0.0, 0.0])
    handle.cancel_goal_async()
    h.result(handle)


def test_rescue_repeats_an_alignment_turn_that_overshot(harness_factory):
    # The slot 0.5 m ahead lies 0.1 m to the left: one turn lines it up, but this turn
    # overshoots by 0.15 rad (0.075 m off at the slot). A second turn fixes it instead
    # of handing the entry to Nav2.
    h = harness_factory()
    h.robot.spin_errors = [0.15]
    handle = h.send_rescue(0.5, 0.1, tolerance=0.06)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.spin_goals == 2 and h.robot.straight_goals == 1
    assert h.robot.nav_goals == 0
    handle.cancel_goal_async()
    h.result(handle)


def test_rescue_phase_change_while_holding(harness_factory):
    h = harness_factory()
    handle = h.send_rescue(1.0, 0.0)
    assert wait_for(lambda: holding(h), 5.0)
    h.set_phase(CompetitionState.PHASE_FROZEN)
    outcome = h.result(handle)
    assert outcome.result.terminal_state == RescueResult.TERMINAL_CANCELLED
    assert outcome.result.reason.code == TaskReason.PHASE_CHANGED


def test_rescue_rejects_non_positive_tolerance(harness_factory):
    h = harness_factory()
    assert not h.send_rescue(1.0, 0.0, tolerance=0.0).accepted


def test_rescue_approach_failure_and_tolerance(harness_factory):
    h = harness_factory()
    h.robot.behaviour, h.robot.error_code = 'fail', 105
    outcome = h.result(h.send_rescue(1.0, 0.0))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_BLOCKED
    # Nav2 stops further off than a straight entry reaches (rescue_straight_max_m 0.6).
    h.robot.behaviour, h.robot.arrival_offset = 'succeed', 0.7
    outcome = h.result(h.send_rescue(1.0, 0.0))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_FAILED
    assert 'arrival tolerance' in outcome.result.reason.detail


def test_rescue_faces_the_zone_heading_after_arriving(harness_factory):
    # Nav2 arrives facing the direction of travel (yaw 0); the zone faces the marker.
    h = harness_factory()
    handle = h.send_rescue(1.0, 0.0, yaw=math.pi / 2)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.spin_goals == 1
    assert h.robot.pose[2] == pytest.approx(math.pi / 2)
    handle.cancel_goal_async()
    h.result(handle)


def test_rescue_does_not_turn_beside_a_partner(harness_factory):
    # A partner's outline 0.35 m to the side lies in the circle a turn sweeps.
    h = harness_factory()
    h.robot.peer_points = [(-0.10 + k * 0.05, 0.35) for k in range(4)]
    handle = h.send_rescue(1.0, 0.0, yaw=math.pi / 2)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.spin_goals == 0
    handle.cancel_goal_async()
    h.result(handle)


def test_straight_entry_refused_on_stale_costmap_clears_it_and_retries(harness_factory):
    # A teammate drove past the slot and left its outline on the local costmap: the
    # straight entry is refused once, the costmap is cleared and the entry goes ahead.
    h = harness_factory()
    h.robot.arrival_offset = 0.2
    h.robot.straight_refusals = 1
    handle = h.send_rescue(1.0, 0.0)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.costmap_clears == 1
    assert h.robot.straight_distances == [pytest.approx(-0.2)]
    handle.cancel_goal_async()
    h.result(handle)


def test_straight_entry_still_refused_after_clearing_ends_the_approach(harness_factory):
    h = harness_factory()
    h.robot.arrival_offset = 0.2
    h.robot.straight_refusals = 1
    h.robot.clear_costmap_keeps_refusing = True
    outcome = h.result(h.send_rescue(1.0, 0.0))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_FAILED
    assert h.robot.costmap_clears == 1
    assert h.robot.straight_distances == []


def test_rescue_finishes_with_a_straight_entry_when_nav2_stops_short(harness_factory):
    # The slot lies in a parked partner's grown outline: Nav2's planner ends the path at
    # the nearest free cell, 0.2 m short, and reports arrival.
    h = harness_factory()
    h.robot.arrival_offset = 0.2
    handle = h.send_rescue(1.0, 0.0)
    assert wait_for(lambda: holding(h), 10.0)
    assert h.robot.nav_goals == 1
    assert h.robot.straight_distances == [pytest.approx(-0.2)]
    handle.cancel_goal_async()
    h.result(handle)


def test_missing_scan_reports_sensor_fault(harness_factory):
    h = harness_factory()
    h.robot.scan_enabled = False
    assert wait_for(lambda: any(f.code == SystemFault.CODE_SENSOR_UNAVAILABLE
                                for f in h.states[-1].faults), 3.0)


def test_disabling_competition_state_requires_development():
    rclpy.init()
    try:
        with pytest.raises(ValueError):
            RobotAgent(parameter_overrides=[
                Parameter('run_mode', value='rehearsal'),
                Parameter('require_competition_state', value=False),
                Parameter('config_dir', value=_config_dir())])
    finally:
        rclpy.shutdown()


def test_escape_move_empties_the_turning_zone():
    # Midterm arena, start of Task 2B: robot_1 parked beside robot_2 after C1 (2026-11-28
    # production run). robot_2's outline grown by peer_footprints' 0.08 m, the wall W2
    # 0.375 m to the right and the C1 stand ahead, all in robot_1's base_footprint.
    me, partner = (3.825, 1.523, -1.864), (4.437, 1.482, -1.033)

    def local(px, py):
        dx, dy = px - me[0], py - me[1]
        return (dx * math.cos(me[2]) + dy * math.sin(me[2]),
                -dx * math.sin(me[2]) + dy * math.cos(me[2]))

    front, rear, half = 0.195, -0.395, 0.255
    corners = [(front, half), (rear, half), (rear, -half), (front, -half)]
    outline = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        steps = math.ceil(math.hypot(bx - ax, by - ay) / 0.05)
        outline += [(ax + (bx - ax) * k / steps, ay + (by - ay) * k / steps)
                    for k in range(steps)]
    c, s = math.cos(partner[2]), math.sin(partner[2])
    points = [local(partner[0] + x * c - y * s, partner[1] + x * s + y * c)
              for x, y in outline]
    points += [local(3.45, y / 100) for y in range(0, 281)] + [local(4.1, 1.0)]
    assert escape_direction(points) == 1
    # 0.15 m would leave two partner points in the turning zone; the turn stops again.
    assert escape_move(points) == pytest.approx(0.25)
    # A point at the zone's rear corner is cleared by the shortest step already.
    assert escape_move(obstacle(-0.36, 0.22)) == pytest.approx(0.15)
    # A face along the side stays in the zone: the shortest step, as before.
    side = [(x / 100, 0.21) for x in range(-100, 100, 2)]
    assert escape_move(side) == pytest.approx(0.15) or escape_move(side) == pytest.approx(-0.15)
    # A longer step that would run into a point ahead is not taken.
    assert escape_move(obstacle(-0.36, 0.20) + obstacle(0.40, 0.0)) == pytest.approx(0.15)
    assert escape_move(obstacle(-0.40, 0.0) + obstacle(0.20, 0.0)) == 0.0
    assert escape_move([]) == 0.0


def test_escape_backs_out_far_enough_to_turn():
    # Wedged facing a wall 0.27 m ahead, a side wall 0.45 m to the right (a corner of the
    # start area). The turning polygon is already empty, but a turn on the spot sweeps the
    # wall ahead until the robot has backed up 0.25 m, not just 0.15 m.
    wall = [(0.27, y / 100) for y in range(-100, 101, 5)]
    side = [(x / 100, -0.45) for x in range(-100, 27, 5)]
    assert escape_direction(wall + side) == -1
    assert escape_move(wall + side) == pytest.approx(-0.25)
    # A wall behind leaves only 0.15 m: the shortest step that empties the turning polygon.
    behind = [(-0.52, y / 100) for y in range(-100, 101, 5)]
    assert escape_move(wall + side + behind) == pytest.approx(-0.15)
    # Without a spot to turn in either way, the old choice: away from the nearest point.
    along = [(x / 100, 0.21) for x in range(-100, 100, 2)]
    assert abs(escape_move(along)) == pytest.approx(0.15)


def test_navigation_backs_out_when_nav2_cannot_turn(harness_factory):
    # Wedged with a wall 0.30 m ahead (peer_footprints stand in for the scan here): no
    # collision-monitor stop, but Nav2's controller refuses every turn (PATIENCE_EXCEEDED).
    # One straight move back out, then Nav2 reaches the goal.
    h = harness_factory()
    h.robot.peer_points = [(0.30, y / 100) for y in range(-40, 41, 5)]
    h.robot.behaviour, h.robot.error_code = 'fail', 104

    def released():
        h.robot.peer_points, h.robot.behaviour = [], 'succeed'

    h.robot.on_straight = released
    outcome = h.result(h.send(1.0, 0.0))
    assert h.robot.straight_distances and h.robot.straight_distances[0] < 0
    assert outcome.result.terminal_state == Result.TERMINAL_SUCCEEDED


def test_rescue_drives_out_when_held_by_the_collision_monitor(harness_factory):
    # A partner's grown outline (peer_footprints, not the scan) at the rear left keeps
    # the collision monitor stopping Nav2; the robot backs away from it forward, by the
    # step that empties the turning zone, then Nav2 reaches the rescue pose. It drives
    # on cmd_vel_nav itself: DriveOnHeading would refuse on the costmap (the outline
    # under the footprint's edge) however often the costmap is cleared.
    h = harness_factory(blocked_after_s=0.5)
    h.robot.peer_points = [(-0.30 + k * 0.05, 0.20) for k in range(4)]   # x -0.30..-0.15
    h.robot.behaviour, h.robot.collision_stop = 'hang', True
    h.robot.straight_refusals, h.robot.clear_costmap_keeps_refusing = 1, True

    def released():
        h.robot.collision_stop, h.robot.peer_points = False, []
        h.robot.behaviour = 'succeed'

    h.robot.on_straight = released
    handle = h.send_rescue(1.0, 0.5)
    assert wait_for(lambda: holding(h), 15.0)
    assert h.robot.straight_distances == [pytest.approx(0.25, abs=0.02)]
    assert h.robot.straight_goals == 0 and h.robot.last_command == 0.0
    handle.cancel_goal_async()
    assert h.result(handle).status == GoalStatus.STATUS_CANCELED


def test_rescue_drive_out_held_by_the_collision_monitor_is_blocked(harness_factory):
    # The monitor stops the move out as well (cmd_vel_nav moves nothing): the rescue
    # ends blocked, and the drive out stops commanding.
    h = harness_factory(blocked_after_s=0.5)
    h.robot.peer_points = [(-0.30, 0.20), (-0.25, 0.20)]
    h.robot.behaviour, h.robot.collision_stop = 'hang', True
    h.robot.drive_held = True
    outcome = h.result(h.send_rescue(1.0, 0.5))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_BLOCKED
    assert h.robot.straight_distances == [] and h.robot.last_command == 0.0


def test_rescue_blocked_twice_is_reported(harness_factory):
    h = harness_factory(blocked_after_s=0.5)
    h.robot.peer_points = [(-0.30, 0.20), (-0.25, 0.20)]
    h.robot.behaviour, h.robot.collision_stop = 'hang', True
    outcome = h.result(h.send_rescue(1.0, 0.5))
    assert outcome.result.terminal_state == RescueResult.TERMINAL_BLOCKED
    assert outcome.result.reason.code == TaskReason.NAVIGATION_FAILED
    assert len(h.robot.straight_distances) == 1      # one escape, then it gives up


def test_rescue_held_again_within_the_arrival_tolerance_holds_there(harness_factory):
    # After the one escape the robot reaches the slot, but the collision monitor stops
    # Nav2 again 4 cm short (a stand or peer beside the slot): it is parked, so it holds
    # instead of reporting the rescue as blocked.
    h = harness_factory(blocked_after_s=0.5)
    h.robot.peer_points = [(-0.30, 0.20), (-0.25, 0.20)]
    h.robot.behaviour, h.robot.collision_stop = 'hang', True

    def near_the_slot():
        h.robot.pose = [0.96, 0.5, 0.0]
        h.robot.peer_points = []

    h.robot.on_straight = near_the_slot
    handle = h.send_rescue(1.0, 0.5)
    assert wait_for(lambda: holding(h), 15.0)
    assert len(h.robot.straight_distances) == 1
    handle.cancel_goal_async()
    assert h.result(handle).status == GoalStatus.STATUS_CANCELED


def obstacle(x, y):
    """Return an obstacle as the scan sees it: several points (StopZone min_points 4)."""
    return [(x + dx, y + dy) for dx in (-0.005, 0.005) for dy in (-0.005, 0.005)]


def test_escape_drives_away_from_the_obstacle_holding_the_robot():
    # Obstacle at the rear left corner, as after a turn swung the rear towards it.
    assert escape_direction(obstacle(-0.33, 0.20)) == 1
    # Obstacle just ahead: back up.
    assert escape_direction(obstacle(0.14, 0.0)) == -1
    # The way away from the nearest point (beside the rear half) is blocked further on:
    # take the other way. A point right behind would block backing up as well.
    assert escape_direction(obstacle(-0.25, 0.24) + obstacle(0.25, 0.0)) == -1
    assert escape_direction(obstacle(-0.33, 0.10) + obstacle(0.25, 0.0)) == 0
    # A face along the robot's side, inside the turning zone, blocks no straight move.
    side = [(x / 100, 0.21) for x in range(-30, 12, 2)]
    assert escape_direction(side) != 0
    # Closer than the straight zone's side margin: no straight move is allowed at all.
    assert escape_direction(obstacle(-0.2, 0.185)) == 0
    # Boxed in front and back, or no scan points: no escape move.
    assert escape_direction(obstacle(-0.40, 0.0) + obstacle(0.20, 0.0)) == 0
    assert escape_direction([]) == 0
    # Points beside the path do not block it.
    assert escape_direction(obstacle(-0.33, 0.20) + obstacle(0.25, 0.5)) == 1
    # Fewer points than the StopZone needs do not block a straight move either.
    assert escape_direction([(-0.2, 0.185), (0.0, 0.185), (0.1, -0.185)]) != 0
