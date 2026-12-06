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
Robot agent: the robot's interface to the edge.

Publishes RobotState (10 Hz) and RobotPhaseAck (2 Hz) and serves
execute_navigation_goal and execute_rescue_task (reach and hold)
on top of Nav2's navigate_to_pose. The robot never times a dwell or decides
that a rescue is complete: the edge rescue_verifier does, and the coordinator
then cancels the action to release the robot. The edge never
calls Nav2 directly. To end a goal the agent cancels Nav2 and relies on
safety_watchdog (ADR-0003) to output zero, then confirms the stop from
odometry before returning a result. It publishes velocities only for the
short straight move out of a collision-monitor stop, on cmd_vel_nav ahead of
the velocity smoother, collision monitor and watchdog.
"""

from dataclasses import dataclass
import math
import threading
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMsg
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from edgeai_common.config import load_runtime_contract
from edgeai_common.frames import frame, validate_robot_id
from edgeai_common.qos import qos_from_contract
from edgeai_robot_interfaces.action import ExecuteNavigationGoal, ExecuteRescueTask
from edgeai_robot_interfaces.msg import (
    CompetitionState,
    EmergencyStop,
    RobotPhaseAck,
    RobotState,
    SystemFault,
    TaskReason,
)
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import (BackUp, ComputePathToPose, DriveOnHeading, FollowPath,
                              NavigateToPose, Spin)
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

MOTION_PHASES = (CompetitionState.PHASE_TASK1, CompetitionState.PHASE_TASK2A,
                 CompetitionState.PHASE_TASK2B)
NavResult = ExecuteNavigationGoal.Result
RescueResult = ExecuteRescueTask.Result
# Terminal states shared by both actions have the same values.
assert (NavResult.TERMINAL_FAILED, NavResult.TERMINAL_CANCELLED, NavResult.TERMINAL_BLOCKED) == \
    (RescueResult.TERMINAL_FAILED, RescueResult.TERMINAL_CANCELLED, RescueResult.TERMINAL_BLOCKED)
# Hysteresis beyond the arrival tolerance before a holding robot re-approaches.
REAPPROACH_MARGIN_M = 0.03
# Slack beyond a navigation goal's tolerance once Nav2 itself reported arrival: resending
# a goal only millimetres away makes Nav2 turn the robot on the spot, which next to a wall
# trips the collision monitor.
NAV_ARRIVAL_MARGIN_M = 0.03
# Largest shift of the aim point from the slot when a straight entry is retried, and the
# shortest entry worth backing out of (a shorter one cannot be re-aimed from roomier space).
AIM_CORRECTION_MAX_M = 0.20
MIN_BACK_OUT_M = 0.05
# In-place alignment turns before a straight entry. The pose read before a turn can be
# stale, so one turn may over- or undershoot; handing the entry to Nav2 instead drives
# into the slot along a curve and parks the robot askew.
ALIGN_ATTEMPTS = 3
# Escape from a collision-monitor stop: the StopZone is fixed to the robot, so an obstacle
# inside it (e.g. after a turn on the spot swung the long rear towards it) stops every
# motion and Nav2 keeps trying to turn. With direction-dependent zones (velocity_polygon,
# nav2_sim.yaml) a straight move away from the obstacle is allowed: drive ESCAPE_M forward
# or back, whichever leads away from the nearest point, then let Nav2 plan again.
# Footprint of base_footprint as in nav2_sim.yaml; the straight-motion zone around it.
FOOTPRINT_REAR_X, FOOTPRINT_FRONT_X, FOOTPRINT_HALF_WIDTH = -0.315, 0.115, 0.175
ZONE_MARGIN_M, ZONE_SIDE_MARGIN_M = 0.05, 0.02
ESCAPE_M = 0.15
# The StopZone's turning polygon (nav2_sim.yaml, velocity_polygons.turning). A 0.15 m move
# can leave an obstacle at its edge, so the next turn on the spot stops again: try the
# longer steps until the polygon is empty (a parked partner beside the robot, seen
# through peer_footprints, needed 0.25 m in the midterm arena).
TURN_ZONE_REAR_X, TURN_ZONE_FRONT_X, TURN_ZONE_HALF_WIDTH = -0.365, 0.165, 0.225
ESCAPE_STEPS_M = (ESCAPE_M, 0.25, 0.35)
# The StopZone stops only for this many points in a polygon (nav2_sim.yaml min_points). The
# scan gives many points per obstacle, but peer outlines come every 0.05 m: three of them
# beside the body do not stop a straight move and must not rule it out here either.
ZONE_MIN_POINTS = 4
# peer_footprints older than this are not used for an escape.
PEER_POINTS_MAX_AGE_S = 1.0
# Turning on the spot sweeps a circle through the turning polygon's far corners: a robot
# faces its rescue zone's heading only when no obstacle point lies inside it.
SPIN_CLEAR_RADIUS_M = math.hypot(TURN_ZONE_REAR_X, TURN_ZONE_HALF_WIDTH)
FACE_MIN_TURN_RAD = 0.2
# After clearing the local costmap: several scan and peer_footprints updates (10 Hz) and a
# costmap update mark the current obstacles again before the next move is checked.
COSTMAP_REMARK_S = 1.0
# Navigation timeouts count ROS time (simulation time in simulation, where a loaded machine
# runs slower than real time). A stalled clock still times out after this many times the
# limit in wall time.
WALL_TIMEOUT_FACTOR = 4.0

# Nav2 error codes that mean the robot could not make progress along a valid path.
BLOCKED_ERROR_CODES = (FollowPath.Result.PATIENCE_EXCEEDED,
                       FollowPath.Result.FAILED_TO_MAKE_PROGRESS,
                       FollowPath.Result.NO_VALID_CONTROL)


# --------------------------------------------------------------- pure logic

def normalize_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def duration_seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def covariance_ok(covariance, max_xy_std, max_yaw_std):
    """Return True when the x, y and yaw standard deviations are within limits."""
    # bool(): ROS covariance arrays are numpy arrays, and a numpy.bool_ assigned to a
    # message bool field aborts the process in the generated C conversion.
    return bool(covariance[0] <= max_xy_std ** 2 and covariance[7] <= max_xy_std ** 2 and
                covariance[35] <= max_yaw_std ** 2)


def map_nav2_failure(status, error_code, error_msg=''):
    """Map a failed navigate_to_pose outcome to (terminal_state, reason_code, detail)."""
    if error_code in BLOCKED_ERROR_CODES:
        return NavResult.TERMINAL_BLOCKED, TaskReason.NAVIGATION_FAILED, \
            f'blocked: Nav2 error {error_code} {error_msg}'.strip()
    if error_code == ComputePathToPose.Result.TIMEOUT:
        return NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_TIMEOUT, \
            f'planner timeout: Nav2 error {error_code}'
    return NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED, \
        f'Nav2 status {status} error {error_code} {error_msg}'.strip()


def within_tolerance(pose_xy_yaw, goal_xy_yaw, xy_tolerance, yaw_tolerance):
    """Check the final pose; a yaw tolerance of 0 means the heading is ignored."""
    x, y, yaw = pose_xy_yaw
    gx, gy, gyaw = goal_xy_yaw
    if math.hypot(gx - x, gy - y) > xy_tolerance:
        return False
    return yaw_tolerance <= 0.0 or abs(normalize_angle(gyaw - yaw)) <= yaw_tolerance


def arrived_anyway(end):
    """Return True for a navigation end after which the robot may still stand at its goal."""
    return (end.terminal_state in (NavResult.TERMINAL_BLOCKED, NavResult.TERMINAL_FAILED)
            and end.code in (TaskReason.NAVIGATION_FAILED, TaskReason.NAVIGATION_TIMEOUT))


@dataclass
class ModeInputs:
    estop_active: bool
    motion_allowed: bool
    fatal_fault: bool
    active_kind: str | None   # None, 'navigation' or 'rescue'
    holding: bool
    exploring: bool


def straight_line_move(pose_xy_yaw, target_xy, max_distance, max_lateral):
    """Signed distance along the heading that reaches the target, or None if a turn is needed."""
    dx, dy = target_xy[0] - pose_xy_yaw[0], target_xy[1] - pose_xy_yaw[1]
    yaw = pose_xy_yaw[2]
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    lateral = -dx * math.sin(yaw) + dy * math.cos(yaw)
    if abs(along) > max_distance or abs(lateral) > max_lateral:
        return None
    return along


def alignment_turn(pose_xy_yaw, target_xy, max_distance, max_turn):
    """
    Small in-place turn that points the front (target ahead) or rear (behind) at it.

    The approach heading is only within Nav2's yaw tolerance, so a slot entered
    straight from its approach (forward or in reverse) can lie too far sideways for
    the straight move; this turn happens at the roomy approach, not next to the slot.
    Returns None when the target is too far or the turn larger than max_turn.
    """
    dx, dy = target_xy[0] - pose_xy_yaw[0], target_xy[1] - pose_xy_yaw[1]
    yaw = pose_xy_yaw[2]
    if math.hypot(dx, dy) > max_distance:
        return None
    ahead = dx * math.cos(yaw) + dy * math.sin(yaw) >= 0.0
    turn = (math.atan2(dy, dx) if ahead else math.atan2(-dy, -dx)) - yaw
    turn = math.atan2(math.sin(turn), math.cos(turn))
    return turn if abs(turn) <= max_turn else None


def travelled_along(start_xy, pose_xy_yaw):
    """Signed distance driven along the current heading since start_xy (negative: reversed)."""
    dx, dy = pose_xy_yaw[0] - start_xy[0], pose_xy_yaw[1] - start_xy[1]
    return dx * math.cos(pose_xy_yaw[2]) + dy * math.sin(pose_xy_yaw[2])


def compensated_aim(target_xy, aim_xy, end_xy, max_shift):
    """
    Aim point for the next straight entry: the last aim moved against its miss.

    A straight move holds the odometry heading, so it drifts the same way every time
    (about 4 degrees in the midterm C1 corridor); aiming beside the slot by the last
    miss cancels it. The total shift from the slot is capped at max_shift.
    """
    x = aim_xy[0] + target_xy[0] - end_xy[0]
    y = aim_xy[1] + target_xy[1] - end_xy[1]
    shift = math.hypot(x - target_xy[0], y - target_xy[1])
    if shift > max_shift:
        scale = max_shift / shift
        x = target_xy[0] + (x - target_xy[0]) * scale
        y = target_xy[1] + (y - target_xy[1]) * scale
    return (x, y)


def straight_clear(points, sign, distance):
    """Return True if the straight-motion zone and the strip it sweeps would not stop it."""
    width = FOOTPRINT_HALF_WIDTH + ZONE_SIDE_MARGIN_M
    reach = distance + ZONE_MARGIN_M
    low = FOOTPRINT_REAR_X - (reach if sign < 0 else 0.0)
    high = FOOTPRINT_FRONT_X + (reach if sign > 0 else 0.0)
    return sum(low <= x <= high and abs(y) <= width for x, y in points) < ZONE_MIN_POINTS


def escape_direction(points, distance=ESCAPE_M):
    """
    Return +1 to drive forward, -1 to back up, 0 if neither way is clear.

    points: obstacle points (x, y) in base_footprint. The robot moves away from the point
    nearest to its footprint, or the other way if that path is not clear.
    """
    def gap(point):
        dx = max(FOOTPRINT_REAR_X - point[0], 0.0, point[0] - FOOTPRINT_FRONT_X)
        return math.hypot(dx, max(abs(point[1]) - FOOTPRINT_HALF_WIDTH, 0.0))

    if not points:
        return 0
    nearest = min(points, key=gap)
    away = 1 if nearest[0] < (FOOTPRINT_REAR_X + FOOTPRINT_FRONT_X) / 2 else -1
    return next((sign for sign in (away, -away) if straight_clear(points, sign, distance)), 0)


def turn_zone_clear(points, shift=0.0):
    """Return True if no point is in the turning polygon after a straight move of shift m."""
    return not any(TURN_ZONE_REAR_X <= x - shift <= TURN_ZONE_FRONT_X
                   and abs(y) <= TURN_ZONE_HALF_WIDTH for x, y in points)


def spin_clear(points, shift=0.0):
    """Return True if a turn on the spot after a straight move of shift m sweeps no point."""
    return all(math.hypot(x - shift, y) > SPIN_CLEAR_RADIUS_M for x, y in points)


def escape_move(points, steps=ESCAPE_STEPS_M):
    """
    Signed straight move in metres out of a stop or a blocked turn, or 0.0.

    The shortest step, away from escape_direction's side first, after which neither the
    turning polygon (collision monitor) nor the circle a turn on the spot sweeps (Nav2's
    controller refuses such a turn) holds a point. Failing that, the shortest step in
    escape_direction that empties the turning polygon, else its shortest step: driving
    away from the nearest point alone once took a robot forward into a corner where it
    could not turn at all (practice arena, start of Task 2A).
    """
    sign = escape_direction(points, steps[0])
    if sign == 0:
        return 0.0
    moves = []
    for direction in (sign, -sign):
        for step in steps:
            if not straight_clear(points, direction, step):
                break
            moves.append(direction * step)
    for move in moves:
        if turn_zone_clear(points, move) and spin_clear(points, move):
            return move
    for move in moves:
        if move * sign > 0 and turn_zone_clear(points, move):
            return move
    return sign * steps[0]


def select_mode(inputs: ModeInputs):
    """RobotState.mode by priority (see the interface documentation)."""
    if inputs.estop_active:
        return RobotState.MODE_ESTOP
    if not inputs.motion_allowed:
        return RobotState.MODE_SAFE
    if inputs.fatal_fault:
        return RobotState.MODE_ERROR
    if inputs.active_kind == 'rescue' and inputs.holding:
        return RobotState.MODE_HOLDING
    if inputs.active_kind == 'navigation' and inputs.exploring:
        return RobotState.MODE_EXPLORING
    if inputs.active_kind is not None:
        return RobotState.MODE_NAVIGATING
    return RobotState.MODE_STANDBY


class _GoalEnd(Exception):
    """Ends an execute loop with a terminal state and reason."""

    def __init__(self, terminal_state, code, detail):
        super().__init__(detail)
        self.terminal_state = terminal_state
        self.code = code
        self.detail = detail


# --------------------------------------------------------------------- node

class RobotAgent(Node):
    """Robot-side agent serving the shared robot interfaces."""

    def __init__(self, **kwargs):
        super().__init__('robot_agent', **kwargs)
        p = self.declare_parameter
        self.robot_id = validate_robot_id(p('robot_id', 'robot_1').value)
        self.run_mode = p('run_mode', 'development').value
        self.require_state = p('require_competition_state', True).value
        self.localization_mode = p('localization_mode', 'amcl').value
        config_dir = p('config_dir', '').value or None
        # Limits for "still localized", not for relocalization convergence (plan 3-02
        # uses 0.10 m). AMCL reports its particle spread: in simulation it grew to about
        # 0.31 m / 0.33 rad during a 4.7 m drive while the true error stayed near 0.1 m.
        self.max_xy_std = float(p('localized_max_xy_std_m', 0.5).value)
        self.max_yaw_std = float(p('localized_max_yaw_std_rad', 0.6).value)
        self.slam_variance = float(p('slam_pose_variance', 0.0025).value)
        self.tf_stale_s = float(p('tf_stale_s', 0.5).value)
        self.sensor_timeout_s = float(p('sensor_timeout_s', 1.0).value)
        self.default_xy_tolerance = float(p('default_xy_tolerance_m', 0.10).value)
        self.blocked_after_s = float(p('blocked_after_s', 5.0).value)
        self.stop_linear_eps = float(p('stop_linear_eps_mps', 0.01).value)
        self.stop_angular_eps = float(p('stop_angular_eps_radps', 0.02).value)
        # Rescue completion does not depend on orientation (rule 3.3): approach with the
        # heading of travel so Nav2 does not spend time turning to the zone's yaw.
        self.rescue_ignore_orientation = p('rescue_ignore_orientation', True).value
        # A robot pushed along its heading drives straight back with the Nav2 BackUp or
        # DriveOnHeading behavior: turning on the spot to face the target can swing the
        # long rear overhang into a nearby wall and trip the collision monitor.
        # rescue_straight_max_m should cover the approach -> slot legs plus the approach
        # tolerance, so robots enter slots straight instead of being turned next to walls.
        self.straight_max_m = float(p('rescue_straight_max_m', 0.6).value)
        # Largest in-place turn that lines the robot up with the slot before that move.
        self.align_max_turn = float(p('rescue_align_max_turn_rad', 0.6).value)
        self.straight_speed = float(p('rescue_straight_speed_mps', 0.08).value)
        # A straight entry that ends outside the tolerance backs out along its own line
        # and is retried with the miss compensated, instead of letting Nav2 turn the
        # robot next to the slot, where a wall or a parked peer may leave no room to turn.
        self.straight_retries = int(p('rescue_straight_retries', 2).value)

        if not self.require_state and self.run_mode != 'development':
            raise ValueError('require_competition_state:=false is only allowed in development')
        if self.localization_mode not in ('amcl', 'slam'):
            raise ValueError(f'localization_mode must be amcl or slam, not '
                             f'{self.localization_mode!r}')

        contract = load_runtime_contract(config_dir)
        timeouts = contract['timeouts_s']
        rates = contract['rates_hz']
        self.edge_timeout_s = float(timeouts['edge_connection'])
        self.navigation_default_s = float(timeouts['navigation_default'])
        self.safe_stop_ack_s = float(timeouts['safe_stop_ack'])
        self.tf_lookup_s = float(timeouts['tf_lookup'])

        self.lock = threading.RLock()
        self.competition = None
        self.last_state_time = None
        self.estop_generation = None
        self.estop_active = False
        self.active_goal = None          # (kind, id, purpose)
        self.abort_request = None        # (reason code, detail)
        self.amcl_covariance = None
        self.odom_twist = (0.0, 0.0)
        self.last_odom_time = None
        self.last_scan_time = None
        self.last_scan = None
        self.last_peers = None              # (receipt time, points in base_footprint)
        self.navigation_available = False
        self.collision_stop_since = None
        self.collision_stop_seen = None     # last time the StopZone stopped the robot
        self.command_timeout_fault = False
        self.relocalize_failed = False
        self.holding = False
        self.started = time.monotonic()
        self.clock_starts = {}           # wall start of a timed step -> ROS time then
        self.pose = None                 # (x, y, yaw, stamp_seconds)
        self.nav_distance_remaining = 0.0

        group = ReentrantCallbackGroup()
        control_qos = qos_from_contract(contract, 'control_state')
        self.create_subscription(CompetitionState, '/competition/state', self._on_state,
                                 control_qos, callback_group=group)
        self.create_subscription(EmergencyStop, '/competition/estop', self._on_estop,
                                 control_qos, callback_group=group)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10, callback_group=group)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data,
                                 callback_group=group)
        # The collision monitor also stops for the other robots' grown outlines
        # (peer_footprints); an escape that only looked at the scan would miss them.
        self.create_subscription(PointCloud2, 'peer_footprints', self._on_peers, 10,
                                 callback_group=group)
        # Transient local like AMCL's publisher: AMCL publishes only while converging (a
        # parked robot then stands still), and a late DDS match would otherwise miss the
        # only poses and leave the robot "not localized" (midterm TASK2A, robot_2).
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=group)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 self._on_collision_state, 10, callback_group=group)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10,
                                 callback_group=group)
        self.rescue_server = ActionServer(
            self, ExecuteRescueTask, 'execute_rescue_task',
            execute_callback=self._execute_rescue,
            goal_callback=self._accept_rescue,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        robot_qos = qos_from_contract(contract, 'robot_state')
        self.state_pub = self.create_publisher(RobotState, 'state', robot_qos)
        self.ack_pub = self.create_publisher(RobotPhaseAck, 'phase_ack', robot_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                       callback_group=group)
        self.backup_client = ActionClient(self, BackUp, 'backup', callback_group=group)
        self.spin_client = ActionClient(self, Spin, 'spin', callback_group=group)
        self.drive_client = ActionClient(self, DriveOnHeading, 'drive_on_heading',
                                         callback_group=group)
        # The move out of a collision-monitor stop is driven here (_drive_out), into the
        # velocity chain ahead of the smoother, collision monitor and watchdog (ADR-0003).
        self.drive_out_pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.nav_active_client = self.create_client(
            Trigger, 'lifecycle_manager_navigation/is_active', callback_group=group)
        self.clear_local_client = self.create_client(
            ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap',
            callback_group=group)
        self.nav_server = ActionServer(
            self, ExecuteNavigationGoal, 'execute_navigation_goal',
            execute_callback=self._execute_navigation,
            goal_callback=self._accept_navigation,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)

        # Output timers run one at a time: overlapping callbacks would publish on the
        # same publisher from several threads at once, which aborts the process.
        timers = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0 / rates['robot_state'], self._publish_state, callback_group=timers)
        self.create_timer(1.0 / rates['robot_phase_ack_until_accepted'], self._publish_ack,
                          callback_group=timers)
        self.create_timer(1.0, self._poll_navigation, callback_group=timers)
        self.get_logger().info(f'{self.robot_id} robot_agent ready ({self.localization_mode})')

    # ------------------------------------------------------------- inputs
    def _on_state(self, msg):
        with self.lock:
            previous = self.competition
            self.competition = msg
            self.last_state_time = time.monotonic()
            changed = previous is None or previous.phase_sequence != msg.phase_sequence
            if changed and self.active_goal and msg.phase not in MOTION_PHASES:
                self.abort_request = (TaskReason.PHASE_CHANGED, f'phase changed to {msg.phase}')

    def _on_estop(self, msg):
        with self.lock:
            if self.estop_generation is not None and msg.generation <= self.estop_generation:
                return
            self.estop_generation = msg.generation
            self.estop_active = msg.active
            if msg.active and self.active_goal:
                self.abort_request = (TaskReason.SAFETY_STOP, f'emergency stop: {msg.reason}')

    def _on_odom(self, msg):
        self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.last_odom_time = time.monotonic()

    def _on_scan(self, msg):
        self.last_scan_time = time.monotonic()
        self.last_scan = msg

    def _on_peers(self, msg):
        if msg.header.frame_id != frame(self.robot_id, 'base_footprint'):
            return
        points = [(float(x), float(y)) for x, y in point_cloud2.read_points(
            msg, field_names=('x', 'y'), skip_nans=True)]
        self.last_peers = (time.monotonic(), points)

    def _on_amcl(self, msg):
        self.amcl_covariance = [float(v) for v in msg.pose.covariance]

    def _on_collision_state(self, msg):
        if msg.action_type == CollisionMonitorState.STOP:
            self.collision_stop_seen = time.monotonic()
            if self.collision_stop_since is None:
                self.collision_stop_since = self.collision_stop_seen
        else:
            self.collision_stop_since = None

    def _on_diagnostics(self, msg):
        for status in msg.status:
            if status.name == f'{self.robot_id}/localization':
                self.relocalize_failed = status.level == DiagnosticStatus.ERROR

    def _poll_navigation(self):
        if not self.nav_active_client.service_is_ready():
            self.navigation_available = False
            return
        future = self.nav_active_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_navigation_active)

    def _on_navigation_active(self, future):
        try:
            self.navigation_available = bool(future.result().success)
        except Exception:  # noqa: BLE001 - a failed call simply means unavailable
            self.navigation_available = False

    # ------------------------------------------------------------ derived
    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _goal_start(self):
        """Wall time a timed step starts at; its ROS time is kept for the timeout."""
        start = time.monotonic()
        self.clock_starts[start] = self._now_s()
        while len(self.clock_starts) > 16:
            del self.clock_starts[next(iter(self.clock_starts))]
        return start

    def _spent(self, start, elapsed):
        """ROS seconds since start, or wall seconds when no usable clock reading exists."""
        clock_start = self.clock_starts.get(start, 0.0)
        now = self._now_s()
        if clock_start <= 0.0 or now < clock_start:
            return elapsed          # no /clock yet when it started, or the clock went back
        return max(now - clock_start, elapsed / WALL_TIMEOUT_FACTOR)

    def _update_pose(self, wait=True):
        """Refresh the map pose from TF; timers pass wait=False and never block."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', frame(self.robot_id, 'base_footprint'), Time(),
                timeout=Duration(seconds=self.tf_lookup_s if wait else 0.0))
        except TransformException as error:
            if self.pose is not None:
                self.get_logger().warning(f'map -> base_footprint lookup failed: {error}',
                                          throttle_duration_sec=5.0)
            return
        tr = t.transform
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        self.pose = (tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation), stamp)

    def _tf_fresh(self):
        return self.pose is not None and self._now_s() - self.pose[3] <= self.tf_stale_s

    def _localization_ok(self):
        # AMCL publishes amcl_pose only while active. Once it does (always in amcl mode,
        # after the SLAM -> AMCL handover in slam mode) its covariance decides.
        if self.amcl_covariance is not None:
            return covariance_ok(self.amcl_covariance, self.max_xy_std, self.max_yaw_std)
        return self.localization_mode == 'slam'

    def _localized(self):
        return bool(self._tf_fresh() and self._localization_ok())

    def _edge_connected(self):
        return (self.last_state_time is not None and
                time.monotonic() - self.last_state_time <= self.edge_timeout_s)

    def _motion_allowed(self):
        if self.estop_active:
            return False
        if not self.require_state:
            return True
        return (self.competition is not None and self.competition.phase in MOTION_PHASES and
                self._edge_connected())

    def _sensor_ok(self):
        if self.last_scan_time is None:
            return time.monotonic() - self.started < 5.0
        return time.monotonic() - self.last_scan_time <= self.sensor_timeout_s

    def _stopped(self):
        linear, angular = self.odom_twist
        return bool(abs(linear) <= self.stop_linear_eps and
                    abs(angular) <= self.stop_angular_eps)

    def _fault(self, code, severity, detail):
        return SystemFault(source=f'{self.robot_id}/robot_agent', code=code,
                           severity=severity, detail=detail)

    def _faults(self):
        faults = []
        if self.pose is not None and not self._tf_fresh():
            faults.append(self._fault(SystemFault.CODE_TF_STALE, SystemFault.SEVERITY_ERROR,
                                      'map -> base_footprint is stale'))
        if self.amcl_covariance is not None and \
                not self._localization_ok():
            faults.append(self._fault(SystemFault.CODE_LOCALIZATION_LOST,
                                      SystemFault.SEVERITY_ERROR,
                                      'AMCL covariance above threshold'))
        if not self.navigation_available:
            faults.append(self._fault(SystemFault.CODE_NAVIGATION_ABORTED,
                                      SystemFault.SEVERITY_WARN, 'Nav2 is not active'))
        if self.command_timeout_fault:
            faults.append(self._fault(SystemFault.CODE_COMMAND_TIMEOUT,
                                      SystemFault.SEVERITY_ERROR,
                                      'robot did not stop within safe_stop_ack'))
        if self.relocalize_failed:
            faults.append(self._fault(SystemFault.CODE_RELOCALIZATION_FAILED,
                                      SystemFault.SEVERITY_ERROR, 'last relocalize failed'))
        if self.estop_active:
            faults.append(self._fault(SystemFault.CODE_ESTOP_ACTIVE, SystemFault.SEVERITY_WARN,
                                      'emergency stop active'))
        if self.require_state and self.last_state_time is not None and \
                not self._edge_connected():
            faults.append(self._fault(SystemFault.CODE_EDGE_CONNECTION_LOST,
                                      SystemFault.SEVERITY_ERROR,
                                      'no CompetitionState heartbeat'))
        if not self._sensor_ok():
            faults.append(self._fault(SystemFault.CODE_SENSOR_UNAVAILABLE,
                                      SystemFault.SEVERITY_ERROR, 'scan: no data'))
        return faults

    # ---------------------------------------------------------- goal checks
    def _rejection(self, run_id, map_id, map_revision, pose_frame):
        if self.active_goal is not None:
            return 'another goal is active; cancel it first'
        if self.require_state:
            if self.competition is None:
                return 'no CompetitionState received'
            if run_id != self.competition.run_id:
                return 'run_id mismatch'
            if (map_id, map_revision) != (self.competition.map_id,
                                          self.competition.map_revision):
                return 'map_id/map_revision mismatch'
        if not self._motion_allowed():
            return 'motion not allowed in the current phase or safety state'
        self._update_pose()
        if not self._localized():
            return 'robot is not localized'
        if not self.navigation_available:
            return 'Nav2 is not active'
        if pose_frame != 'map':
            return 'goal pose must be in the map frame'
        return None

    def _accept_navigation(self, goal):
        with self.lock:
            reason = self._rejection(goal.run_id, goal.map_id, goal.map_revision,
                                     goal.goal_pose.header.frame_id)
            if reason is None:
                self.active_goal = ('navigation', goal.request_id, goal.purpose)
                self.abort_request = None
                return GoalResponse.ACCEPT
        self.get_logger().warn(f'rejected navigation goal {goal.request_id}: {reason}')
        return GoalResponse.REJECT

    # ----------------------------------------------------------- navigation
    def _send_to_nav2(self, pose):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED,
                           'navigate_to_pose server unavailable')
        goal = NavigateToPose.Goal()
        goal.pose = pose
        handle = self._send_goal(self.nav_client, goal, self._on_nav_feedback)
        if handle is None:
            raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED,
                           'Nav2 rejected the goal')
        return handle

    @staticmethod
    def _send_goal(client, goal, feedback_callback=None):
        """Send a goal and return its handle, or None when it is not accepted in time."""
        future = client.send_goal_async(goal, feedback_callback=feedback_callback)
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        handle = future.result() if future.done() else None
        return handle if handle is not None and handle.accepted else None

    def _on_nav_feedback(self, feedback_msg):
        self.nav_distance_remaining = feedback_msg.feedback.distance_remaining

    def _check_goal(self, goal_handle, start, timeout, cancel_reason):
        """Raise _GoalEnd on cancel, interrupts, timeout or blocking; else return elapsed s."""
        if goal_handle.is_cancel_requested:
            raise _GoalEnd(NavResult.TERMINAL_CANCELLED, cancel_reason(), 'cancel requested')
        with self.lock:
            request = self.abort_request
        if request is not None:
            raise _GoalEnd(NavResult.TERMINAL_CANCELLED, request[0], request[1])
        self._update_pose()
        if not self._localized():
            raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.LOCALIZATION_LOST,
                           'localization lost during navigation')
        elapsed = time.monotonic() - start
        if self._spent(start, elapsed) > timeout:
            raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_TIMEOUT,
                           f'navigation timeout after {timeout:.0f} s')
        # The collision monitor reports state changes only, so a stop that began
        # before this goal is timed from the goal's start.
        stop_since = self.collision_stop_since
        if stop_since is not None and \
                time.monotonic() - max(stop_since, start) > self.blocked_after_s:
            raise _GoalEnd(NavResult.TERMINAL_BLOCKED, TaskReason.NAVIGATION_FAILED,
                           'blocked: collision monitor stopped the robot')
        return elapsed

    def _follow(self, goal_handle, nav_handle, start, timeout, cancel_reason, feedback):
        """Wait for Nav2 while handling cancel, interrupts, timeout and blocking."""
        result_future = nav_handle.get_result_async()
        last_feedback = 0.0
        while not result_future.done():
            elapsed = self._check_goal(goal_handle, start, timeout, cancel_reason)
            if elapsed - last_feedback >= 0.5:
                last_feedback = elapsed
                feedback(elapsed)
            time.sleep(0.05)
        return result_future.result()

    def _cancel_nav2(self, nav_handle):
        if nav_handle is None:
            return
        future = nav_handle.cancel_goal_async()
        end = time.monotonic() + self.safe_stop_ack_s
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)

    def _wait_stopped(self):
        """Wait until odometry reports standstill; return False after safe_stop_ack."""
        end = time.monotonic() + self.safe_stop_ack_s
        while time.monotonic() < end:
            if self._stopped():
                return True
            time.sleep(0.05)
        return self._stopped()

    def _execute_navigation(self, goal_handle):
        goal = goal_handle.request
        xy_tolerance = goal.xy_tolerance_m if goal.xy_tolerance_m > 0.0 else \
            self.default_xy_tolerance
        timeout = duration_seconds(goal.timeout) or self.navigation_default_s
        target = (goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y,
                  yaw_from_quaternion(goal.goal_pose.pose.orientation))
        start = self._goal_start()
        self.nav_distance_remaining = 0.0
        nav_handle = None
        escaped = False
        try:
            for attempt in (1, 2):
                nav_handle = self._send_to_nav2(goal.goal_pose)
                try:
                    outcome = self._follow(
                        goal_handle, nav_handle, start, timeout,
                        lambda: TaskReason.USER_REQUEST,
                        lambda elapsed: self._navigation_feedback(goal_handle, elapsed))
                    nav_handle = None
                    if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                        raise _GoalEnd(*map_nav2_failure(
                            outcome.status, outcome.result.error_code,
                            outcome.result.error_msg))
                except _GoalEnd as end:
                    # Held by the collision monitor (robot_agent's blocked timer, or Nav2
                    # giving up first) or unable to turn: one straight move out, replan.
                    if escaped or not self._escape_needed(end, start):
                        raise
                    self._cancel_nav2(nav_handle)
                    nav_handle = None
                    escaped = True
                    if not self._escape(
                            goal_handle, start, timeout, lambda: TaskReason.USER_REQUEST,
                            lambda elapsed: self._navigation_feedback(goal_handle, elapsed)):
                        raise
                    continue
                self._settle()      # judge a fresh pose taken at standstill
                if self.pose is not None and within_tolerance(
                        self.pose[:3], target, xy_tolerance + NAV_ARRIVAL_MARGIN_M,
                        goal.yaw_tolerance_rad):
                    raise _GoalEnd(NavResult.TERMINAL_SUCCEEDED, TaskReason.NONE,
                                   f'goal reached (attempt {attempt})')
            raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED,
                           'outside the requested tolerance after a precise approach')
        except _GoalEnd as end:
            result = NavResult()
            result.success = end.terminal_state == NavResult.TERMINAL_SUCCEEDED
            self._finish(goal_handle, nav_handle, end, result)
            result.completed_at = self.get_clock().now().to_msg()
            return self._complete(goal_handle, result, result.success, end)

    def _scan_points(self):
        """Latest scan as points in base_footprint, or None."""
        scan = self.last_scan
        if scan is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                frame(self.robot_id, 'base_footprint'), scan.header.frame_id, Time(),
                timeout=Duration(seconds=0.2))
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = yaw_from_quaternion(q)
        tx, ty = t.transform.translation.x, t.transform.translation.y
        points = []
        for index, distance in enumerate(scan.ranges):
            if scan.range_min < distance < scan.range_max:
                angle = scan.angle_min + index * scan.angle_increment + yaw
                points.append((tx + distance * math.cos(angle),
                               ty + distance * math.sin(angle)))
        return points

    def _obstacle_points(self):
        """Scan points plus fresh peer outlines in base_footprint, or None without a scan."""
        points = self._scan_points()
        if points is None:
            return None
        peers = self.last_peers
        if peers is not None and time.monotonic() - peers[0] <= PEER_POINTS_MAX_AGE_S:
            points = points + peers[1]
        return points

    def _escape_needed(self, end, start):
        """
        Return True if a blocked goal end calls for a straight move out.

        Held by the collision monitor since the goal started, or Nav2 gave up with an
        obstacle inside the circle a turn on the spot sweeps: its controller then refuses
        every turn (PATIENCE_EXCEEDED) and the robot would stay where it is.
        """
        if end.terminal_state != NavResult.TERMINAL_BLOCKED:
            return False
        seen = self.collision_stop_seen
        if seen is not None and seen >= start:
            return True
        points = self._obstacle_points()
        return points is not None and not spin_clear(points)

    def _escape(self, goal_handle, start, timeout, cancel_reason, feedback):
        """Drive straight away from the obstacle holding the robot; True if it moved."""
        points = self._obstacle_points()
        move_m = escape_move(points) if points is not None else 0.0
        if move_m == 0.0 or self.pose is None:
            return False
        self.get_logger().warning(
            f'held by the collision monitor; driving {abs(move_m):.2f} m '
            f'{"forward" if move_m > 0 else "back"} before replanning')
        if not self._drive_out(goal_handle, move_m, timeout, cancel_reason,
                               lambda elapsed: feedback(time.monotonic() - start)):
            return False
        # The stop the robot drove out of is over; the monitor reports state changes only,
        # and a remembered start would end the replanned goal as blocked at once.
        self.collision_stop_since = None
        return True

    def _drive_out(self, goal_handle, distance, timeout, cancel_reason, feedback):
        """
        Drive `distance` m along the heading (negative: back) on cmd_vel_nav; True if done.

        Not with DriveOnHeading or BackUp: they check the local costmap at the start pose
        too, and an obstacle close enough to stop the robot can mark a cell under the
        footprint's edge, so they refuse even a move away from it (a free-standing marker
        just behind the robot, 2-robot Task 2B). escape_move chose a move the StopZone
        allows; the collision monitor and the watchdog still check every command. False
        when the time allowance runs out first.
        """
        origin = self.pose[:2]
        sign = math.copysign(1.0, distance)
        command = Twist()
        command.linear.x = sign * self.straight_speed
        allowance = abs(distance) / self.straight_speed * 2.0 + 5.0
        start = self._goal_start()
        last_feedback = 0.0
        try:
            while True:
                elapsed = self._check_goal(goal_handle, start, timeout, cancel_reason)
                if sign * travelled_along(origin, self.pose[:3]) >= abs(distance):
                    return True
                if elapsed > allowance:
                    return False
                self.drive_out_pub.publish(command)
                if elapsed - last_feedback >= 0.5:
                    last_feedback = elapsed
                    feedback(elapsed)
                time.sleep(0.05)
        finally:
            self.drive_out_pub.publish(Twist())

    def _navigation_feedback(self, goal_handle, elapsed):
        feedback = ExecuteNavigationGoal.Feedback()
        feedback.execution_state = ExecuteNavigationGoal.Feedback.STATE_NAVIGATING
        feedback.distance_remaining_m = float(self.nav_distance_remaining)
        feedback.elapsed = DurationMsg(sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9))
        goal_handle.publish_feedback(feedback)

    # --------------------------------------------------------------- rescue
    def _accept_rescue(self, goal):
        with self.lock:
            reason = self._rejection(goal.run_id, goal.map_id, goal.map_revision,
                                     goal.rescue_pose.header.frame_id)
            if reason is None and goal.arrival_xy_tolerance_m <= 0.0:
                reason = 'arrival_xy_tolerance_m must be positive'
            if reason is None:
                self.active_goal = ('rescue', goal.task_id, None)
                self.abort_request = None
                self.holding = False
                return GoalResponse.ACCEPT
        self.get_logger().warn(f'rejected rescue task {goal.task_id}: {reason}')
        return GoalResponse.REJECT

    def _release_reason(self):
        """Reason for a cancel of a rescue action (ROS 2 cancels carry no reason)."""
        if self.estop_active:
            return TaskReason.SAFETY_STOP
        if self._motion_allowed():
            return TaskReason.RELEASED_BY_COORDINATOR
        return TaskReason.PHASE_CHANGED

    def _distance_to(self, target):
        if self.pose is None:
            return float('inf')
        return math.hypot(target[0] - self.pose[0], target[1] - self.pose[1])

    def _rescue_feedback(self, goal_handle, state, target):
        feedback = ExecuteRescueTask.Feedback()
        feedback.execution_state = state
        feedback.distance_to_rescue_pose_m = float(self._distance_to(target))
        feedback.message = 'holding' if state == ExecuteRescueTask.Feedback.STATE_HOLDING \
            else 'navigating'
        goal_handle.publish_feedback(feedback)

    def _approach_pose(self, pose, target):
        """Rescue goal for Nav2: optionally replace the yaw by the heading of travel."""
        if not self.rescue_ignore_orientation:
            return pose
        self._update_pose()
        approach = PoseStamped()
        approach.header = pose.header
        approach.pose.position = pose.pose.position
        if self.pose is not None and self._distance_to(target) > 0.05:
            yaw = math.atan2(target[1] - self.pose[1], target[0] - self.pose[0])
        else:
            yaw = self.pose[2] if self.pose is not None else 0.0
        approach.pose.orientation.z = math.sin(yaw / 2.0)
        approach.pose.orientation.w = math.cos(yaw / 2.0)
        return approach

    def _face_zone(self, goal_handle, pose, target):
        """
        Turn to the rescue zone's heading (facing the marker) where that is clear.

        The robot arrives facing its direction of travel, so its long rear can point at the
        other zone of a cooperative target: 0.6 m apart, a partner then parked beside it
        left too little room to enter (4-robot Task 2A, C1). Zones of one marker face the
        same way, side by side. Position alone decides the rescue (rule 3.3), so a turn
        that is not clear or does not finish is skipped.
        """
        if not self.rescue_ignore_orientation:
            return                  # Nav2 already arrived at the zone heading
        self._update_pose()
        points = self._obstacle_points()
        if self.pose is None or points is None:
            return
        turn = normalize_angle(yaw_from_quaternion(pose.pose.orientation) - self.pose[2])
        if abs(turn) < FACE_MIN_TURN_RAD or any(
                math.hypot(x, y) <= SPIN_CLEAR_RADIUS_M for x, y in points):
            return
        try:
            if self._spin(goal_handle, turn, target, self._goal_start()):
                self._settle()
        except _GoalEnd as end:
            if end.terminal_state != NavResult.TERMINAL_BLOCKED:
                raise

    def _drive_straight(self, goal_handle, distance, target, start):
        """Drive `distance` metres along the heading (negative: back up); True on success."""
        client, action = (self.drive_client, DriveOnHeading) if distance > 0.0 else \
            (self.backup_client, BackUp)
        if not client.wait_for_server(timeout_sec=0.5):
            return False
        goal = action.Goal()
        goal.target.x = abs(distance)       # BackUp reverses on its own
        goal.speed = self.straight_speed
        goal.time_allowance.sec = int(abs(distance) / self.straight_speed * 2.0) + 5
        for attempt in (1, 2):
            handle = self._send_goal(client, goal)
            if handle is None:
                return False
            try:
                outcome = self._follow(
                    goal_handle, handle, start, self.navigation_default_s,
                    self._release_reason,
                    lambda _elapsed: self._rescue_feedback(
                        goal_handle, ExecuteRescueTask.Feedback.STATE_NAVIGATING, target))
            except _GoalEnd:
                self._cancel_nav2(handle)
                raise
            if outcome.status == GoalStatus.STATUS_SUCCEEDED:
                return True
            # The behaviour refuses on the local costmap, where a teammate that drove past
            # leaves its outline: only the scan's ray tracing clears peer marks (4-robot
            # Task 2A, C1 slot). Clear once and try again; real obstacles are marked again
            # from the next scan and peer outline, and the collision monitor still guards.
            if (attempt == 2 or outcome.result.error_code != action.Result.COLLISION_AHEAD
                    or not self._clear_local_costmap()):
                return False
            self.get_logger().info('straight move refused on the local costmap; '
                                   'cleared it to drop stale marks, trying again')
        return False

    def _clear_local_costmap(self):
        """Clear the local costmap and give it time to mark again; True if it was cleared."""
        if not self.clear_local_client.service_is_ready():
            return False
        future = self.clear_local_client.call_async(ClearEntireCostmap.Request())
        end = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not future.done():
            return False
        time.sleep(COSTMAP_REMARK_S)
        return True

    def _spin(self, goal_handle, turn, target, start):
        """Turn in place by `turn` rad (Nav2 spin behaviour); True on success."""
        if not self.spin_client.wait_for_server(timeout_sec=0.5):
            return False
        goal = Spin.Goal()
        goal.target_yaw = float(turn)
        goal.time_allowance.sec = 10
        handle = self._send_goal(self.spin_client, goal)
        if handle is None:
            return False
        try:
            outcome = self._follow(
                goal_handle, handle, start, self.navigation_default_s, self._release_reason,
                lambda _elapsed: self._rescue_feedback(
                    goal_handle, ExecuteRescueTask.Feedback.STATE_NAVIGATING, target))
        except _GoalEnd:
            self._cancel_nav2(handle)
            raise
        return outcome.status == GoalStatus.STATUS_SUCCEEDED

    def _settled_within(self, target, tolerance):
        """Return True if a fresh pose taken at standstill lies within tolerance of target."""
        self._settle()
        return self.pose is not None and self._distance_to(target) <= tolerance

    def _settle(self, timeout_s=2.0):
        """
        Wait for standstill, then for a map pose stamped after it.

        A fixed short sleep is not enough when the simulation runs slowly: the pose read
        right after a turn or move can still be stale.
        """
        deadline = time.monotonic() + timeout_s
        time.sleep(0.2)
        while not self._stopped() and time.monotonic() < deadline:
            time.sleep(0.05)
        stopped_at = self._now_s()
        while time.monotonic() < deadline:
            self._update_pose()
            if self.pose is not None and self.pose[3] >= stopped_at:
                return
            time.sleep(0.05)

    def _enter_straight(self, goal_handle, aim, target, tolerance, start):
        """Small turns if needed, then one straight move at `aim`; False if not possible."""
        distance = straight_line_move(self.pose[:3], aim, self.straight_max_m,
                                      0.75 * tolerance)
        for _ in range(ALIGN_ATTEMPTS):
            if distance is not None:
                break
            turn = alignment_turn(self.pose[:3], aim, self.straight_max_m,
                                  self.align_max_turn)
            if turn is None or not self._spin(goal_handle, turn, target, start):
                break
            self._settle()
            distance = straight_line_move(self.pose[:3], aim, self.straight_max_m,
                                          0.75 * tolerance)
        if distance is None or not self._drive_straight(goal_handle, distance, target, start):
            return False
        self._settle()
        return True

    def _approach(self, goal_handle, pose, target, tolerance):
        """Navigate until within the arrival tolerance; position only (rule 3.3)."""
        start = self._goal_start()
        self._update_pose()
        if self.pose is not None and self._distance_to(target) <= tolerance:
            return 0            # already parked there: hold without moving
        if self.pose is not None:
            aim = target
            for retry in range(self.straight_retries + 1):
                # Each entry gets the whole time budget: a back-out and re-entry takes
                # long in wall time when the simulation runs slowly.
                start = self._goal_start()
                origin = self.pose[:2]
                if not self._enter_straight(goal_handle, aim, target, tolerance, start):
                    break
                if self._distance_to(target) <= tolerance:
                    return 0
                back = travelled_along(origin, self.pose[:3])
                if retry == self.straight_retries or abs(back) < MIN_BACK_OUT_M:
                    break
                # Missed: back out along the entry line (no turn next to the slot), then
                # aim again from the roomy approach with the miss compensated.
                self.get_logger().info(
                    f'straight entry ended {self._distance_to(target):.3f} m from the slot; '
                    f'backing out {abs(back):.2f} m to retry')
                aim = compensated_aim(target, aim, self.pose[:2], AIM_CORRECTION_MAX_M)
                if not self._drive_straight(goal_handle, -back, target, start):
                    break
                self._settle()
            start = self._goal_start()

        def feedback(_elapsed):
            self._rescue_feedback(goal_handle, ExecuteRescueTask.Feedback.STATE_NAVIGATING,
                                  target)

        escaped = entered = False
        attempt = 0
        while attempt < 2:
            attempt += 1
            nav_handle = self._send_to_nav2(self._approach_pose(pose, target))
            try:
                outcome = self._follow(
                    goal_handle, nav_handle, start, self.navigation_default_s,
                    self._release_reason, feedback)
                nav_handle = None
                if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                    raise _GoalEnd(*map_nav2_failure(outcome.status, outcome.result.error_code,
                                                     outcome.result.error_msg))
            except _GoalEnd as end:
                self._cancel_nav2(nav_handle)
                # Stopped already within the arrival tolerance (Nav2 still turning to the
                # zone heading or creeping the last centimetres, next to a stand or a peer):
                # parked, so hold here. Only the position counts for a rescue.
                if arrived_anyway(end) and self._settled_within(target, tolerance):
                    self.get_logger().info(
                        f'{end.detail} {self._distance_to(target):.3f} m from the slot, '
                        'within the arrival tolerance; holding there')
                    return attempt
                # Held by the collision monitor, e.g. beside the partner of the previous
                # cooperative rescue, or unable to turn: one straight move out, then plan
                # again. The escape does not use up an approach attempt.
                if escaped or not self._escape_needed(end, start):
                    raise
                escaped = True
                if not self._escape(goal_handle, start, self.navigation_default_s,
                                    self._release_reason, feedback):
                    raise
                attempt -= 1
                continue
            self._update_pose()
            if self._distance_to(target) <= tolerance:
                return attempt
            self._settle()      # judge where Nav2 stopped from a fresh pose
            if self._distance_to(target) <= tolerance:
                return attempt
            # Nav2 stops short when the slot lies in another robot's grown outline (its
            # planner then ends the path at the nearest free cell, and a second goal
            # "arrives" at once): finish with the straight entry, which drives by
            # odometry under the collision monitor only.
            if not entered and self._distance_to(target) <= self.straight_max_m:
                entered = True
                if (self._enter_straight(goal_handle, target, target, tolerance,
                                         self._goal_start())
                        and self._distance_to(target) <= tolerance):
                    return attempt
        raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.NAVIGATION_FAILED,
                       'outside the arrival tolerance after a precise approach')

    def _execute_rescue(self, goal_handle):
        goal = goal_handle.request
        tolerance = goal.arrival_xy_tolerance_m
        hold_timeout = duration_seconds(goal.hold_timeout)
        target = (goal.rescue_pose.pose.position.x, goal.rescue_pose.pose.position.y)
        self.nav_distance_remaining = 0.0
        first_arrival = None
        try:
            while True:
                self._approach(goal_handle, goal.rescue_pose, target, tolerance)
                self._face_zone(goal_handle, goal.rescue_pose, target)
                first_arrival = first_arrival or time.monotonic()
                self.holding = True
                last_feedback = 0.0
                while True:
                    if goal_handle.is_cancel_requested:
                        raise _GoalEnd(NavResult.TERMINAL_CANCELLED, self._release_reason(),
                                       'released by the coordinator')
                    with self.lock:
                        request = self.abort_request
                    if request is not None:
                        raise _GoalEnd(NavResult.TERMINAL_CANCELLED, request[0], request[1])
                    self._update_pose()
                    if not self._localized():
                        raise _GoalEnd(NavResult.TERMINAL_FAILED, TaskReason.LOCALIZATION_LOST,
                                       'localization lost while holding')
                    if hold_timeout > 0.0 and time.monotonic() - first_arrival >= hold_timeout:
                        raise _GoalEnd(RescueResult.TERMINAL_HOLD_TIMEOUT,
                                       TaskReason.HOLD_TIMEOUT, 'hold timeout')
                    # Re-approach once the push is over, so the move starts from rest.
                    if self._distance_to(target) > tolerance + REAPPROACH_MARGIN_M and \
                            self._motion_allowed() and self._stopped():
                        self.holding = False
                        self.get_logger().info('pushed out of the rescue pose; re-approaching')
                        break
                    now = time.monotonic()
                    if now - last_feedback >= 0.5:
                        last_feedback = now
                        self._rescue_feedback(goal_handle,
                                              ExecuteRescueTask.Feedback.STATE_HOLDING, target)
                    time.sleep(0.1)
        except _GoalEnd as end:
            result = RescueResult()
            self._finish(goal_handle, None, end, result)
            result.ended_at = self.get_clock().now().to_msg()
            return self._complete(goal_handle, result, False, end)

    # --------------------------------------------------------------- common
    def _finish(self, goal_handle, nav_handle, end, result):
        """Stop Nav2, confirm standstill and fill the fields both results share."""
        self._cancel_nav2(nav_handle)
        stopped = self._wait_stopped()
        self.command_timeout_fault = not stopped
        if not stopped:
            self.get_logger().error('robot did not stop within safe_stop_ack after the goal')
        result.terminal_state = end.terminal_state
        result.reason = TaskReason(code=end.code, detail=end.detail)
        self._update_pose()
        result.final_pose.header.frame_id = 'map'
        result.final_pose.header.stamp = self.get_clock().now().to_msg()
        if self.pose is not None:
            x, y, yaw, _ = self.pose
            result.final_pose.pose.position.x, result.final_pose.pose.position.y = x, y
            result.final_pose.pose.orientation.z = math.sin(yaw / 2.0)
            result.final_pose.pose.orientation.w = math.cos(yaw / 2.0)

    def _complete(self, goal_handle, result, success, end):
        """Release the goal slot and set the terminal state (rclpy sends `result` now)."""
        with self.lock:
            self.active_goal = None
            self.abort_request = None
            self.holding = False
        if goal_handle.is_cancel_requested:
            goal_handle.canceled(result)
        elif success:
            goal_handle.succeed(result)
        else:
            goal_handle.abort(result)
        self.get_logger().info(f'goal ended: {end.detail}')
        return result

    # ------------------------------------------------------------- output
    def _publish_state(self):
        self._update_pose(wait=False)
        with self.lock:
            msg = RobotState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.run_id = self.competition.run_id if self.competition else ''
            msg.robot_id = self.robot_id
            faults = self._faults()
            active = self.active_goal
            msg.mode = select_mode(ModeInputs(
                estop_active=self.estop_active,
                motion_allowed=self._motion_allowed(),
                fatal_fault=any(f.severity == SystemFault.SEVERITY_FATAL for f in faults),
                active_kind=active[0] if active else None,
                holding=self.holding,
                exploring=bool(active) and
                active[2] == ExecuteNavigationGoal.Goal.PURPOSE_EXPLORATION))
            if self.pose is not None:
                x, y, yaw, _ = self.pose
                msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
                msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
                msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
            if self.amcl_covariance is not None:
                msg.pose.covariance = self.amcl_covariance
            else:
                msg.pose.covariance[0] = msg.pose.covariance[7] = self.slam_variance
                msg.pose.covariance[35] = self.slam_variance
            msg.velocity.twist.linear.x, msg.velocity.twist.angular.z = self.odom_twist
            msg.localized = self._localized()
            msg.navigation_available = self.navigation_available
            msg.battery_percentage = float('nan')
            msg.active_task_id = active[1] if active else ''
            msg.faults = faults
        self.state_pub.publish(msg)

    def _publish_ack(self):
        with self.lock:
            if self.competition is None:
                return
            motion_phase = self.competition.phase in MOTION_PHASES
            msg = RobotPhaseAck()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.run_id = self.competition.run_id
            msg.robot_id = self.robot_id
            msg.phase_sequence = self.competition.phase_sequence
            msg.phase = self.competition.phase
            msg.phase_received = True
            msg.actions_cancelled = motion_phase or self.active_goal is None
            # Outside motion phases safety_watchdog outputs zero regardless of inputs.
            msg.zero_velocity_commanded = (not motion_phase) or self.active_goal is None
            msg.safe = self._stopped()
            msg.localized = self._localized()
            msg.ready_for_phase = msg.localized and (
                self.navigation_available if motion_phase else msg.safe)
            msg.faults = self._faults()
        self.ack_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotAgent()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
