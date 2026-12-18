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

"""Execute frozen-target rescues for both stages with one allocator and verifier."""

from copy import deepcopy
from dataclasses import asdict, dataclass, field, replace
from itertools import combinations, permutations
import json
import math
from pathlib import Path
import re
import time
import uuid

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from edgeai_common.config import current_target_list
from edgeai_common.qos import qos_from_contract
from edgeai_rescue_coordinator.ros_support import message, to_dict
from edgeai_rescue_coordinator.scheduler import DependencyScheduler
from edgeai_robot_interfaces.action import ExecuteNavigationGoal, ExecuteRescueTask
from edgeai_robot_interfaces.msg import (
    CompetitionState, MissionExecutionState, MissionPlan, MissionStepState, RescueEvent,
    RescueTask, RobotState, Target as TargetMessage, TargetArray, TaskReason,
)
from edgeai_robot_interfaces.srv import SetCompetitionPhase, SubmitRescueUpdate
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from unique_identifier_msgs.msg import UUID

from .evidence import Journal
from .export import export_stage
from .frozen_inputs import context, load_targets, Rules
from .model import STAMP_AHEAD_S, Target
from .scheduling import entry_conflict, footprint, polygon_gap
from .stage3 import (
    MAX_STAGE3_ROBOTS, parse_update, plan_slots, PROVISIONAL_DWELL_DETAIL, PROVISIONAL_DWELL_S,
    scoring_radius,
)
from .verification import DwellVerifier


BLOCKED_RETRY_S = 5.0
BLOCKED_WINDOW_S = 45.0
NAVIGATION_RETRIES = 3
RETRY_BACKOFF_S = 5.0
# A failed Task 2B step (a robot blocked or stuck, not a phase change or safety stop) is
# requeued this many times (parameter rescue_step_retries), after the retry backoff and
# preferring other robots, before it fails and blocks the steps that depend on it.
TASK2B_STEP_RETRIES = 2
# A robot whose navigation failed within this distance of where it started could not leave
# that spot (pinned by walls, a stand or a parked partner); it ranks last while back there.
STUCK_RADIUS_M = 0.15
# A stationary robot this far inside its rescue zone's edge counts as parked there and holds
# in place: relocalization (for example at the Task 2B start) can move its estimate just past
# the arrival tolerance, and creeping a few centimetres beside a partner gets it stopped.
PARKED_MARGIN_M = 0.05
PEER_NAV_ERROR = re.compile(r'\bNav2 (?:status \d+ )?error (?:104|208)\b')
# A robot standing in a blocked robot's way without an action of its own is moved aside to
# the nearest spot within this path length that keeps clear of that robot's route.
# The blocked robot waits while they move (inside its BLOCKED_WINDOW_S waiting budget).
YIELD_RADIUS_M = 2.0
YIELD_TIMEOUT_S = 30.0


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def completion_key(event):
    return event['scoring_stage'], event['mission_id'], event['step_id'] or event['target_id']


def visible_peer(node, robot, now, stale):
    """Keep parked unavailable hardware in the clearance checks."""
    return (robot.healthy(now, stale)
            or getattr(node, 'real_hardware', False) and robot.pose_fresh(now, stale))


@dataclass
class Goal:
    """Keep the assigned action UUID until its terminal result is reconciled."""

    uuid: list
    kind: str = 'rescue'
    probe: object = None
    probe_since: float = 0.0
    unknown_at: float = 0.0


@dataclass
class Assignment:
    """One rescue attempt with ordered robots, slots and its own dwell clock."""

    task: RescueTask
    target: Target
    deadline: float
    goals: dict = field(default_factory=dict)
    verifier: DwellVerifier = field(default_factory=DwellVerifier)
    pending: list = field(default_factory=list)
    waypoints: tuple = ()
    passed: dict = field(default_factory=dict)
    holding_since: dict = field(default_factory=dict)
    blocked_since: dict = field(default_factory=dict)
    retry_after: float = 0.0
    # When every robot already sent is parked but no remaining robot has a clear stopping
    # point (for example the shifted point still meets the parked partner).
    stalled_since: float = 0.0
    origins: dict = field(default_factory=dict)
    ending: bool = False
    retry_cancel_at: float = 0.0
    # Robots sent aside for this assignment's blocked robot; it retries once they stop.
    making_way: set = field(default_factory=set)
    scoring_center: tuple | None = None
    excluded_robot_ids: frozenset = field(default_factory=frozenset)
    cancel_reason: TaskReason | None = None


class MissionExecution:
    """Adapt frozen targets and dependency steps to the same rescue action path."""

    def __init__(self, coordinator, contract, target_path, parameters_path, step_timeout,
                 inject_outcomes=False):
        if not math.isfinite(step_timeout) or step_timeout <= 0:
            raise ValueError('rescue_step_timeout_s must be finite and positive')
        self.node = coordinator
        self.step_timeout = step_timeout
        self.retry_backoff = coordinator.declare_parameter(
            'rescue_retry_backoff_s', RETRY_BACKOFF_S).value
        if not math.isfinite(self.retry_backoff) or self.retry_backoff < 0:
            raise ValueError('rescue_retry_backoff_s must be finite and not negative')
        self.step_retry_limit = coordinator.declare_parameter(
            'rescue_step_retries', TASK2B_STEP_RETRIES).value
        if type(self.step_retry_limit) is not int or self.step_retry_limit < 0:
            raise ValueError('rescue_step_retries must be a non-negative integer')
        self.target_path = Path(target_path)
        self.parameters_path = parameters_path
        self.test_mode = coordinator.get_parameter('test_mode').value
        self.inject_outcomes = inject_outcomes
        self.rules = None
        self.context = None
        self.targets = {}
        self.journal = None
        self.scheduler = None
        self.last_state = None
        self.pending = None
        self.mission_revision = 0
        self.update_mission_id = None
        self.unavailable = set()
        self.seen_updates = {}
        self.virtual_targets = {}
        self.virtual_steps = {}
        self.step_layouts = {}
        self.waiting_steps = {}
        self.stage_started = {}
        self.seen = set()
        self.assigned = {}
        self.orphans = {}
        self.next_orphan_poll = 0.0
        self.basic_failed = set()
        self.basic_failures = {}
        self.navigation_retries = {}
        self.step_retries = {}      # Task 2B step ID -> requeues of the current mission
        self.step_retry_at = {}     # Task 2B step ID -> earliest redispatch (monotonic s)
        self.retry_at = {}
        self.retry_avoid = {}
        self.stuck_spots = {}
        self.finish = None
        self.finish_retry_at = 0.0
        self.last_status = None
        self.last_grid = None
        self.valid_parking = {}
        self.yields = {}
        topics = contract['topics']
        snapshot = coordinator.qos['snapshot']
        self.state_pub = coordinator.create_publisher(
            MissionExecutionState, topics['mission_state'], snapshot)
        self.status_pub = coordinator.create_publisher(String, '/edge/rescue/status', snapshot)
        self.virtual_pub = coordinator.create_publisher(
            TargetArray, '/edge/virtual_targets', snapshot)
        assignment_qos = qos_from_contract(contract, 'snapshot')
        assignment_qos.depth = len(coordinator.config.robots)
        self.tasks_pub = coordinator.create_publisher(
            RescueTask, topics['rescue_tasks'], assignment_qos)
        coordinator.create_subscription(MissionPlan, topics['mission_plan'], self.on_plan, snapshot)
        coordinator.create_service(SubmitRescueUpdate, '/edge/submit_rescue_update',
                                   self._on_update)
        coordinator.create_service(Trigger, '/edge/export_rescue_results', self._on_export)
        if inject_outcomes:
            coordinator.create_subscription(RescueEvent, topics['rescue_events'],
                                            self.on_rescue_event, coordinator.qos['event_stream'])

    @property
    def has_goals(self):
        return bool(self.assigned or self.orphans)

    def prime(self, now):
        """Bind to the immutable Task 1 snapshot once its associated phase is ready."""
        phase = self.node.phase
        if (self.journal or now <= 0 or phase is None
                or phase.phase not in (phase.PHASE_TASK2A, phase.PHASE_TASK2B)
                or not phase.run_id or not self.target_path.is_file()):
            return
        node = self.node
        self.context = context(phase)
        path = self.parameters_path
        config = node.get_parameter('config_dir').value or None
        self.rules = Rules.load(path, phase, config, test_mode=self.test_mode)
        # The organizers' target recovery, if applied after the freeze, is the list in force.
        self.targets, digest = load_targets(
            current_target_list(self.target_path), self.context, self.rules.geometry_version,
            official=phase.run_mode == phase.RUN_MODE_COMPETITION)
        self.journal = Journal(node.get_parameter('output_dir').value, {
            'run_id': phase.run_id, 'map_id': phase.map_id, 'map_revision': phase.map_revision,
            'target_revision': phase.target_revision, 'targets_sha256': digest,
            'parameters_sha256': phase.parameters_sha256,
            'config_sha256': node.config_hash,
        }, completion_key=completion_key)
        if self.journal.monitor_started is None:
            self.journal.event({'type': 'MONITOR_STARTED', 'sim_time': now})
        node.collision.monitor_started = self.journal.monitor_started
        previous = self.journal.previous
        if previous:
            self._restore(previous, phase)
        node.get_logger().info(f'Frozen rescue evidence: {self.journal.directory}')

    def _restore(self, previous, phase):
        self.node.collision.restore(previous['collision'])
        self.seen.update(previous['seen'])
        # Older snapshots counted departures, including safety cancellations.
        # Preserve terminal failures separately and only count actual failures here.
        self.basic_failures = previous.get('basic_failures', {})
        self.basic_failed.update(previous['basic_failed'])
        self.navigation_retries = previous.get('navigation_retries', {})
        self.stuck_spots = previous.get('stuck_spots', {})
        self.stage_started = previous.get('stage_started', {})
        self.unavailable = set(previous.get('unavailable_robot_ids', []))
        navigation = previous.get('navigation_goals', [])
        self.orphans = {rid: Goal(value, 'navigation' if rid in navigation else 'rescue')
                        for rid, value in previous['goals'].items()}
        self.last_state = previous['mission_state']
        if self.last_state and self.last_state['state'] in (
                MissionExecutionState.STATE_IDLE, MissionExecutionState.STATE_EXECUTING):
            # Preserve terminal steps and credit durable completion receipts. A crashed
            # mission is not re-dispatched from a cached transient-local plan.
            state = self.last_state
            reason = {'code': TaskReason.SAFETY_STOP, 'detail': 'allocator restarted'}
            for step in state['steps']:
                receipt = (RescueTask.STAGE_TASK2B, state['mission_id'], step['step_id'])
                provisional = receipt in self.journal.provisional_completed
                if ((receipt in self.journal.completed or provisional)
                        and step['state'] == MissionStepState.STATE_IN_PROGRESS):
                    step.update(state=MissionStepState.STATE_COMPLETED,
                                reason={'code': TaskReason.NONE,
                                        'detail': PROVISIONAL_DWELL_DETAIL if provisional else ''})
                elif step['state'] in (MissionStepState.STATE_WAITING_FOR_PREDECESSORS,
                                       MissionStepState.STATE_READY,
                                       MissionStepState.STATE_IN_PROGRESS):
                    step.update(state=MissionStepState.STATE_CANCELLED, reason=reason)
            state.update(state=MissionExecutionState.STATE_ABORTED, reason=reason)
        self._save()
        if self.last_state:
            self._archive_terminal_mission()
            self.state_pub.publish(message(MissionExecutionState, deepcopy(self.last_state)))

    def close(self):
        """Cancel active goals and release the run's evidence lock."""
        if self.journal:
            self.abort()
            self._release_goals()
            self.journal.close()

    def on_plan(self, plan):
        """Take a validated plan without overwriting an active mission or replaying an ID."""
        if not plan.valid or not plan.mission_id or plan.mission_id in self.seen:
            return
        if self.node.phase and self.node.phase.phase != CompetitionState.PHASE_TASK2B:
            return
        if self.context is not None and context(plan) != self.context:
            return
        if self.pending is not None or self._active():
            self.node.get_logger().warning(f'Skipped {plan.mission_id}: a mission is active')
            return
        self.pending = plan

    def _on_update(self, request, response):
        response.revision = self.mission_revision
        try:
            steps, targets, unavailable = parse_update(request.update_json)
            response.revision = self.apply_stage3_update(
                run_context=(request.run_id, request.map_id, request.map_revision,
                             request.target_revision),
                mission_id=request.mission_id, update_id=request.update_id,
                base_revision=request.base_revision, steps=steps, virtual_targets=targets,
                unavailable_robot_ids=unavailable)
        except (ValueError, TypeError, OverflowError) as error:
            response.message = str(error)
        else:
            response.accepted = True
            response.message = 'update accepted for scheduling'
        return response

    def _on_export(self, _request, response):
        phase = self.node.phase
        if (phase is None or self.journal is None or context(phase) != self.context
                or not phase.frozen or phase.estop_active or phase.reset_in_progress
                or self.assigned or self.orphans or self.yields
                or not self.node.hardware_ready(stopped=True)):
            response.message = 'export requires a frozen stage with released actions'
            return response
        if phase.phase == CompetitionState.PHASE_FROZEN and '2' not in self.stage_started:
            stage = RescueTask.STAGE_TASK2A
        elif phase.phase == CompetitionState.PHASE_FINISHED:
            stage = RescueTask.STAGE_TASK2B
        else:
            response.message = 'no eligible completed rescue stage'
            return response
        started = self.stage_started.get(str(stage))
        if started is None:
            response.message = 'no official start available for this stage'
            return response
        now = self.node._now()
        robots = {rid: self.node.robots.get(rid) for rid in self.node.config.robots}
        robots = {rid: r if r and -STAMP_AHEAD_S <= now - r.stamp <=
                  self.node.config.settings.state_stale_s else None for rid, r in robots.items()}
        if any(r is not None and not r.stationary() for r in robots.values()):
            response.message = 'wait for the robots to stop before exporting'
            return response
        try:
            path = export_stage(self.journal, stage, started,
                                [tid for tid, data in self.targets.items() if data['eligible']],
                                robots, self.last_state,
                                config_dir=self.node.get_parameter('config_dir').value or None)
        except (OSError, ValueError) as error:
            response.message = str(error)
        else:
            response.success = True
            response.message = str(path)
        return response

    def apply_stage3_update(self, *, run_context, mission_id, update_id, base_revision,
                            steps, virtual_targets=(), unavailable_robot_ids=()):
        """Apply one revision atomically on the allocator executor."""
        phase = self.node.phase
        if (self.journal is None or phase is None
                or phase.phase != CompetitionState.PHASE_TASK2B or self._interrupt()
                or run_context != self.context or not mission_id or self.pending is not None):
            raise ValueError('update does not match the live Stage 3 mission')
        if not isinstance(update_id, str) or not update_id:
            raise ValueError('update_id must be nonempty')
        existing = mission_id == self.update_mission_id
        if not existing and (self._active() or self.assigned or mission_id in self.seen):
            raise ValueError('another mission is active or this mission ID was already used')
        steps, virtual_targets = tuple(steps), tuple(virtual_targets)
        unavailable = tuple(unavailable_robot_ids)
        if (len(set(unavailable)) != len(unavailable)
                or not set(unavailable).issubset(self.node.config.robots)):
            raise ValueError('invalid or duplicate unavailable_robot_ids')
        disabled = self.unavailable.union(unavailable)
        content = (base_revision, steps, virtual_targets, unavailable)
        if existing and update_id in self.seen_updates:
            accepted_revision, original = self.seen_updates[update_id]
            if content != original:
                raise ValueError('update_id was already used for a different payload')
            return accepted_revision
        expected = self.mission_revision if existing else 0
        if type(base_revision) is not int or base_revision != expected:
            raise ValueError('stale mission revision')
        if not steps and not unavailable:
            raise ValueError('expected steps or unavailable_robot_ids')
        if len({step.step_id for step in steps}) != len(steps):
            raise ValueError('expected distinct updated steps')

        centers = dict(self.virtual_targets) if existing else {}
        for target in virtual_targets:
            if (not target.target_id or target.target_id in self.targets
                    or target.target_id in centers or len(target.position) != 2
                    or not all(type(x) in (float, int) and math.isfinite(x)
                               for x in target.position)):
                raise ValueError('invalid or duplicate virtual target')
            centers[target.target_id] = tuple(target.position)

        cancel = {step.step_id for step in steps if step.operation == 'CANCEL'}
        active = {a.task.step_id: a for a in self.assigned.values() if not a.ending}
        cancelling = {a.task.step_id for a in self.assigned.values() if a.cancel_reason}
        if cancelling.intersection(step.step_id for step in steps):
            raise ValueError('step cancellation is already in progress')

        additions, replacements, layouts = [], {}, {}
        for step in steps:
            if step.operation == 'CANCEL':
                continue
            definition, layout = self._updated_step(
                step, centers, active.get(step.step_id), disabled)
            layouts[step.step_id] = layout
            if step.operation == 'ADD':
                additions.append(definition)
            else:
                replacements[step.step_id] = definition
        if {t.target_id for t in virtual_targets} - {s.target_id for s in steps}:
            raise ValueError('virtual target must be used by an updated step')
        stamp = to_dict(self.node.get_clock().now().to_msg())
        requeue = self._reassigned_steps(steps)
        displaced = {sid for sid, a in active.items()
                     if disabled.intersection(a.task.assigned_robot_ids)}
        requeue.update(displaced - cancel - replacements.keys())
        if existing and self.scheduler is not None:
            scheduler = self.scheduler.revised(
                additions, replacements, stamp, requeue=requeue,
                cancel_pending=cancel - active.keys())
        elif replacements or requeue or cancel:
            raise ValueError('the first update can only add steps')
        elif not additions:
            scheduler = None
        else:
            scheduler = DependencyScheduler({
                'valid': True, 'run_id': self.context[0], 'mission_id': mission_id,
                'header': {'frame_id': 'map', 'stamp': stamp}, 'steps': additions,
            })
        ready = {s['step_id'] for s in scheduler.ready_steps()} if scheduler else set()
        if any(step.release_step_ids and step.step_id not in ready for step in steps):
            raise ValueError('a reassignment destination must be ready to run')
        # A virtual target retains its normal/cooperative type across cooperative count changes.
        uses = dict(self.virtual_steps) if existing else {}
        for step in steps:
            if step.operation == 'CANCEL':
                continue
            uses.pop(step.step_id, None)
            if step.target_id in centers:
                uses[step.step_id] = (step.target_id, step.robot_count)
        types = {}
        for target_id, count in uses.values():
            normal = count == 1
            if types.setdefault(target_id, normal) != normal:
                raise ValueError(f'{target_id}: steps disagree on the virtual target robot count')

        # Reserve the former assignment until its action result or cancellation is confirmed.
        for assignment in self.assigned.values():
            if assignment.task.step_id in replacements.keys() | requeue and not assignment.ending:
                self._event(assignment, RescueEvent.EVENT_CANCELLED, TaskReason(
                    code=TaskReason.RELEASED_BY_COORDINATOR, detail=f'superseded by {update_id}'))
                assignment.ending = True
        for sid in sorted(cancel & active.keys()):
            assignment = active[sid]
            assignment.cancel_reason = TaskReason(
                code=TaskReason.USER_REQUEST, detail=f'cancelled by {update_id}')
            assignment.ending = True
        if not existing:
            self.seen.add(mission_id)
            self.seen_updates.clear()
            self.step_layouts.clear()
        self.update_mission_id = mission_id
        self.unavailable = disabled
        for rid in disabled.intersection(self.yields):
            if self.yields[rid] is not None:
                self.yields[rid].cancel_goal_async()
        self.scheduler = scheduler
        self.virtual_targets = centers
        self.virtual_steps = uses
        self.step_layouts.update(layouts)
        self.mission_revision = expected + 1
        self.seen_updates[update_id] = (self.mission_revision, content)
        self.journal.event({
            'type': 'MISSION_UPDATED', 'sim_time': stamp['sec'] + stamp['nanosec'] * 1e-9,
            'scoring_stage': RescueTask.STAGE_TASK2B, 'mission_id': mission_id,
            'update_id': update_id, 'revision': self.mission_revision,
            'unavailable_robot_ids': list(unavailable), 'displaced_steps': sorted(displaced),
            'steps': [{'operation': 'CANCEL', 'step_id': step.step_id}
                      if step.operation == 'CANCEL' else asdict(step) for step in steps],
            'virtual_targets': [asdict(target) for target in virtual_targets],
        })
        self._publish_virtual_targets()
        if scheduler:
            self._publish()
        else:
            self._save()
        return self.mission_revision

    def _publish_virtual_targets(self):
        run_id, map_id, map_revision, _ = self.context
        stamp = self.node.get_clock().now().to_msg()
        array = TargetArray(run_id=run_id, map_id=map_id, map_revision=map_revision,
                            revision=self.mission_revision, task1_frozen=True)
        array.header.frame_id, array.header.stamp = 'map', stamp
        counts = dict(self.virtual_steps.values())
        for target_id, (x, y) in sorted(self.virtual_targets.items()):
            if target_id not in counts:
                continue
            target_type = (TargetMessage.TYPE_NORMAL if counts[target_id] == 1
                           else TargetMessage.TYPE_COOPERATIVE)
            target = TargetMessage(run_id=run_id, map_id=map_id, map_revision=map_revision,
                                   target_id=target_id, marker_id=-1, target_type=target_type)
            target.header = array.header
            target.marker_pose.pose.position.x = float(x)
            target.marker_pose.pose.position.y = float(y)
            target.marker_pose.pose.orientation.w = 1.0
            array.targets.append(target)
        self.virtual_pub.publish(array)

    def _reassigned_steps(self, steps):
        active = {a.task.step_id: set(a.task.assigned_robot_ids)
                  for a in self.assigned.values() if not a.ending}
        requeue = set()
        incoming = {step.step_id for step in steps}
        for step in steps:
            for source in step.release_step_ids:
                if (source in incoming or source in requeue or source not in active
                        or not active[source].intersection(step.required_robot_ids)):
                    raise ValueError(f'{source}: expected an active source of a named robot')
                requeue.add(source)
        return requeue

    def _updated_step(self, step, centers, previous, disabled):
        if step.operation not in ('ADD', 'MODIFY'):
            raise ValueError('expected ADD or MODIFY')
        named = tuple(step.required_robot_ids)
        if (type(step.robot_count) is not int or not 1 <= step.robot_count <= MAX_STAGE3_ROBOTS
                or not len(set(named)) == len(named) <= step.robot_count
                or not set(named).issubset(self.node.config.robots)):
            raise ValueError(f'{step.step_id}: unsupported robot count or required robot IDs')
        excluded = set(step.excluded_robot_ids)
        if (len(excluded) != len(step.excluded_robot_ids)
                or not excluded.issubset(self.node.config.robots)):
            raise ValueError(f'{step.step_id}: invalid excluded_robot_ids')
        if excluded.intersection(named):
            raise ValueError(f'{step.step_id}: required and excluded robots overlap')
        if len(set(self.node.config.robots) - excluded) < step.robot_count:
            raise ValueError(f'{step.step_id}: not enough configured robots after exclusions')
        if disabled.intersection(named):
            raise ValueError(f'{step.step_id}: required robot unavailable for Stage 3')
        for point in step.waypoints:
            grid = self.node.grid
            if (len(point) != 2 or not all(type(v) in (int, float) and math.isfinite(v)
                                           for v in point)
                    or grid is None or not grid.free(grid.cell(point))):
                raise ValueError(f'{step.step_id}: invalid, blocked or unmapped waypoint')
        data = self.targets.get(step.target_id)
        if data and len(data['slots']) == step.robot_count:
            layout = data
        else:
            center = data['center'] if data else centers.get(step.target_id)
            if center is None or self.node.grid is None:
                raise ValueError(f'{step.target_id}: target position and shared map required')
            layout = self._updated_layout(step, center, previous, excluded | disabled)
        return {'step_id': step.step_id, 'target_id': step.target_id, 'priority': step.priority,
                'predecessor_step_ids': list(step.predecessor_step_ids),
                'required_robot_ids': list(named), 'excluded_robot_ids': sorted(excluded),
                'waypoints': step.waypoints, 'reassign': bool(step.release_step_ids)}, layout

    def _updated_layout(self, step, center, previous, excluded):
        node = self.node
        grid, settings = node.grid, node.config.settings
        fixed, allow_slot = (), None
        if (step.operation == 'MODIFY' and step.robot_count == 3 and previous
                and previous.task.target_id == step.target_id and previous.target.required == 2):
            ids = previous.task.assigned_robot_ids
            now = node._now()
            peers = [node.robots.get(rid) for rid in ids]
            remaining_required = set(step.required_robot_ids) - set(ids)
            if (not excluded.intersection(ids) and len(remaining_required) <= 1
                    and all(peer and peer.healthy(now, settings.state_stale_s)
                            and peer.mode == RobotState.MODE_HOLDING and peer.stationary()
                            and peer.active_task == previous.task.task_id for peer in peers)):
                fixed = previous.target.slots
                releasable = {rid for a in self.assigned.values()
                              if a.task.step_id in step.release_step_ids and not a.ending
                              for rid in a.task.assigned_robot_ids if rid in remaining_required}
                reserved = {rid for a in self.assigned.values()
                            for rid in a.task.assigned_robot_ids}
                available = [r for rid, r in node.robots.items()
                             if rid not in ids and rid not in excluded
                             and (not remaining_required or rid in remaining_required)
                             and (rid in releasable or (
                                 rid not in reserved and rid not in self.yields
                                 and r.idle(now, settings.state_stale_s)))
                             and r.healthy(now, settings.state_stale_s)
                             and node.hardware_robot_ready(rid, now)
                             and not node.raw_states[rid].faults
                             and node.action_clients[(rid, 'rescue')].server_is_ready()]
                if not available:
                    raise ValueError(f'{step.target_id}: no available robot for assistance; retry')
                parked = [(p.x, p.y, 2 * settings.footprint_half_width_m
                           + settings.entry_clearance_m) for p in peers]
                # The grid check considers routes around the parked pair. Nav2 and
                # the live departure checks still own motion and collision handling.
                limit = math.sqrt(2) * grid.resolution * grid.width * grid.height
                reachable = [(r, grid.reachable((r.x, r.y), limit, avoid=parked))
                             for r in available]

                def can_enter(pose):
                    target = Target(step.target_id, 0, center, scoring_radius(3), 1, 0, (pose,))
                    return any(
                        grid.cell(pose[:2]) in cells
                        and not entry_conflict(target, 0, robot, peers, settings)
                        for robot, cells in reachable)

                allow_slot = can_enter

        return plan_slots(step.target_id, center, step.robot_count, self.rules, grid, settings,
                          fixed=fixed, allow_slot=allow_slot)

    def _active(self):
        return self.scheduler is not None and self.last_state['state'] in (
            MissionExecutionState.STATE_IDLE, MissionExecutionState.STATE_EXECUTING)

    def _save(self):
        if self.journal is None:
            return
        actions = {rid: goal for assignment in self.assigned.values()
                   for rid, goal in assignment.goals.items()}
        actions.update(self.orphans)
        goals = {rid: goal.uuid for rid, goal in actions.items()}
        self.journal.atomic('snapshot.json', {
            'navigation_goals': [r for r, g in actions.items() if g.kind == 'navigation'],
            'unavailable_robot_ids': sorted(self.unavailable),
            'seen': sorted(self.seen), 'goals': goals, 'mission_state': self.last_state,
            'collision': self.node.collision.history(), 'basic_failures': self.basic_failures,
            'basic_failed': sorted(self.basic_failed),
            'navigation_retries': self.navigation_retries,
            'stuck_spots': self.stuck_spots,
            'stage_started': self.stage_started,
        })

    def _publish(self):
        self.last_state = self.scheduler.snapshot()
        self._save()
        self._archive_terminal_mission()
        self.state_pub.publish(message(MissionExecutionState, deepcopy(self.last_state)))

    def _archive_terminal_mission(self):
        if self.last_state['state'] in (
                MissionExecutionState.STATE_COMPLETED, MissionExecutionState.STATE_FAILED,
                MissionExecutionState.STATE_ABORTED):
            self.journal.event({
                'type': 'MISSION_TERMINATED', 'scoring_stage': RescueTask.STAGE_TASK2B,
                'sim_time': self.node._now(), 'mission_state': self.last_state,
            })

    def _apply(self, kind, assignment=None, reason=None):
        previous = self.last_state['header']['stamp']
        stamp = to_dict(self.node.get_clock().now().to_msg())
        if (stamp['sec'], stamp['nanosec']) < (previous['sec'], previous['nanosec']):
            stamp = previous
        event = {'kind': kind, 'stamp': stamp, 'run_id': self.last_state['run_id'],
                 'mission_id': self.last_state['mission_id']}
        if assignment is not None:
            task = assignment.task
            event.update(step_id=task.step_id, task_id=task.task_id,
                         robot_ids=list(task.assigned_robot_ids))
        if reason is not None:
            event['reason'] = to_dict(reason)
        if not self.scheduler.apply(event):
            raise RuntimeError(f'Dependency scheduler rejected {kind} for {event}')
        self._publish()

    def _interrupt(self):
        node = self.node
        phase = node.phase
        if (node.shutdown_requested or node.estop or node.last_error or node.clock_rewound
                or (phase and (phase.estop_active or phase.phase == phase.PHASE_ESTOP))):
            return 'safety_stop'
        if (phase is None or phase.phase not in (phase.PHASE_TASK2A, phase.PHASE_TASK2B)
                or phase.frozen or phase.reset_in_progress
                or (self.context is not None and context(phase) != self.context)):
            return 'phase_changed'
        if (time.monotonic() - node.phase_received > node.config.settings.phase_heartbeat_timeout_s
                or node.collision.count or node.collision.error):
            return 'safety_stop'
        if node.contact_feed and node.collision.snapshot(
                node._now(), time.monotonic())['state'] != 'CLEAR':
            return 'safety_stop'
        if not node.hardware_ready():
            return 'safety_stop'
        if self.assigned and any(
                a.task.scoring_stage != self._stage() and not a.ending
                for a in self.assigned.values()):
            return 'phase_changed'
        if self._active() and self._stage() != RescueTask.STAGE_TASK2B:
            return 'phase_changed'
        return None

    def _stage(self):
        return (RescueTask.STAGE_TASK2A if self.node.phase.phase == CompetitionState.PHASE_TASK2A
                else RescueTask.STAGE_TASK2B)

    def abort(self, kind='safety_stop'):
        """Abort the mission and release actions; Task 2A may resume after a new phase."""
        self.pending = None
        changed = self._active()
        if self._active():
            self._apply(kind)
        code = TaskReason.SAFETY_STOP if kind == 'safety_stop' else TaskReason.PHASE_CHANGED
        for handle in self.yields.values():
            if handle is not None:
                handle.cancel_goal_async()
        for assignment in self.assigned.values():
            if not assignment.ending:
                assignment.ending = True
                changed = True
                self._event(assignment, RescueEvent.EVENT_CANCELLED, TaskReason(code=code))
        if changed:
            self._save()

    def fail_closed(self):
        """Attempt cancellation even if the evidence store caused the failure."""
        try:
            self.abort()
        finally:
            for assignment in self.assigned.values():
                assignment.ending = True
            self._release_goals()

    def tick(self, now):
        """Advance supervision, dwell, timeouts, release, and eligible dispatch."""
        if self.journal is None:
            if self.node.phase is not None and self.node._rescue_phase():
                self._status('WAITING_FOR_FROZEN_TARGETS')
            return
        self._record_contacts()
        interrupt = self._interrupt()
        if interrupt and (self.assigned or self._active()):
            self.abort(interrupt)
        self._release_goals()
        if interrupt or now <= 0:
            self._status('SAFETY_STOP' if interrupt == 'safety_stop' else 'WAITING_FOR_PHASE')
            return
        stage = str(self._stage())
        if stage not in self.stage_started:
            self.stage_started[stage] = seconds(self.node.phase.phase_started_at)
            self._save()
        if self.orphans:
            self._status('RECOVERING_ACTIONS')
            return
        if self.node.grid is None and self.node.get_parameter('require_map').value:
            self._status('WAITING_FOR_MAP')
            return
        for assignment in list(self.assigned.values()):
            if assignment.ending:
                continue
            if time.monotonic() >= assignment.deadline:
                self._finish(assignment, 'fail', TaskReason.NAVIGATION_TIMEOUT,
                             'rescue step exceeded its execution timeout')
            elif any(time.monotonic() - assignment.blocked_since.get(rid, math.inf)
                     >= BLOCKED_WINDOW_S for rid in assignment.pending):
                self._finish(assignment, 'fail', TaskReason.NAVIGATION_FAILED,
                             'peer blockage exceeded its waiting budget')
            elif (assignment.stalled_since
                  and time.monotonic() - assignment.stalled_since >= BLOCKED_WINDOW_S):
                # Give the robots back for a fresh assignment instead of holding them until
                # the step timeout.
                self._finish(assignment, 'fail', TaskReason.NAVIGATION_FAILED,
                             'no clear stopping point for the remaining robots')
            else:
                self._advance_departure(assignment, now)
                if not self.inject_outcomes and not assignment.ending:
                    self._verify(assignment, now)
        if self._stage() == RescueTask.STAGE_TASK2A:
            self._dispatch_ready(self._basic_steps(), now)
            self._basic_status()
        else:
            if self.pending is not None and not self.assigned:
                self._start_plan()
            if self._active():
                wall = time.monotonic()
                self._dispatch_ready([s for s in self.scheduler.ready_steps()
                                      if self.step_retry_at.get(s['step_id'], 0.0) <= wall],
                                     now)
            self._status('TASK2B_ACTIVE' if self._active() else 'WAITING_FOR_MISSION')

    def _start_plan(self):
        plan, self.pending = self.pending, None
        if context(plan) != self.context or plan.mission_id in self.seen:
            return
        try:
            for step in plan.steps:
                self.targets[step.target_id]
            payload = to_dict(plan)
            payload['header']['stamp'] = to_dict(self.node.get_clock().now().to_msg())
            self.scheduler = DependencyScheduler(payload)
        except (KeyError, TypeError, ValueError) as error:
            self.node.get_logger().error(f'Unusable plan {plan.mission_id}: {error}')
            return
        self.update_mission_id = plan.mission_id
        self.seen.add(plan.mission_id)
        self.mission_revision = 0
        self.step_retries.clear()
        self.step_retry_at.clear()
        self.seen_updates.clear()
        self.virtual_targets.clear()
        self.virtual_steps.clear()
        self.step_layouts.clear()
        self.waiting_steps.clear()
        self._publish_virtual_targets()
        self._publish()

    def _basic_steps(self, include_paused=False):
        busy = {a.task.target_id for a in self.assigned.values()}
        wall = time.monotonic()
        return [{'step_id': '', 'target_id': tid, 'priority': 0, 'predecessor_step_ids': []}
                for tid, target in sorted(self.targets.items(),
                                          key=lambda item: (len(item[1]['zones']), item[0]))
                if target['eligible'] and tid not in self.basic_failed and tid not in busy
                and (include_paused or self.retry_at.get(tid, 0.0) <= wall)
                and (RescueTask.STAGE_TASK2A, '', tid) not in self.journal.completed]

    def _basic_status(self):
        if self.assigned:
            self._status('TASK2A_ACTIVE')
        elif self._basic_steps():
            self._status('WAITING_FOR_REACHABLE_ASSIGNMENT')
        elif self._basic_steps(include_paused=True):
            self._status('TASK2A_RETRY_PAUSE')
        else:
            node = self.node
            self._status('TASK2A_FAILED' if self.basic_failed else 'TASK2A_DONE')
            # On the competition clock, a failed but valid target is not a success.
            # Leave expiry and referee-authorized transitions to system_manager.
            if (self.basic_failed
                    and node.phase.run_mode == CompetitionState.RUN_MODE_COMPETITION):
                return
            reason = ('Task 2A attempts settled and actions released; failed targets: '
                      + ', '.join(sorted(self.basic_failed)) if self.basic_failed
                      else 'all frozen Task 2A targets rescued and actions released')
            if self.finish is not None and self.finish.done():
                try:
                    accepted = self.finish.result().accepted
                except Exception:
                    accepted = False
                if not accepted:
                    self.finish = None
                    self.finish_retry_at = time.monotonic() + 1.0
            if (node.get_parameter('request_finish').value
                    and self.finish is None and time.monotonic() >= self.finish_retry_at
                    and node.phase_client.service_is_ready()):
                self.finish = node.phase_client.call_async(SetCompetitionPhase.Request(
                    run_id=self.context[0], requested_phase=CompetitionState.PHASE_FROZEN,
                    requester_type=SetCompetitionPhase.Request.REQUESTER_SYSTEM,
                    requester_node=node.get_fully_qualified_name(),
                    reason=reason))

    def _status(self, status):
        completed = sorted(key[2] for key in self.journal.completed
                           if key[0] == RescueTask.STAGE_TASK2A) if self.journal else []
        payload = {'status': status, 'completed_targets': completed,
                   'failed_targets': sorted(self.basic_failed),
                   'active_targets': sorted(a.task.target_id for a in self.assigned.values()
                                            if not a.ending),
                   'error': self.node.last_error or self.node.collision.error}
        if self.unavailable:
            payload['unavailable_robot_ids'] = sorted(self.unavailable)
        if self.mission_revision:
            payload.update(
                mission_revision=self.mission_revision, waiting_steps=self.waiting_steps,
                cancelling_steps=sorted(a.task.step_id for a in self.assigned.values()
                                        if a.cancel_reason),
            )
        if payload != self.last_status:
            self.status_pub.publish(String(data=json.dumps(payload)))
            self.last_status = payload

    def _dispatch_ready(self, steps, now):
        node = self.node
        self.waiting_steps = {}
        reserved = {rid for a in self.assigned.values() for rid in a.task.assigned_robot_ids}
        occupied_targets = {a.task.target_id for a in self.assigned.values()}
        reserved_slots = [slot for a in self.assigned.values() for slot in a.target.slots]
        available = {
            rid: robot for rid, robot in node.robots.items()
            if rid not in reserved and rid not in self.yields
            and node.raw_states[rid].run_id == self.context[0]
            and robot.idle(now, node.config.settings.state_stale_s)
            and node.hardware_robot_ready(rid, now)
            and not node.raw_states[rid].faults
            and node.action_clients[(rid, 'rescue')].server_is_ready()
        }
        claimed = {}
        for step in steps:
            if step.get('reassign'):
                for rid in step['required_robot_ids']:
                    claimed.setdefault(rid, step['step_id'])
        for step in sorted(steps, key=lambda step: not step.get('reassign', False)):
            target_id = step['target_id']
            if target_id in occupied_targets:
                continue
            sid = step['step_id']
            data = self.step_layouts.get(sid) or self.targets[target_id]
            slots = data['slots']
            count = len(slots)
            named = set(step.get('required_robot_ids', ()))
            excluded = set(step.get('excluded_robot_ids', ()))
            if self._stage() == RescueTask.STAGE_TASK2B:
                excluded.update(self.unavailable)
            points = step.get('waypoints', ())
            candidates = {rid: robot for rid, robot in available.items()
                          if rid not in excluded and claimed.get(rid, sid) == sid
                          and (not points or node.action_clients[
                              (rid, 'navigation')].server_is_ready())}
            missing = named - candidates.keys()
            if len(candidates) < count or missing:
                if sid in self.step_layouts:
                    self.waiting_steps[sid] = ('required robot unavailable' if missing
                                               else 'insufficient available robots')
                continue
            dwell = self.rules.normal_dwell if count == 1 else self.rules.cooperative_dwell
            if count > 2:
                dwell = max(dwell, PROVISIONAL_DWELL_S)
            target = Target(target_id, 0, slots[0][:2], self.rules.tolerance, count, dwell, slots)
            target = self._resolve_parking(target)
            if target is None:
                if sid in self.step_layouts:
                    self.waiting_steps[sid] = 'no safe reachable assignment'
                continue
            robots = self._choose(target, candidates, reserved_slots, now, named, points)
            if not robots:
                if sid in self.step_layouts:
                    self.waiting_steps[sid] = 'no safe reachable assignment'
                continue
            for rid in robots:
                del available[rid]
            occupied_targets.add(target_id)
            reserved_slots.extend(target.slots)
            self._start(step, robots, target, data['zones'], data['center'])

    def _resolve_parking(self, target):
        node = self.node
        settings = node.config.settings
        if node.grid is None:
            return target
        if node.grid is not self.last_grid:
            self.valid_parking = {}
            self.last_grid = node.grid
        parking_key = (target.target_id, tuple(target.slots))
        if parking_key in self.valid_parking:
            return self.valid_parking[parking_key]
        try:
            node.grid.validate_parking([target], settings)
        except ValueError as error:
            if not node.real_hardware:
                node.get_logger().warning(str(error))
                self.valid_parking[parking_key] = None
                return None
            # Recovered targets without a measured marker yaw default to facing +X, which
            # can put every slot against a wall. Turning the slots (and their approaches)
            # around the target centre keeps each slot's distance to the centre, so the
            # robots stay inside the scoring radius; try that before nudging single slots.
            cx, cy = target.center

            def turn_poses(poses, da):
                c, s = math.cos(da), math.sin(da)
                return tuple(
                    (cx + c * (x - cx) - s * (y - cy), cy + s * (x - cx) + c * (y - cy),
                     math.atan2(math.sin(yaw + da), math.cos(yaw + da)))
                    for x, y, yaw in poses)

            for turn in (180, 90, -90, 135, -135, 45, -45):
                da = math.radians(turn)
                turned = replace(target, slots=turn_poses(target.slots, da),
                                 approaches=turn_poses(target.approaches, da))
                try:
                    node.grid.validate_parking([turned], settings)
                except ValueError:
                    continue
                node.get_logger().info(
                    f'{target.target_id}: turned parking slot(s) {turn} deg around the target'
                )
                self.valid_parking[parking_key] = turned
                self.valid_parking[(turned.target_id, tuple(turned.slots))] = turned
                return turned
            offset = max(0.0, self.rules.tolerance - self.rules.arrival - 1e-6)
            radii = (0.0, 0.5 * offset, offset) if offset > 0 else (0.0,)
            angles = tuple(
                math.radians(d)
                for d in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180)
            )
            dirs = [(0.0, 0.0)] + [
                (r * math.cos(a), r * math.sin(a)) for r in radii[1:] for a in angles
            ]
            margin = settings.entry_clearance_m + 2 * self.rules.arrival
            chosen = []
            for x, y, yaw in target.slots:
                found = None
                for dyaw in angles:
                    cyaw = math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw))
                    for ox, oy in dirs:
                        stop = (x + ox, y + oy, cyaw)
                        if any(
                            polygon_gap(footprint(*stop, settings), footprint(*prev, settings))
                            <= margin
                            for prev in chosen
                        ):
                            continue
                        single = Target(
                            target.target_id,
                            0,
                            (x + ox, y + oy),
                            target.radius,
                            1,
                            target.dwell,
                            (stop,),
                        )
                        try:
                            node.grid.validate_parking([single], settings)
                        except ValueError:
                            continue
                        found = stop
                        break
                    if found is not None:
                        break
                if found is None:
                    node.get_logger().warning(str(error))
                    self.valid_parking[parking_key] = None
                    return None
                chosen.append(found)
            adjusted = replace(target, slots=tuple(chosen))
            node.get_logger().info(
                f'{target.target_id}: adjusted parking slot(s) to fit map clearance'
            )
            self.valid_parking[parking_key] = adjusted
            self.valid_parking[(adjusted.target_id, tuple(adjusted.slots))] = adjusted
            return adjusted
        self.valid_parking[parking_key] = target
        return target

    def _choose(self, target, available, reserved_slots, now, named=(), points=()):
        node = self.node
        settings = node.config.settings
        target = self._resolve_parking(target)
        if target is None:
            return None
        slots = target.slots
        parked = [footprint(*slot, settings) for slot in slots]
        margin = settings.entry_clearance_m + 2 * self.rules.arrival
        if (any(polygon_gap(a, b) <= margin for a, b in combinations(parked, 2))
                or any(polygon_gap(p, footprint(*slot, settings)) <= margin
                       for p in parked for slot in reserved_slots)):
            return None
        # Check actual peer footprints as well as reserved future slots. Nav2 owns routes.
        peers = [r for r in node.robots.values()
                 if visible_peer(node, r, now, settings.state_stale_s)]
        cost = node.grid if node.grid is not None else math.dist
        # After a failure prefer other robots: the one that failed is often hemmed in (for
        # example next to its partner after a cooperative hold) and would fail the same way.
        # A robot already parked on one of this target's zones keeps that zone: moving it
        # sideways to the neighbouring zone is a tight manoeuvre and makes its partner squeeze
        # in from the other side.
        avoid = self.retry_avoid.get(target.target_id, ())
        tolerance = self._parked_radius()
        via = {}
        if points:
            if node.grid is None:
                return None
            legs = sum(cost(a, b) for a, b in zip(points, points[1:]))
            if not math.isfinite(legs):
                return None
            for rid, robot in available.items():
                via[rid] = cost((robot.x, robot.y), points[0]) + legs
            onward = [cost(points[-1], slot[:2]) for slot in slots]
        choices = []
        for group in combinations(sorted(available), target.required):
            if not set(named).issubset(group):
                continue
            for robots in permutations(group):
                distances = []
                for i, r in enumerate(robots):
                    here = (available[r].x, available[r].y)
                    if points:
                        distances.append(via[r] + onward[i])
                        continue
                    distances.append(0.0 if math.dist(here, slots[i][:2]) <= tolerance
                                     else cost(here, slots[i][:2]))
                if not all(math.isfinite(d) for d in distances) or any(entry_conflict(
                        target, i, available[r], [p for p in peers if p.robot_id not in group],
                        settings) for i, r in enumerate(robots)):
                    continue
                displaced = sum(
                    any(j != i and math.dist((available[r].x, available[r].y), slots[j][:2])
                        <= tolerance for j in range(len(slots)))
                    for i, r in enumerate(robots))
                penalty = sum(r in avoid for r in robots)
                stuck = sum(distances[i] > 0 and self._stuck(r, available[r])
                            for i, r in enumerate(robots))
                choices.append((penalty, stuck, displaced, max(distances), sum(distances),
                                robots))
        return min(choices)[5] if choices else None

    def _parked_radius(self):
        return max(self.rules.arrival, self.rules.tolerance - PARKED_MARGIN_M)

    def _stuck(self, rid, robot):
        return any(math.dist((robot.x, robot.y), spot) <= STUCK_RADIUS_M
                   for spot in self.stuck_spots.get(rid, ()))

    def _note_departure(self, assignment, rid, left):
        """Remember a spot the robot could not leave; forget it once the robot leaves it."""
        origin, robot = assignment.origins.get(rid), self.node.robots.get(rid)
        if origin is None or robot is None:
            return
        moved = math.dist(origin, (robot.x, robot.y)) > STUCK_RADIUS_M
        spots = self.stuck_spots.get(rid, [])
        if left and moved:
            self.stuck_spots[rid] = [s for s in spots if math.dist(origin, s) > STUCK_RADIUS_M]
        elif not left and not moved and not any(
                math.dist(origin, s) <= STUCK_RADIUS_M for s in spots):
            self.stuck_spots[rid] = spots + [list(origin)]

    def _start(self, step, robots, target, zones, scoring_center):
        node = self.node
        stamp = node.get_clock().now().to_msg()
        task2b = self._stage() == RescueTask.STAGE_TASK2B
        poses = [message(PoseStamped, {'header': {'frame_id': 'map', 'stamp': to_dict(stamp)},
                                       'pose': zone['pose']}) for zone in zones]
        task = RescueTask(
            run_id=self.context[0], map_id=self.context[1], map_revision=self.context[2],
            task_id=uuid.uuid4().hex, target_id=target.target_id, scoring_stage=self._stage(),
            mission_id=self.last_state['mission_id'] if task2b else '', step_id=step['step_id'],
            task_type=RescueTask.TYPE_NORMAL if len(robots) == 1 else RescueTask.TYPE_COOPERATIVE,
            state=RescueTask.STATE_ASSIGNED, priority=step['priority'],
            assigned_robot_ids=list(robots),
            goal_poses=poses, zone_tolerance_m=self.rules.tolerance)
        task.header.frame_id = 'map'
        task.header.stamp = stamp
        ns = round(target.dwell * 1e9)
        task.required_dwell.sec, task.required_dwell.nanosec = divmod(ns, 10**9)
        if task2b:
            predecessors = set(step['predecessor_step_ids'])
            task.predecessor_task_ids = [s['task_id'] for s in self.last_state['steps']
                                         if s['step_id'] in predecessors]
        assignment = Assignment(task, target, time.monotonic() + self.step_timeout,
                                scoring_center=scoring_center,
                                waypoints=step.get('waypoints', ()),
                                excluded_robot_ids=frozenset(step.get('excluded_robot_ids', ())))
        assignment.origins = {r: (node.robots[r].x, node.robots[r].y) for r in robots}
        assignment.pending = self._departure_order(assignment)
        self.assigned[task.task_id] = assignment
        if task2b:
            self._apply('start', assignment)
        self._event(assignment, RescueEvent.EVENT_ASSIGNED)
        self.tasks_pub.publish(task)
        self._advance_departure(assignment, node._now())

    def _departure_order(self, assignment):
        # Keep zone indices fixed and engage robots already in their zones first.
        ids = assignment.task.assigned_robot_ids
        cost = self.node.grid if self.node.grid is not None else math.dist
        robots = self.node.robots

        def order(rid):
            robot = robots[rid]
            slot = assignment.target.slots[ids.index(rid)]
            here = (robot.x, robot.y)
            return (math.dist(here, slot[:2]) > self._parked_radius(),
                    sum(self._near_route(robot, slot, robots[p]) for p in ids if p != rid),
                    -cost(here, slot[:2]), rid)

        return sorted(ids, key=order)

    def _advance_departure(self, assignment, now):
        if not assignment.pending or time.monotonic() < assignment.retry_after:
            return
        assignment.making_way &= set(self.yields)
        if assignment.making_way:
            return
        ids, target = assignment.task.assigned_robot_ids, assignment.target
        node = self.node
        settings = node.config.settings
        if any(goal.kind == 'navigation' for goal in assignment.goals.values()):
            return
        for partner in assignment.goals:
            robot = node.robots.get(partner)
            i = ids.index(partner)
            if not (robot and robot.healthy(now, settings.state_stale_s)
                    and robot.mode == RobotState.MODE_HOLDING
                    and robot.active_task == assignment.task.task_id and robot.stationary()
                    and math.dist((robot.x, robot.y), target.slots[i][:2]) <= self.rules.tolerance):
                assignment.holding_since.pop(partner, None)
                assignment.stalled_since = 0.0
                return
            if robot.stamp - assignment.holding_since.setdefault(partner, robot.stamp) < (
                    settings.holding_stable_s):
                return

        candidates = assignment.pending
        if candidates[0] in assignment.blocked_since:
            candidates = candidates[:1]
        for rid in candidates:
            robot = node.robots.get(rid)
            if (not robot or not robot.idle(now, settings.state_stale_s)
                    or not node.hardware_robot_ready(rid, now)
                    or not node.action_clients[(rid, 'rescue')].server_is_ready()):
                continue
            index = ids.index(rid)
            peers = [p for p in node.robots.values()
                     if p.robot_id != rid and visible_peer(node, p, now, settings.state_stale_s)]
            passed = assignment.passed.get(rid, 0)
            if passed < len(assignment.waypoints):
                point = assignment.waypoints[passed]
                grid = node.grid
                if (grid is None or not grid.free(grid.cell(point))
                        or not math.isfinite(grid((robot.x, robot.y), point))
                        or not node.action_clients[(rid, 'navigation')].server_is_ready()):
                    continue
                heading = math.atan2(point[1] - robot.y, point[0] - robot.x)
                waypoint = replace(target, slots=((*point, heading),), required=1)
                if entry_conflict(waypoint, 0, robot, peers, settings):
                    continue
                self._send_waypoint(assignment, rid, point, heading)
                return
            stop_pose = self._departure_pose(assignment, index, robot, peers)
            if stop_pose is not None:
                break
        else:
            assignment.stalled_since = assignment.stalled_since or time.monotonic()
            return
        assignment.stalled_since = 0.0
        assignment.pending.remove(rid)
        assignment.goals[rid] = Goal(list(uuid.uuid4().bytes))
        self._save()  # Persist only actions actually about to be sent.
        try:
            self._dispatch(assignment, index, rid, stop_pose)
        except Exception as error:
            self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))

    def _departure_pose(self, assignment, index, robot, peers):
        target = assignment.target
        settings, grid = self.node.config.settings, self.node.grid
        pose = assignment.task.goal_poses[index]
        blocked_by = entry_conflict(target, index, robot, peers, settings)
        if not blocked_by:
            return pose
        if blocked_by not in assignment.goals:
            return None

        # A parked partner can have a different heading from its planned pose.
        # Move the commanded parking point and/or heading inside the zone without moving
        # the authoritative zone centre or reducing the required chassis clearance.
        x, y, yaw = target.slots[index]
        peer = next(p for p in peers if p.robot_id == blocked_by)
        delta_x, delta_y = x - peer.x, y - peer.y
        length = math.hypot(delta_x, delta_y)
        offset = max(0.0, self.rules.tolerance - self.rules.arrival - 1e-6)
        base_angle = math.atan2(delta_y, delta_x) if length > 0 else yaw
        dirs = [(0.0, 0.0)]
        if offset > 0:
            for deg in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
                ang = base_angle + math.radians(deg)
                dirs.append((offset * math.cos(ang), offset * math.sin(ang)))
        yaw_offsets = tuple(
            math.radians(d)
            for d in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180)
        )
        reserved = [slot for other in self.assigned.values() if other is not assignment
                    for slot in other.target.slots]
        for dyaw in yaw_offsets:
            cyaw = math.atan2(math.sin(yaw + dyaw), math.cos(yaw + dyaw))
            for ox, oy in dirs:
                stop = (x + ox, y + oy, cyaw)
                slots = list(target.slots)
                slots[index] = stop
                candidate = replace(target, slots=tuple(slots))
                if entry_conflict(candidate, index, robot, peers, settings):
                    continue
                if any(polygon_gap(footprint(*stop, settings), footprint(*slot, settings))
                       <= settings.entry_clearance_m + 2 * self.rules.arrival for slot in reserved):
                    continue
                if grid is not None:
                    try:
                        grid.validate_parking([candidate], settings)
                    except ValueError:
                        continue
                    if not math.isfinite(grid((robot.x, robot.y), stop[:2])):
                        continue
                pose = deepcopy(pose)
                pose.pose.position.x, pose.pose.position.y = stop[:2]
                pose.pose.orientation.x = 0.0
                pose.pose.orientation.y = 0.0
                pose.pose.orientation.z = math.sin(cyaw / 2.0)
                pose.pose.orientation.w = math.cos(cyaw / 2.0)
                return pose
        return None

    def _near_route(self, robot, slot, peer):
        """Conservative peer evidence for a temporary Nav2 obstruction."""
        start, goal, other = (robot.x, robot.y), slot[:2], (peer.x, peer.y)
        settings = self.node.config.settings
        reach = 2 * math.hypot(settings.footprint_rear_m, settings.footprint_half_width_m)
        if min(math.dist(start, other), math.dist(goal, other)) <= reach:
            return True
        cost = self.node.grid
        if cost is None:
            return False
        direct = cost(start, goal)
        via_peer = cost(start, other) + cost(other, goal)
        return math.isfinite(direct) and via_peer <= direct + reach

    def _retry_blocked(self, assignment, rid, result):
        if (assignment.ending or self._interrupt()
                or result.reason.code != TaskReason.NAVIGATION_FAILED
                or (result.terminal_state != ExecuteRescueTask.Result.TERMINAL_BLOCKED
                    and not PEER_NAV_ERROR.search(result.reason.detail))):
            return False
        node = self.node
        now, wall = node._now(), time.monotonic()
        robot = node.robots.get(rid)
        stale = node.config.settings.state_stale_s
        slot = assignment.target.slots[assignment.task.assigned_robot_ids.index(rid)]
        if not (robot and robot.healthy(now, stale) and any(
                p.robot_id != rid and visible_peer(node, p, now, stale)
                and self._near_route(robot, slot, p)
                for p in node.robots.values())):
            return False
        started = assignment.blocked_since.setdefault(rid, wall)
        if wall + BLOCKED_RETRY_S >= min(started + BLOCKED_WINDOW_S, assignment.deadline):
            return False
        assignment.holding_since.pop(rid, None)
        if not assignment.goals and any(
                p not in assignment.blocked_since for p in assignment.pending):
            # A partner still waiting at its start may be what blocks this robot (both
            # wait in the start area): it leaves first, and this robot follows it.
            del assignment.blocked_since[rid]
            assignment.pending.append(rid)
        else:
            assignment.pending.insert(0, rid)
            assignment.retry_after = wall + BLOCKED_RETRY_S
        detail = f'{rid} waiting to retry: {result.reason.detail}'
        self._event(assignment, RescueEvent.EVENT_BLOCKED,
                    TaskReason(code=TaskReason.NAVIGATION_FAILED, detail=detail))
        self._make_way(assignment, rid, slot)
        return True

    def _make_way(self, assignment, rid, slot):
        """Move robots that stand still without an action off a blocked robot's route."""
        node, grid = self.node, self.node.grid
        if grid is None:
            return
        settings = node.config.settings
        now = node._now()
        robot = node.robots[rid]
        route = grid.path((robot.x, robot.y), slot[:2])
        if not route:
            return  # the map itself has no way through; moving peers cannot help
        spots = []
        reserved = {robot for other in self.assigned.values()
                    for robot in other.task.assigned_robot_ids}
        for pid, peer in sorted(node.robots.items()):
            if (pid in self.unavailable or pid in assignment.excluded_robot_ids
                    or pid in reserved or pid in self.yields
                    or not peer.idle(now, settings.state_stale_s)
                    or not node.hardware_robot_ready(pid, now)
                    or not node.action_clients[(pid, 'navigation')].server_is_ready()
                    or not self._near_route(robot, slot, peer)):
                continue
            spot = self._yield_spot(peer, route, spots)
            if spot is None:
                node.get_logger().warning(f'{pid} blocks {rid} but has no clear spot to move to')
                continue
            spots.append(spot)
            self._send_yield(assignment, pid, rid, peer, spot)

    def _yield_spot(self, peer, route, taken):
        """Nearest reachable spot with room to turn, clear of the route, robots and zones."""
        settings, grid = self.node.config.settings, self.node.grid
        body = math.hypot(settings.footprint_rear_m, settings.footprint_half_width_m)
        reach = 2 * body
        others = [(r.x, r.y) for r in self.node.robots.values() if r.robot_id != peer.robot_id]
        zones = [slot[:2] for target in (*self.targets.values(), *self.step_layouts.values())
                 for slot in target['slots']]
        keep_clear = others + zones + list(taken) + route
        distances = grid.reachable((peer.x, peer.y), YIELD_RADIUS_M,
                                   avoid=[(x, y, body + settings.footprint_half_width_m)
                                          for x, y in others])
        for cell, _ in sorted(distances.items(), key=lambda item: (item[1], item[0])):
            point = grid.point(cell)
            if (all(math.dist(point, p) > reach for p in keep_clear)
                    and grid.clear(point, body + settings.allocation_clearance_m / 2)):
                return point
        return None

    def _send_yield(self, assignment, pid, rid, peer, spot):
        node = self.node
        heading = math.atan2(spot[1] - peer.y, spot[0] - peer.x)
        goal = ExecuteNavigationGoal.Goal(
            run_id=self.context[0], request_id=f'yield-{uuid.uuid4().hex}',
            map_id=self.context[1], map_revision=self.context[2],
            purpose=ExecuteNavigationGoal.Goal.PURPOSE_TRANSIT,
            xy_tolerance_m=0.15, yaw_tolerance_rad=math.pi)
        goal.timeout.sec = int(YIELD_TIMEOUT_S)
        goal.goal_pose.header.frame_id = 'map'
        goal.goal_pose.header.stamp = node.get_clock().now().to_msg()
        goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y = spot
        goal.goal_pose.pose.orientation.z = math.sin(heading / 2)
        goal.goal_pose.pose.orientation.w = math.cos(heading / 2)
        self.yields[pid] = None
        assignment.making_way.add(pid)
        future = node.action_clients[(pid, 'navigation')].send_goal_async(goal)
        future.add_done_callback(lambda f: self._yield_accepted(pid, f))
        node.get_logger().info(
            f'{pid} makes way for {rid}: ({peer.x:.2f}, {peer.y:.2f}) -> '
            f'({spot[0]:.2f}, {spot[1]:.2f})')
        self.journal.event({
            'type': 'YIELD', 'sim_time': node._now(), 'robot_id': pid, 'for_robot_id': rid,
            'target_id': assignment.task.target_id, 'task_id': assignment.task.task_id,
            'from': [peer.x, peer.y], 'to': list(spot)})

    def _yield_accepted(self, pid, future):
        try:
            handle = future.result()
        except Exception:
            handle = None
        if handle is None or not handle.accepted:
            self.yields.pop(pid, None)
            return
        self.yields[pid] = handle
        if pid in self.unavailable or self._interrupt():
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda _: self.yields.pop(pid, None))

    def _send_waypoint(self, assignment, rid, point, heading):
        task = assignment.task
        goal = ExecuteNavigationGoal.Goal(
            run_id=task.run_id, request_id=f'waypoint-{uuid.uuid4().hex}',
            map_id=task.map_id, map_revision=task.map_revision,
            purpose=ExecuteNavigationGoal.Goal.PURPOSE_TRANSIT,
            xy_tolerance_m=0.10, yaw_tolerance_rad=math.pi)
        goal.timeout.sec = max(1, math.ceil(assignment.deadline - time.monotonic()))
        goal.goal_pose.header.frame_id = 'map'
        goal.goal_pose.header.stamp = self.node.get_clock().now().to_msg()
        pose = goal.goal_pose.pose
        pose.position.x, pose.position.y = map(float, point)
        pose.orientation.z, pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        action = Goal(list(uuid.uuid4().bytes), kind='navigation')
        assignment.goals[rid] = action
        assignment.stalled_since = 0.0
        self._save()
        client = self.node.action_clients[(rid, 'navigation')]

        def ended(future):
            if assignment.goals.get(rid) is not action:
                return
            try:
                reply = future.result()
            except Exception as error:
                self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))
                return
            del assignment.goals[rid]
            self._save()
            if assignment.ending:
                return
            result = reply.result
            final = result.final_pose.pose.position
            if (reply.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                    or result.terminal_state != result.TERMINAL_SUCCEEDED
                    or result.final_pose.header.frame_id != 'map'
                    or not math.dist((final.x, final.y), point) <= 0.15):
                self._finish(assignment, 'fail', TaskReason.NAVIGATION_FAILED,
                             f'{rid} waypoint failed: {result.reason.detail}', robot=rid)
                return
            assignment.passed[rid] = assignment.passed.get(rid, 0) + 1
            self.journal.event({
                'type': 'WAYPOINT_REACHED', 'sim_time': self.node._now(),
                'scoring_stage': task.scoring_stage, 'mission_id': task.mission_id,
                'step_id': task.step_id, 'task_id': task.task_id, 'target_id': task.target_id,
                'robot_ids': [rid], 'position': point, 'index': assignment.passed[rid] - 1,
                'actual_position': [final.x, final.y],
            })

        def accepted(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    assignment.goals.pop(rid, None)
                    self._save()
                    self._finish(assignment, 'fail', TaskReason.NAVIGATION_FAILED,
                                 f'{rid} rejected waypoint', robot=rid)
                    return
                if assignment.ending:
                    handle.cancel_goal_async()
                handle.get_result_async().add_done_callback(ended)
            except Exception as error:
                self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))

        try:
            client.send_goal_async(goal, goal_uuid=UUID(uuid=action.uuid)).add_done_callback(
                accepted)
        except Exception as error:
            self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))

    def _dispatch(self, assignment, index, rid, stop_pose):
        task = assignment.task
        robot = self.node.robots[rid]
        stop = (stop_pose.pose.position.x, stop_pose.pose.position.y)
        arrival = self.rules.arrival
        if robot.stationary() and math.dist((robot.x, robot.y), stop) <= self._parked_radius():
            arrival = self._parked_radius()
        goal = ExecuteRescueTask.Goal(
            run_id=task.run_id, map_id=task.map_id, map_revision=task.map_revision,
            task_id=task.task_id, target_id=task.target_id, target_type=task.task_type,
            rescue_zone_index=index, rescue_pose=stop_pose, arrival_xy_tolerance_m=arrival)
        client = self.node.action_clients[(rid, 'rescue')]
        future = client.send_goal_async(goal, goal_uuid=UUID(uuid=assignment.goals[rid].uuid))
        future.add_done_callback(
            lambda f, a=assignment, robot=rid: self._accepted(a, robot, f))

    def _accepted(self, assignment, robot, future):
        if self.journal is None:
            return
        try:
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(
                    lambda f: self._ended(assignment, robot, f))
            else:
                assignment.goals.pop(robot, None)
                self._save()
                self._finish(assignment, 'fail', TaskReason.NAVIGATION_FAILED,
                             f'{robot} rejected the rescue action')
        except Exception as error:
            self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))

    def _ended(self, assignment, robot, future):
        if self.journal is None:
            return
        try:
            result = future.result().result
        except Exception as error:
            self._finish(assignment, 'fail', TaskReason.INTERNAL_ERROR, str(error))
            return
        assignment.goals.pop(robot, None)
        self._save()
        if self._retry_blocked(assignment, robot, result):
            return
        code = result.reason.code or TaskReason.NAVIGATION_FAILED
        detail = f'{robot} action ended before verifier completion: {result.reason.detail}'
        self._finish(assignment, 'fail', code, detail, robot=robot)

    def _release_goals(self):
        wall = time.monotonic()
        if self.orphans and wall >= self.next_orphan_poll:
            self.next_orphan_poll = wall + 0.5
            if self._poll_goals(self.orphans, wall):
                self._save()
        for key, assignment in list(self.assigned.items()):
            if assignment.ending and wall >= assignment.retry_cancel_at:
                assignment.retry_cancel_at = wall + 0.5
                changed = self._poll_goals(assignment.goals, wall)
                if assignment.cancel_reason:
                    assignment.making_way &= self.yields.keys()
                    for rid in assignment.making_way:
                        handle = self.yields[rid]
                        if handle is not None:
                            handle.cancel_goal_async()
                    if assignment.making_way:
                        if changed:
                            self._save()
                        continue
                if not assignment.goals:
                    del self.assigned[key]
                    if assignment.cancel_reason and self._active():
                        self._event(assignment, RescueEvent.EVENT_CANCELLED,
                                    assignment.cancel_reason)
                        self._apply('cancel', assignment, assignment.cancel_reason)
                if changed:
                    self._save()

    def _poll_goals(self, goals, wall):
        changed = False
        for rid, goal in list(goals.items()):
            client = self.node.cancel_clients[(rid, goal.kind)]
            if client.service_is_ready():
                request = CancelGoal.Request()
                request.goal_info.goal_id = UUID(uuid=goal.uuid)
                client.call_async(request)
            if self._terminal(rid, goal, wall):
                del goals[rid]
                changed = True
        return changed

    def _terminal(self, rid, goal, wall):
        client, service_type = self.node.result_clients[(rid, goal.kind)]
        if goal.probe is None:
            if client.service_is_ready():
                goal.probe = client.call_async(service_type.Request(goal_id=UUID(uuid=goal.uuid)))
                goal.probe_since = wall
            return False
        if not goal.probe.done():
            if wall - goal.probe_since >= 2:
                goal.probe.cancel()
                goal.probe = None
            return False
        result, goal.probe = goal.probe, None
        status = result.result().status
        if status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                      GoalStatus.STATUS_CANCELED):
            return True
        if status == GoalStatus.STATUS_UNKNOWN:
            goal.unknown_at = goal.unknown_at or wall
            robot = self.node.robots.get(rid)
            return bool(wall - goal.unknown_at >= 2 and robot and robot.idle(
                self.node._now(), self.node.config.settings.state_stale_s))
        return False

    def _verify(self, assignment, now):
        verifier = assignment.verifier
        task = assignment.task
        ids = task.assigned_robot_ids
        group = [self.node.robots[rid] for rid in ids if rid in self.node.robots]
        valid = len(group) == len(ids) and all(
            r.mode == RobotState.MODE_HOLDING and r.active_task == task.task_id and r.stationary()
            for r in group)
        previous = verifier.start
        target = replace(assignment.target, center=assignment.scoring_center,
                         radius=scoring_radius(assignment.target.required))
        done, reset, _ = verifier.update(
            now, group if valid else [], target, self.node.config.settings, valid)
        if reset:
            self._event(assignment, RescueEvent.EVENT_DWELL_RESET,
                        TaskReason(code=TaskReason.DWELL_RESET))
        if verifier.start is not None and (previous is None or reset):
            self._event(assignment, RescueEvent.EVENT_DWELL_STARTED)
        if done:
            self._finish(assignment, 'complete')

    def _finish(self, assignment, kind, code=TaskReason.NONE, detail='', robot=None):
        if assignment.ending:
            return
        interrupt = self._interrupt()
        if interrupt:
            self.abort(interrupt)
            return
        provisional = (kind == 'complete'
                       and assignment.task.scoring_stage == RescueTask.STAGE_TASK2B
                       and assignment.target.required > 2)
        reason = TaskReason(code=code, detail=PROVISIONAL_DWELL_DETAIL if provisional else detail)
        types = {'complete': RescueEvent.EVENT_COMPLETED, 'fail': RescueEvent.EVENT_FAILED,
                 'cancel': RescueEvent.EVENT_CANCELLED}
        self._event(assignment, types[kind], reason, provisional=provisional)
        assignment.ending = True
        task = assignment.task
        target_id = task.target_id
        if kind == 'complete':
            self.retry_avoid.pop(target_id, None)
            for rid in task.assigned_robot_ids:
                self._note_departure(assignment, rid, left=True)
        elif kind == 'fail' and code == TaskReason.NAVIGATION_FAILED and robot is not None:
            self._note_departure(assignment, robot, left=False)
        if task.scoring_stage == RescueTask.STAGE_TASK2B:
            if not (kind == 'fail' and self._retry_step(assignment, robot)):
                self._apply(kind, assignment, reason)
        else:
            if kind == 'fail':
                self.retry_at[target_id] = time.monotonic() + self.retry_backoff
                if code != TaskReason.NAVIGATION_TIMEOUT:
                    self.retry_avoid[target_id] = {robot} if robot else set(task.assigned_robot_ids)
                retries = self.navigation_retries.get(target_id, 0)
                # Keep the additional reassignments for navigation failures which did not
                # already use the in-place peer wait budget.
                if (code == TaskReason.NAVIGATION_FAILED and robot is not None
                        and robot not in assignment.blocked_since and retries < NAVIGATION_RETRIES):
                    self.navigation_retries[target_id] = retries + 1
                else:
                    failures = self.basic_failures.get(target_id, 0) + 1
                    self.basic_failures[target_id] = failures
                    if failures >= self.node.config.settings.max_attempts:
                        self.basic_failed.add(target_id)
            self._save()

    def _retry_step(self, assignment, robot):
        """Requeue a failed Task 2B step instead of failing it; False once out of retries."""
        task = assignment.task
        sid = task.step_id
        retries = self.step_retries.get(sid, 0)
        if retries >= self.step_retry_limit:
            return False
        stamp = to_dict(self.node.get_clock().now().to_msg())
        previous = self.last_state['header']['stamp']
        if (stamp['sec'], stamp['nanosec']) < (previous['sec'], previous['nanosec']):
            stamp = previous
        try:
            self.scheduler = self.scheduler.revised([], {}, stamp, requeue={sid})
        except ValueError as error:
            self.node.get_logger().warning(f'{sid}: cannot requeue the failed step: {error}')
            return False
        self.step_retries[sid] = retries + 1
        self.step_retry_at[sid] = time.monotonic() + self.retry_backoff
        # The robot that failed is often hemmed in and would fail the same way (_choose).
        self.retry_avoid[task.target_id] = {robot} if robot else set(task.assigned_robot_ids)
        self.node.get_logger().info(
            f'{sid} ({task.target_id}) failed; retry {retries + 1} of {self.step_retry_limit} '
            f'in {self.retry_backoff:.0f} s')
        self._publish()
        return True

    def _event(self, assignment, event_type, reason=None, *, provisional=False):
        task = assignment.task
        reason = reason or TaskReason()
        now = self.node.get_clock().now().to_msg()
        index = list(range(len(task.assigned_robot_ids)))
        raw = self.node.raw_states
        poses = [raw[r].pose.pose if r in raw else Pose()
                 for r in task.assigned_robot_ids]
        event_name = {RescueEvent.EVENT_ASSIGNED: 'ASSIGNED',
                      RescueEvent.EVENT_BLOCKED: 'BLOCKED',
                      RescueEvent.EVENT_DWELL_STARTED: 'DWELL_STARTED',
                      RescueEvent.EVENT_DWELL_RESET: 'DWELL_RESET',
                      RescueEvent.EVENT_COMPLETED: 'COMPLETED', RescueEvent.EVENT_FAILED: 'FAILED',
                      RescueEvent.EVENT_CANCELLED: 'CANCELLED'}[event_type]
        saved = self.journal.event({
            'type': 'PROVISIONAL_DWELL_MET' if provisional else event_name,
            'sim_time': seconds(now), 'scoring_stage': task.scoring_stage,
            'mission_id': task.mission_id, 'step_id': task.step_id,
            'target_id': task.target_id, 'task_id': task.task_id,
            'robot_ids': list(task.assigned_robot_ids), 'robot_poses': [to_dict(p) for p in poses],
            'zone_indices': index, 'zone_centers': [s[:2] for s in assignment.target.slots],
            'zone_tolerance_m': task.zone_tolerance_m, 'required_dwell_s': assignment.target.dwell,
            'target_reference': assignment.scoring_center,
            'scoring_radius_m': scoring_radius(assignment.target.required),
            'dwell_elapsed_s': assignment.verifier.elapsed, 'reason': to_dict(reason),
        })
        if not saved or provisional:
            return
        msg = RescueEvent(
            run_id=task.run_id, event_id=saved['event_id'], task_id=task.task_id,
            target_id=task.target_id, mission_id=task.mission_id, step_id=task.step_id,
            scoring_stage=task.scoring_stage, event_type=event_type,
            robot_ids=task.assigned_robot_ids, robot_poses=poses, rescue_zone_indices=index,
            reason=reason)
        msg.header.frame_id = 'map'
        msg.header.stamp = now
        ns = round(assignment.verifier.elapsed * 1e9)
        msg.dwell_elapsed.sec, msg.dwell_elapsed.nanosec = divmod(ns, 10**9)
        self.node.event_pub.publish(msg)

    def _record_contacts(self):
        contacts = self.node.collision.events
        while contacts:
            self.journal.event({'type': 'COLLISION', **contacts.pop(0)})
            self._save()

    def on_rescue_event(self, event):
        """Accept injected outcomes only in the explicit ROS test harness."""
        a = self.assigned.get(event.task_id)
        if a is None or event.scoring_stage != RescueEvent.STAGE_TASK2B:
            return
        task = a.task
        if ((event.run_id, event.mission_id, event.step_id, event.target_id)
                != (task.run_id, task.mission_id, task.step_id, task.target_id)
                or event.robot_ids != task.assigned_robot_ids):
            return
        kind = {RescueEvent.EVENT_COMPLETED: 'complete', RescueEvent.EVENT_FAILED: 'fail',
                RescueEvent.EVENT_CANCELLED: 'cancel'}.get(event.event_type)
        if time.monotonic() >= a.deadline:
            self._finish(a, 'fail', TaskReason.NAVIGATION_TIMEOUT)
        elif kind:
            self._finish(a, kind, event.reason.code, event.reason.detail)
