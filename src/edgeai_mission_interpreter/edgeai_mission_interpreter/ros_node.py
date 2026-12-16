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
Asynchronous submit -> interpreter (model first) -> validator -> terminal intake.

With ``output: rescue_update`` (Stage 3, card 10b) every instruction goes to the model with
the current targets, steps and robots; the reading becomes Ye's update_json (stage3.py), is
checked, and is submitted to /edge/submit_rescue_update; the intake is published as before.
The node keeps the plan it updates (mission_id, last revision, steps it submitted) and the
records for instructions.json and llm_outputs.json (/edge/export_interpreter_records).
``output: mission_plan`` keeps the Task 2B path.

Interpretation runs on one worker thread so a model call of a few seconds
never blocks the timer, the submit service or pending validations. Requests
are interpreted one at a time, in arrival order.
"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
from uuid import uuid4

from edgeai_common.config import find_config_dir
from edgeai_rescue_coordinator.ros_support import ContextNode
from edgeai_robot_interfaces.msg import CompetitionState, MissionExecutionState
from edgeai_robot_interfaces.msg import MissionIntakeResult, MissionPlan, MissionStep
from edgeai_robot_interfaces.msg import MissionStepState, MissionValidationIssue, RobotState
from edgeai_robot_interfaces.msg import RobotStateArray
from edgeai_robot_interfaces.srv import SubmitMission, SubmitRescueUpdate, ValidateMission
import rclpy
from std_srvs.srv import Trigger

from . import stage3
from .interpreter import registry_from_target_list
from .model import load_config, ModelInterpreter

EXPORT_SERVICE = '/edge/export_interpreter_records'
# Seconds to wait for /edge/submit_rescue_update: the coordinator plans routes and stopping
# places before it accepts an update, which can take longer than a plan validation.
UPDATE_TIMEOUT_S = 15.0
# MissionStepState -> the status words of the Stage 3 prompt.
STEP_STATUS = {MissionStepState.STATE_WAITING_FOR_PREDECESSORS: 'pending',
               MissionStepState.STATE_READY: 'pending',
               MissionStepState.STATE_IN_PROGRESS: 'ongoing',
               MissionStepState.STATE_COMPLETED: 'completed',
               MissionStepState.STATE_FAILED: 'failed',
               MissionStepState.STATE_BLOCKED: 'pending',
               MissionStepState.STATE_CANCELLED: 'cancelled'}
# Mission states in which the coordinator still takes updates to that mission.
ACTIVE = (MissionExecutionState.STATE_IDLE, MissionExecutionState.STATE_EXECUTING)
ROBOT_STATUS = {RobotState.MODE_STANDBY: 'idle', RobotState.MODE_NAVIGATING: 'busy',
                RobotState.MODE_HOLDING: 'busy', RobotState.MODE_EXPLORING: 'exploring',
                RobotState.MODE_OFFLINE: 'offline', RobotState.MODE_SAFE: 'safe',
                RobotState.MODE_ESTOP: 'estop', RobotState.MODE_ERROR: 'error'}


def map_bounds(targets: dict) -> tuple[float, float, float, float]:
    """Return (x_min, x_max, y_min, y_max) of the frozen target list's map in metres."""
    m = targets['map']
    x0, y0 = m['origin']['x'], m['origin']['y']
    return (x0, x0 + m['width_cells'] * m['resolution_m'],
            y0, y0 + m['height_cells'] * m['resolution_m'])


class MissionInterpreter(ContextNode):
    """Receive first, then publish exactly one intake terminal per accepted request."""

    def __init__(self):
        super().__init__('mission_interpreter')
        self.queue = deque()
        self.pending = {}
        self.interpreter = ModelInterpreter(load_config())
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='interpret')
        self.working = None
        config = self.interpreter.config
        self.get_logger().info(
            f'interpreter mode {config.mode}, model {config.model} ({config.spec.name}), '
            f'backend {config.backend()}, endpoint {config.endpoint}')
        self.intake_pub = self.create_publisher(
            MissionIntakeResult, self.topic('mission_intake'), self.qos('event_stream'))
        self.validator = self.create_client(ValidateMission, self.service('validate_mission'))
        self.stage3 = config.output == 'rescue_update'
        if self.stage3:
            config_dir = find_config_dir(self.get_parameter('config_dir').value or None)
            self.robot_names = stage3.with_official_ids(stage3.load_robot_aliases(config_dir))
            self.plan = stage3.Plan()
            self.competition = None
            self.stage_started = None
            self.robot_states = {}
            self.mission_state = None
            self.updating = {}
            self.plan_stale = False
            self.records = {'instructions': [], 'llm_outputs': []}
            self.export_dir = self.declare_parameter('export_dir', '').value
            self.update_client = self.create_client(SubmitRescueUpdate, stage3.SERVICE)
            self.create_subscription(CompetitionState, self.topic('competition_state'),
                                     self.on_competition, self.qos('control_state'))
            self.create_subscription(RobotStateArray, self.topic('robot_states'),
                                     self.on_robots, self.qos('robot_state'))
            self.create_subscription(MissionExecutionState, self.topic('mission_state'),
                                     self.on_mission_state, self.qos('snapshot'))
            self.create_service(Trigger, EXPORT_SERVICE, self.export)
            self.get_logger().info(
                f'Stage 3: prompt {config.stage3_prompt_version}, updates to {stage3.SERVICE}, '
                f'{len(self.robot_names)} robot aliases from {config_dir / stage3.ALIASES_FILE}')
        self.create_service(SubmitMission, self.service('submit_mission'), self.submit)
        self.create_timer(0.05, self.tick)

    def on_competition(self, msg):
        self.competition = msg
        if msg.phase == CompetitionState.PHASE_TASK2B and self.stage_started is None:
            # Stage 3 runs in the Task 2B phase; its start is time zero of the export. When the
            # state leaves the start empty, the first time the phase is seen stands in for it.
            started = msg.phase_started_at.sec + msg.phase_started_at.nanosec * 1e-9
            self.stage_started = started or self.now_s()

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_robots(self, msg):
        self.robot_states = {r.robot_id: r for r in msg.robots}

    def on_mission_state(self, msg):
        self.mission_state = msg
        plan = self.plan
        # After an e-stop or abort the coordinator takes no more updates to that mission, and a
        # new MissionPlan starts another one at revision 0: forget the remembered plan so the
        # next instruction starts afresh (or adopts the running mission).
        aborted = (msg.state == MissionExecutionState.STATE_ABORTED
                   and msg.mission_id == plan.mission_id)
        replaced = (msg.mission_id != plan.mission_id and msg.state in ACTIVE)
        if plan.mission_id and (aborted or replaced):
            what = 'aborted' if aborted else f'replaced by {msg.mission_id}'
            self.get_logger().info(f'mission {plan.mission_id} {what}; '
                                   'the next update starts from the coordinator state')
            self.plan = stage3.Plan()
            self.plan_stale = False

    def stage3_context(self) -> stage3.Context:
        """Targets (frozen list plus virtual ones), steps of the plan and robots as they stand."""
        plan, state = self.plan, self.mission_state
        if not plan.mission_id and state is not None and state.state in ACTIVE:
            # A plan started by a MissionPlan is updated from revision 0 (Ye's interface).
            plan.mission_id = state.mission_id
        steps = {}
        if state is not None and state.mission_id == plan.mission_id:
            for s in state.steps:
                known = plan.steps.get(s.step_id, {
                    'step_id': s.step_id, 'target_id': s.target_id,
                    'robot_count': max(1, len(s.robot_ids)), 'required_robot_ids': [],
                    'predecessor_step_ids': [], 'priority': 0})
                steps[s.step_id] = dict(known, status=STEP_STATUS.get(s.state, 'pending'),
                                        robots=list(s.robot_ids))
        for sid, s in plan.steps.items():
            steps.setdefault(sid, dict(s, status='pending', robots=[]))
        targets = {t['target_id']: {'type': t['target_type'], 'status': 'not in mission',
                                    'position': [t['marker_pose']['position']['x'],
                                                 t['marker_pose']['position']['y']],
                                    'robots': []}
                   for t in self.targets['targets']}
        for tid, position in plan.virtual.items():
            targets[tid] = {'type': 'virtual', 'status': 'pending', 'position': position,
                            'robots': []}
        # An open step decides the target's status; a completed one only if nothing else does.
        for s in steps.values():
            target = targets.get(s['target_id'])
            if target is not None and (s['status'] != 'completed'
                                       or target['status'] == 'not in mission'):
                target.update(status=s['status'], robots=s['robots'])
        robots = {}
        for rid, r in self.robot_states.items():
            p = r.pose.pose.position
            robots[rid] = {'status': ROBOT_STATUS.get(r.mode, 'unknown'),
                           'position': [round(p.x, 3), round(p.y, 3)] if r.localized else None}
        return stage3.Context(targets=targets, robots=robots, steps={
            sid: {k: v for k, v in s.items() if k != 'robots'} for sid, s in steps.items()})

    def updated(self, intake, result, ctx):
        """Check the reading and submit it to Ye's update service, or finish the intake."""
        record = {'instruction_id': intake.mission_id, 'model_name': intake.model_name,
                  'model_version': intake.model_version, 'prompt_version': intake.prompt_version,
                  'raw_model_output': intake.raw_model_output, 'reading': result.meaning,
                  'replied_at': self.now_s()}
        self.records['llm_outputs'].append(record)
        if not result.ok:
            record['issues'] = [vars(i).copy() for i in result.issues]
            self.finish(intake, 1, [MissionValidationIssue(code=i.code, detail=i.detail)
                                    for i in result.issues])
            return
        built = stage3.build_update(result.meaning, ctx, self.robot_names,
                                    map_bounds(self.targets),
                                    self.interpreter.config.stage3_options(),
                                    instruction=intake.original_instruction)
        record.update(update_json=built.update, checks=built.categories, notes=built.notes)
        if not built.ok:
            record['issues'] = [vars(i).copy() for i in built.issues]
            self.finish(intake, 2, [MissionValidationIssue(code=i.code, target_id=i.target_id,
                                                           detail=i.detail)
                                    for i in built.issues])
            return
        parts = stage3.split_update(built.update)
        if len(parts) > 1:
            record['notes'] = record['notes'] + ['同一条指令既从一个目标调车又改这个目标，分两次发']
        entry = {'intake': intake, 'record': record, 'parts': parts, 'index': 0,
                 'retried': False}
        record['sent'] = []
        self.send_part(entry)
        self.updating[intake.mission_id] = entry

    def send_part(self, entry):
        """Prepare the request for the entry's current part; tick_updates sends it."""
        c, intake, index = self.competition, entry['intake'], entry['index']
        mission_id = self.plan.mission_id or intake.mission_id
        update_id = intake.mission_id if index == 0 else f'{intake.mission_id}-{index + 1}'
        entry['request'] = SubmitRescueUpdate.Request(
            run_id=c.run_id, map_id=c.map_id, map_revision=c.map_revision,
            target_revision=c.target_revision, mission_id=mission_id, update_id=update_id,
            base_revision=self.plan.revision, update_json=json.dumps(entry['parts'][index]))
        entry['future'], entry['started'] = None, time.monotonic()
        entry['record'].setdefault('mission_id', mission_id)
        entry['record'].setdefault('update_id', update_id)
        entry['record'].setdefault('base_revision', self.plan.revision)
        entry['record']['sent'].append({'update_id': update_id,
                                        'base_revision': self.plan.revision})

    def tick_updates(self):
        """Send checked updates one batch at a time and finish their intakes."""
        for mid, entry in list(self.updating.items()):
            intake, record, future = entry['intake'], entry['record'], entry['future']
            sent = record['sent'][-1]
            if future is not None and future.done():
                try:
                    reply = future.result()
                except Exception as exc:
                    del self.updating[mid]
                    self.finish(intake, 2, [MissionValidationIssue(code=0, detail=str(exc))])
                    continue
                sent.update(accepted=reply.accepted, revision=reply.revision,
                            message=reply.message)
                record.update(accepted=reply.accepted, revision=reply.revision,
                              message=reply.message)
                if reply.accepted:
                    request = entry['request']
                    self.plan.accept(entry['parts'][entry['index']], request.mission_id,
                                     reply.revision)
                    self.plan_stale = False
                    entry['index'] += 1
                    if entry['index'] < len(entry['parts']):
                        self.send_part(entry)
                        continue
                    del self.updating[mid]
                    self.finish(intake, 3, [])
                elif (self.plan_stale and not entry['retried']
                      and 'stale mission revision' in reply.message):
                    # After a timeout the revision here may be behind; the refusal carries the
                    # current one, so the same batch goes once more from it.
                    entry['retried'] = True
                    self.plan.revision = reply.revision
                    self.send_part(entry)
                else:
                    del self.updating[mid]
                    # A refusal carries the current revision; the next update starts from it.
                    self.plan.revision = reply.revision
                    earlier = '（同一条指令的前一部分已被接受）' if entry['index'] else ''
                    self.finish(intake, 2, [MissionValidationIssue(
                        code=0, detail=f'协调器拒绝：{reply.message}{earlier}')])
            elif time.monotonic() - entry['started'] > UPDATE_TIMEOUT_S:
                del self.updating[mid]
                if future is not None:
                    future.cancel()
                sent['message'] = record['message'] = 'update service timeout'
                # The coordinator may have applied it: the next instruction reads the steps
                # from /edge/mission_state again and retries once on a stale revision.
                self.plan_stale = True
                self.finish(intake, 2, [MissionValidationIssue(
                    code=0, detail=f'更新服务 {UPDATE_TIMEOUT_S:.0f} 秒没有回复；协调器那边结果未知，'
                                   '下一条指令会重新读取任务状态')])
            elif future is None and self.update_client.service_is_ready():
                entry['future'] = self.update_client.call_async(entry['request'])

    def export(self, _request, response):
        """
        Write instructions.json and llm_outputs.json; times count from the Stage 3 start.

        Both are in the organisers' format (stage3.submission_records). The full records
        (intake fields, checks, every update sent and its reply) go to interpreter_records.json
        next to them; it is not a submission file.
        """
        if self.stage_started is None:
            response.message = 'Stage 3 has not started; nothing to export'
            return response
        frozen = self.targets_path.resolve()
        if self.export_dir:
            directory = Path(self.export_dir)
        elif frozen.parent.name == 'task1':
            # Run directory layout: <run>/task1/targets.json -> <run>/exports/interpreter.
            directory = frozen.parents[1] / 'exports' / 'interpreter'
        else:
            response.message = 'set the export_dir parameter (no run directory found)'
            return response
        zero = self.stage_started

        def since(stamp):
            return None if stamp is None else round(stamp - zero, 3)

        instructions = [dict(r, received_at_s=since(r.pop('received_at', None)))
                        for r in (dict(r) for r in self.records['instructions'])]
        outputs = [dict(r, replied_at_s=since(r.pop('replied_at', None)))
                   for r in (dict(r) for r in self.records['llm_outputs'])]
        official = stage3.submission_records(self.records, zero,
                                             stage3.official_robot_ids(self.robot_names))
        files = (('instructions.json', official[0]), ('llm_outputs.json', official[1]),
                 ('interpreter_records.json', {'stage_started_at': zero,
                                               'instructions': instructions,
                                               'llm_outputs': outputs}))
        try:
            directory.mkdir(parents=True, exist_ok=True)
            for name, data in files:
                (directory / name).write_text(
                    json.dumps(data, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        except OSError as error:
            response.message = str(error)
            return response
        response.success = True
        response.message = str(directory)
        return response

    def destroy_node(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
        super().destroy_node()

    def submit(self, request, response):
        response.accepted = True
        response.mission_id = 'mission-' + uuid4().hex
        response.message = 'received; interpretation and validation are asynchronous'
        if self.stage3:
            self.records['instructions'].append({
                'instruction_id': response.mission_id, 'run_id': request.run_id,
                'text': request.original_instruction, 'received_at': self.now_s()})
        intake = MissionIntakeResult(run_id=request.run_id, mission_id=response.mission_id,
                                     original_instruction=request.original_instruction,
                                     received_at=self.get_clock().now().to_msg(),
                                     model_name='rule-baseline', model_version='3cd021e',
                                     prompt_version='policy-v1')
        self.queue.append(intake)
        return response

    def finish(self, intake, outcome, issues):
        intake.header.stamp = self.get_clock().now().to_msg()
        intake.outcome = outcome
        intake.issues = issues
        self.intake_pub.publish(intake)

    def record(self, intake, result):
        """Fill the intake's model fields from the path actually taken."""
        trace, config = self.interpreter.trace, self.interpreter.config
        if trace.path == 'model':
            # The model text is recorded verbatim; steps are derived from it by code.
            intake.model_name = config.spec.name
            intake.model_version = 'llama.cpp-a7a98e0'
            intake.prompt_version = (config.stage3_prompt_version if self.stage3
                                     else config.prompt_version)
            intake.raw_model_output = trace.raw
            self.get_logger().info(
                f'{intake.mission_id}: model path, {trace.elapsed_s:.2f}s, '
                f'{trace.completion_tokens} tokens, ok={result.ok}')
        else:
            # Rule output is recorded verbatim as serialized structured output,
            # including policy notes; no model was called.
            intake.raw_model_output = json.dumps({
                'steps': result.steps, 'notes': result.notes,
                'issues': [{'code': i.code, 'detail': i.detail} for i in result.issues]},
                ensure_ascii=False)

    def interpreted(self, intake, future):
        """Publish a failed intake, or queue the candidate plan for validation."""
        try:
            if self.stage3:
                result, ctx = future.result()
                self.record(intake, result)
                self.updated(intake, result, ctx)
                return
            result = future.result()
            self.record(intake, result)
            if not result.ok:
                self.finish(intake, 1, [MissionValidationIssue(code=i.code, detail=i.detail)
                                        for i in result.issues])
                return
            fields = dict(self.run_context, run_id=intake.run_id,
                          mission_id=intake.mission_id,
                          original_instruction=intake.original_instruction,
                          model_name=intake.model_name, model_version=intake.model_version,
                          prompt_version=intake.prompt_version, valid=False)
            plan = MissionPlan(**fields)
            plan.header.stamp = intake.received_at
            plan.header.frame_id = 'map'
            for step in result.steps:
                fields = dict(step)
                if fields.pop('action') != 'rescue':
                    raise ValueError('unsupported rule action')
                plan.steps.append(MissionStep(action_type=MissionStep.ACTION_RESCUE, **fields))
            intake.candidate_plan = plan
            self.pending[intake.mission_id] = [intake, None, time.monotonic()]
        except Exception as exc:
            self.finish(intake, 1, [MissionValidationIssue(code=12, detail=str(exc))])

    def start(self, intake, registry):
        """Hand one instruction to the worker thread."""
        if not self.stage3:
            self.working = (intake, self.worker.submit(
                self.interpreter.interpret, intake.original_instruction, registry))
        elif self.competition is None:
            self.finish(intake, 1, [MissionValidationIssue(
                code=110, detail='no /competition/state yet')])
        else:
            ctx = self.stage3_context()
            self.working = (intake, self.worker.submit(
                lambda text: (self.interpreter.interpret_update(text, ctx), ctx),
                intake.original_instruction))

    def tick(self):
        if self.stage3:
            self.tick_updates()
        if self.working is not None and self.working[1].done():
            self.interpreted(*self.working)
            self.working = None
        # Stage 3: the next instruction waits until the previous update has its reply, so it
        # is read against the revision and steps that update produced.
        if self.working is None and self.queue and not (self.stage3 and self.updating):
            intake = self.queue.popleft()
            if not self.context_ready():
                self.finish(intake, 1, [MissionValidationIssue(
                    code=110, detail='Task 1 targets are not frozen yet')])
            else:
                try:
                    registry = registry_from_target_list(self.targets)
                except Exception as exc:
                    self.finish(intake, 1, [MissionValidationIssue(code=12, detail=str(exc))])
                else:
                    self.start(intake, registry)
        for mid, (intake, future, started) in list(self.pending.items()):
            if future is not None and future.done():
                del self.pending[mid]
                try:
                    reply = future.result()
                    self.finish(intake, 3 if reply.accepted else 2, reply.issues)
                except Exception as exc:
                    self.finish(intake, 2, [MissionValidationIssue(code=0, detail=str(exc))])
            elif time.monotonic() - started > self.contract['timeouts_s']['validate_mission']:
                del self.pending[mid]
                if future is not None:
                    future.cancel()
                self.finish(intake, 2, [MissionValidationIssue(
                    code=0, detail='validation service timeout; remote outcome unknown')])
            elif future is None and self.validator.service_is_ready():
                self.pending[mid][1] = self.validator.call_async(
                    ValidateMission.Request(candidate=intake.candidate_plan))


def main(args=None):
    rclpy.init(args=args)
    node = MissionInterpreter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
