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
Asynchronous submit -> interpreter (rule first, then model) -> validator -> terminal intake.

Interpretation runs on one worker thread so a model call of a few seconds
never blocks the timer, the submit service or pending validations. Requests
are interpreted one at a time, in arrival order.
"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import time
from uuid import uuid4

from edgeai_rescue_coordinator.ros_support import ContextNode
from edgeai_robot_interfaces.msg import MissionIntakeResult, MissionPlan, MissionStep
from edgeai_robot_interfaces.msg import MissionValidationIssue
from edgeai_robot_interfaces.srv import SubmitMission, ValidateMission
import rclpy

from .interpreter import registry_from_target_list
from .model import load_config, ModelInterpreter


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
        self.create_service(SubmitMission, self.service('submit_mission'), self.submit)
        self.create_timer(0.05, self.tick)

    def destroy_node(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
        super().destroy_node()

    def submit(self, request, response):
        response.accepted = True
        response.mission_id = 'mission-' + uuid4().hex
        response.message = 'received; interpretation and validation are asynchronous'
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
            intake.prompt_version = config.prompt_version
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

    def tick(self):
        if self.working is not None and self.working[1].done():
            self.interpreted(*self.working)
            self.working = None
        if self.working is None and self.queue:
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
                    future = self.worker.submit(self.interpreter.interpret,
                                                intake.original_instruction, registry)
                    self.working = (intake, future)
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
