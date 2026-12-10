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

"""Run both rescue stages on an existing generated Gazebo practice arena."""

import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from edgeai_common.config import DEVELOPMENT_ID_MAPPING_ENV, load_runtime_contract
from edgeai_common.qos import qos_from_contract
from edgeai_rescue_coordinator.ros_support import to_dict
from edgeai_robot_interfaces.msg import (
    CompetitionState, MissionExecutionState, MissionIntakeResult, RescueEvent,
    RobotState, TargetArray,
)
from edgeai_robot_interfaces.srv import FinalizeTask1, SetCompetitionPhase, SubmitMission
from edgeai_system_manager.audit import audit
from edgeai_system_manager.storage import atomic_json, new_run_id
from edgeai_system_manager.submission import assemble
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger


ROOT = Path(__file__).resolve().parents[3]


class Rehearsal:
    """Use the existing operator services and collect results without directing robots."""

    def __init__(self, options):
        self.options = options
        self.robots = [f'robot_{i+1}' for i in range(options.robots)]
        self.run_id = new_run_id()
        self.directory = options.output.resolve() / self.run_id
        self.directory.parent.mkdir(parents=True, exist_ok=True)
        self.processes = []
        self.samples = {}
        self.events = []
        self.intakes = {}
        self.missing_targets = []
        self.failed_task2a_targets = []
        # The arena's marker ID table replaces the development one for every process.
        table = options.arena / 'id_mapping.yaml'
        if table.is_file():
            os.environ[DEVELOPMENT_ID_MAPPING_ENV] = str(table)
        else:
            os.environ.pop(DEVELOPMENT_ID_MAPPING_ENV, None)
        self.contract = load_runtime_contract()
        os.environ['GZ_PARTITION'] = 'edgeai-' + self.run_id
        os.environ['ROS_DOMAIN_ID'] = str(options.domain)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        # Task 2B here checks a validated MissionPlan; task1.launch.py starts the interpreter
        # for Stage 3 rescue updates unless the environment names another output.
        os.environ.setdefault('EDGEAI_OUTPUT', 'mission_plan')
        os.environ.setdefault('ROS_LOG_DIR', str(self.directory.parent / 'ros'))
        os.environ.setdefault('CYCLONEDDS_URI', '<CycloneDDS><Domain><Discovery>'
                              '<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>'
                              '</Discovery></Domain></CycloneDDS>')
        rclpy.init()
        self.node = rclpy.create_node('frozen_rescue_rehearsal')
        for cls, topic, key, qos in (
            (CompetitionState, '/competition/state', 'phase', 'control_state'),
            (TargetArray, '/edge/targets', 'targets', 'snapshot'),
            (String, '/edge/map_metadata', 'map', 'snapshot'),
            (String, '/edge/rescue/status', 'rescue', 'snapshot'),
            (MissionExecutionState, '/edge/mission_state', 'mission', 'snapshot'),
            *((RobotState, f'/{r}/state', r, 'robot_state') for r in self.robots),
        ):
            self.node.create_subscription(
                cls, topic, lambda msg, key=key: self.samples.update({key: msg}),
                qos_from_contract(self.contract, qos))
        stream = qos_from_contract(self.contract, 'event_stream')
        self.node.create_subscription(
            RescueEvent, '/edge/rescue_events', self.events.append, stream)
        self.node.create_subscription(
            MissionIntakeResult, '/edge/mission_intake',
            lambda msg: self.intakes.update({msg.mission_id: msg}), stream)
        self.phase_client = self.node.create_client(SetCompetitionPhase, '/competition/set_phase')
        self.finalize = self.node.create_client(FinalizeTask1, '/edge/finalize_task1')
        self.recover = self.node.create_client(Trigger, '/edge/apply_recovery_targets')
        self.recover_map = self.node.create_client(Trigger, '/edge/apply_recovery_map')
        self.export_rescue = self.node.create_client(Trigger, '/edge/export_rescue_results')
        self.submit = self.node.create_client(SubmitMission, '/edge/submit_mission')

    def say(self, activity, **fields):
        print(json.dumps({'run_id': self.run_id, 'activity': activity, **fields}), flush=True)

    def start(self, name, args):
        path = self.directory.parent / f'{self.run_id}.{name}.log'
        with path.open('w') as log:
            process = subprocess.Popen(['ros2', *args], stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True, cwd=ROOT)
        self.processes.append((process, path))

    def wait(self, predicate, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            for process, path in self.processes:
                if process.poll() is not None:
                    raise RuntimeError(f'process exited with {process.returncode}: {path}')
            state = self.samples.get('phase')
            if state and state.phase == CompetitionState.PHASE_ESTOP:
                raise RuntimeError(f'system entered ESTOP: {state.reason}')
            if predicate():
                return
        raise TimeoutError(label)

    def call(self, client, request, timeout=45):
        self.wait(client.service_is_ready, 15, f'{client.srv_name} unavailable')
        result = client.call_async(request)
        self.wait(result.done, timeout, f'{client.srv_name} timed out')
        return result.result()

    def phase(self, phase_id):
        request = SetCompetitionPhase.Request(
            run_id=self.run_id, requester_type=SetCompetitionPhase.Request.REQUESTER_OPERATOR,
            requested_phase=phase_id, requester_node=self.node.get_fully_qualified_name(),
            reason='practice rehearsal')
        until = time.monotonic() + 45
        while True:
            result = self.call(self.phase_client, request, 45 + 35 * len(self.robots))
            if result.accepted:
                return
            if result.message != 'another control operation is active' or time.monotonic() > until:
                raise RuntimeError(f'phase {phase_id}: {result.message}')
            time.sleep(0.25)

    def ready(self, r):
        msg = self.samples.get(r)
        return bool(msg and msg.localized and msg.navigation_available)

    def prepare(self):
        options = self.options
        args = ['launch', 'edgeai_system_manager', 'task1.launch.py', 'scenario:=midterm',
                'rescue:=frozen', 'record_bag:=false', 'headless:=true', 'rviz:=false',
                f'runs_root:={self.directory.parent}', f'run_id:={self.run_id}',
                f'world:={options.arena / "arena.sdf"}']
        parked = self.robots[2:]
        if parked:
            args.append('parked_robots:=' + ','.join(parked))
        explorers = self.robots[:options.explorers]
        if options.explorers > 1:
            args.append(f'explorers:={options.explorers}')
        self.start('system', args)
        self.wait(lambda: 'phase' in self.samples and all(self.ready(r) for r in explorers),
                  150, 'SLAM and navigation did not become ready')
        self.phase(CompetitionState.PHASE_TASK1)
        self.say('Task 1 started')
        self.wait(lambda: self.samples['phase'].phase == CompetitionState.PHASE_HANDOVER,
                  options.task1_timeout, 'exploration did not reach handover')
        self.wait(lambda: 'map' in self.samples and json.loads(self.samples['map'].data)['frozen']
                  and 'targets' in self.samples and self.samples['targets'].task1_frozen,
                  35, 'map and target snapshot did not freeze')
        self.phase(CompetitionState.PHASE_HANDOVER)
        targets = self.samples['targets']
        response = self.call(self.finalize, FinalizeTask1.Request(
            run_id=self.run_id, map_id=targets.map_id, expected_map_revision=targets.map_revision,
            expected_target_revision=targets.revision))
        if not response.success:
            raise RuntimeError(f'finalize_task1: {response.message}')
        target_ids = {t.target_id for t in targets.targets if t.eligible_for_basic_rescue}
        self.say('Task 1 finalized', target_ids=sorted(target_ids))
        # Ground truth is used only as an acceptance reference for perception.
        truth = json.loads((options.arena / 'ground_truth.json').read_text())
        expected = {m['target_id'] for m in truth['markers'] if m['target_id']}
        self.missing_targets = sorted(expected - target_ids)
        if not target_ids or target_ids - expected:
            raise RuntimeError(f'no valid frozen targets or unexpected IDs: {sorted(target_ids)}')
        if self.options.recover_map_from_truth:
            self.recover_map_from_truth()
        if self.options.recover_from_truth:
            target_ids = self.recover_from_truth(truth)
        elif self.missing_targets:
            self.say('Task 1 missed targets; continuing with the frozen list',
                     missing=self.missing_targets)
        return target_ids

    def recover_map_from_truth(self):
        """Stand in for the organizers: supply the arena's true map (rulebook 9)."""
        recovery = self.directory / 'recovery'
        incoming = recovery / 'incoming_map'
        incoming.mkdir(parents=True, exist_ok=True)
        for name in ('truth_map.yaml', 'truth_map.pgm'):
            shutil.copyfile(self.options.arena / name, incoming / name)
        (recovery / 'incoming_map.json').write_text(json.dumps(
            {'approved_by': 'rehearsal (ground truth)', 'reason': 'recovery rehearsal',
             'yaml': 'truth_map.yaml'}))
        response = self.call(self.recover_map, Trigger.Request())
        if not response.success:
            raise RuntimeError(f'apply_recovery_map: {response.message}')
        recovered = json.loads((recovery / 'targets.json').read_text())
        self.wait(lambda: self.samples['phase'].map_revision == recovered['map']['revision']
                  and self.samples['phase'].target_revision == recovered['revision'],
                  10, 'competition state did not take the recovered map revision')
        self.say('map recovered', message=response.message,
                 map_revision=recovered['map']['revision'])

    def recover_from_truth(self, truth):
        """Stand in for the organizers: supply every target at its true pose (rulebook 9)."""
        recovery = self.directory / 'recovery'
        recovery.mkdir(exist_ok=True)
        rows = [f'{m["target_id"]},{m["marker_id"]},{m["type"]},{m["x"]},{m["y"]},{m["z"]},'
                f'{m["yaw"]}' for m in truth['markers'] if m['target_id']]
        (recovery / 'incoming.csv').write_text(
            'target_id,marker_id,type,x_m,y_m,z_m,yaw_rad\n' + '\n'.join(rows) + '\n')
        (recovery / 'incoming.json').write_text(json.dumps(
            {'approved_by': 'rehearsal (ground truth)', 'reason': 'recovery rehearsal'}))
        response = self.call(self.recover, Trigger.Request())
        if not response.success:
            raise RuntimeError(f'apply_recovery_targets: {response.message}')
        recovered = json.loads((recovery / 'targets.json').read_text())
        self.wait(lambda: self.samples['phase'].target_revision == recovered['revision'],
                  10, 'competition state did not take the recovered target revision')
        self.say('targets recovered', message=response.message,
                 target_revision=recovered['revision'])
        return {t['target_id'] for t in recovered['targets'] if t['eligible_for_basic_rescue']}

    def run(self):
        # The allocator, mission interpreter and validator run in the system launch
        # (rescue:=frozen) and load the target list finalize_task1 has just written.
        targets = self.prepare()
        self.phase(CompetitionState.PHASE_TASK2A)
        self.say('Task 2A started')
        self.wait(lambda: self.samples['phase'].phase == CompetitionState.PHASE_FROZEN,
                  self.options.rescue_timeout, 'Task 2A did not freeze')
        completed = self.completed(RescueEvent.STAGE_TASK2A)
        self.failed_task2a_targets = sorted(targets - completed)
        self.say('Task 2A froze', target_ids=sorted(completed),
                 failed_or_incomplete=self.failed_task2a_targets)
        # The Stage 1 and 2 submission packages, as competition_operator.py export makes
        # them. (Stage 3 also needs the interpreter's records, which only its Stage 3 mode
        # writes.)
        for stage in (1, 2):
            self.export_submission(stage)
        self.phase(CompetitionState.PHASE_TASK2B)
        self.wait(lambda: self.samples['phase'].phase == CompetitionState.PHASE_TASK2B
                  and all(self.ready(r) for r in self.robots),
                  60, 'robots not ready for Task 2B')
        self.wait(lambda: self.rescue_status().get('status') == 'WAITING_FOR_MISSION',
                  30, 'allocator not ready for Task 2B')
        response = self.call(self.submit, SubmitMission.Request(
            run_id=self.run_id, original_instruction=self.options.instruction))
        if not response.accepted:
            raise RuntimeError(f'mission intake rejected: {response.message}')
        mid = response.mission_id
        self.wait(lambda: mid in self.intakes, self.options.intake_timeout,
                  'missing mission intake result')
        intake = self.intakes[mid]
        if intake.outcome != MissionIntakeResult.OUTCOME_ACCEPTED:
            raise RuntimeError(f'mission rejected: {to_dict(intake)}')
        steps = {s.step_id: s for s in intake.candidate_plan.steps}
        planned = {s.target_id for s in steps.values()}
        self.say('Task 2B started', mission_id=mid, model=intake.model_name,
                 plan={i: {'target_id': s.target_id, 'priority': s.priority,
                           'after': list(s.predecessor_step_ids)} for i, s in steps.items()})

        def terminal():
            s = self.samples.get('mission')
            return (s and s.mission_id == mid
                    and s.state in (s.STATE_COMPLETED, s.STATE_FAILED, s.STATE_ABORTED))

        self.wait(terminal, self.options.rescue_timeout, 'Task 2B did not reach a terminal state')
        if (self.samples['mission'].state != MissionExecutionState.STATE_COMPLETED
                or self.completed(RescueEvent.STAGE_TASK2B) != planned):
            raise RuntimeError(f'Task 2B did not complete: {to_dict(self.samples["mission"])}')
        order = self.order_violations(mid, steps)
        if order:
            raise RuntimeError(f'Task 2B steps started before their predecessors: {order}')
        self.wait(lambda: all(self.ready(r) and not self.samples[r].active_task_id
                              for r in self.robots), 20, 'robots did not release rescue actions')
        self.phase(CompetitionState.PHASE_FINISHED)
        result = {'audit': audit(self.directory, ROOT / 'schemas', require_finished=True),
                  'mission_id': mid, 'targets': sorted(targets),
                  'instruction': self.options.instruction, 'model': intake.model_name,
                  'planned_targets': sorted(planned)}
        if self.failed_task2a_targets:
            result['error'] = 'Task 2A did not complete all frozen targets; Task 2B completed'
        return result

    def export_submission(self, stage):
        rescue = None
        if stage > 1:
            deadline = time.monotonic() + 20.0
            while True:     # the coordinator waits for the robots to stand still
                response = self.call(self.export_rescue, Trigger.Request())
                if response.success or time.monotonic() > deadline:
                    break
                time.sleep(1.0)
            if not response.success:
                raise RuntimeError(f'export_rescue_results: {response.message}')
            rescue = response.message
        manifest = assemble(self.directory, stage, rescue)
        self.say('submission exported', stage=stage,
                 files=[f['name'] for f in manifest['files']], archive=manifest['archive'])

    def completed(self, stage):
        return {e.target_id for e in self.events
                if e.scoring_stage == stage and e.event_type == RescueEvent.EVENT_COMPLETED}

    def order_violations(self, mission_id, steps):
        """Return the steps assigned before every predecessor completed (event stamps)."""
        def stamp(event):
            return event.header.stamp.sec + event.header.stamp.nanosec * 1e-9
        events = [e for e in self.events if e.mission_id == mission_id
                  and e.scoring_stage == RescueEvent.STAGE_TASK2B]
        completed = {e.step_id: stamp(e) for e in events
                     if e.event_type == RescueEvent.EVENT_COMPLETED}
        violations = []
        for step_id, step in steps.items():
            started = [stamp(e) for e in events if e.step_id == step_id and e.event_type in (
                RescueEvent.EVENT_ASSIGNED, RescueEvent.EVENT_NAVIGATION_STARTED)]
            for before in step.predecessor_step_ids:
                if not started or before not in completed or min(started) < completed[before]:
                    violations.append(f'{step_id} after {before}')
        return violations

    def rescue_status(self):
        msg = self.samples.get('rescue')
        return json.loads(msg.data) if msg else {}

    def report(self, result):
        data = {'run_id': self.run_id, 'robots': self.robots, 'result': result,
                'missing_task1_targets': self.missing_targets,
                'failed_or_incomplete_task2a_targets': self.failed_task2a_targets,
                'last_rescue_status': self.rescue_status(),
                'events': [to_dict(e) for e in self.events]}
        path = self.directory.parent / f'{self.run_id}.frozen-rehearsal.json'
        atomic_json(path, data)
        self.say('report', file=str(path), success='error' not in result)

    def close(self):
        # These process groups belong only to this rehearsal.
        for sig in (signal.SIGINT, signal.SIGTERM):
            for process, _ in reversed(self.processes):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass
            for process, _ in reversed(self.processes):
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    pass
        for process, _ in self.processes:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
        self.node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arena', type=lambda p: Path(p).resolve(), required=True)
    parser.add_argument('--robots', type=int, choices=(2, 3, 4), default=2)
    parser.add_argument('--explorers', type=int, choices=(1, 2), default=1,
                        help='2: robot_2 explores in Task 1 too (task1.launch.py explorers:=2)')
    parser.add_argument('--output', type=Path, default=Path('runs/frozen-rehearsal'))
    parser.add_argument('--domain', type=int, default=77)
    parser.add_argument('--task1-timeout', type=float, default=780)
    parser.add_argument('--rescue-timeout', type=float, default=600)
    parser.add_argument('--instruction', default='Rescue all targets.',
                        help='Task 2B instruction, submitted unchanged to /edge/submit_mission')
    parser.add_argument('--recover-from-truth', action='store_true',
                        help='after the Task 1 freeze, apply the arena ground truth as an '
                             'organizer target recovery (tests the recovery path)')
    parser.add_argument('--recover-map-from-truth', action='store_true',
                        help="after the Task 1 freeze, serve the arena's truth map as an "
                             'organizer reference map (tests the map recovery path)')
    parser.add_argument('--intake-timeout', type=float, default=90,
                        help='seconds to wait for the intake result (a model call on a CPU '
                             'takes up to the interpreter timeout of 60 s)')
    harness = Rehearsal(parser.parse_args())
    try:
        try:
            result = harness.run()
        except (Exception, KeyboardInterrupt) as error:
            result = {'error': str(error) or type(error).__name__}
            harness.say('failed', **result)
        harness.report(result)
        return int('error' in result)
    finally:
        harness.close()


if __name__ == '__main__':
    raise SystemExit(main())
