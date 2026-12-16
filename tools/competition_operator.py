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

"""Send one explicit operator command to an already launched competition run."""

import argparse
import json
import os
import re
import shutil
import sys
import time
from pathlib import Path

import yaml


def matching_freeze(run_id, state, mapping, targets):
    """Match the two frozen artifacts to the manager's current revision."""
    return (
        state.phase == 2 and not state.estop_active
        and state.run_id == targets.run_id == mapping['run_id'] == run_id
        and state.map_id == targets.map_id == mapping['map_id']
        and state.map_revision == targets.map_revision == mapping['revision']
        and state.target_revision == targets.revision
        and mapping['frozen'] and targets.task1_frozen)


def _official_dest(options):
    if options.official_dir is not None:
        return options.official_dir
    if options.team:
        if options.stage is None:
            return options.submissions_root / options.team
        return options.submissions_root / options.team / f'stage_{options.stage}'
    return None


def main():
    """Read or control one explicitly identified contest run."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('status', 'start', 'handover', 'finalize',
                                            'task2a', 'freeze', 'task2b', 'finish', 'estop',
                                            'reset-begin', 'reset-complete', 'reset-abort',
                                            'recover-targets', 'recover-map', 'export',
                                            'check-submission-dir'))
    parser.add_argument('--run-id', help='competition run ID (required except check-submission-dir)')
    parser.add_argument('--runs-root', type=Path, default=Path('runs'))
    parser.add_argument('--reason', default='operator command')
    parser.add_argument('--approved-by',
                        help='reset-*, recover-targets and recover-map: the organizer '
                        'who approved it')
    parser.add_argument('--robots', default='',
                        help='reset-*: robot_1,robot_2 (default: every robot of the run)')
    parser.add_argument('--table', type=Path,
                        help="recover-targets: the organizers' target table (CSV), unchanged")
    parser.add_argument('--map', type=Path,
                        help="recover-map: the organizers' reference map YAML (its image "
                        'next to it), unchanged')
    parser.add_argument('--stage', type=int, choices=(1, 2, 3),
                        help='export: the stage whose submission package to collect')
    parser.add_argument('--no-call', action='store_true',
                        help='export: use the files already exported, without the services')
    parser.add_argument('--replace', action='store_true',
                        help='export: rebuild an existing submission/stage<N>')
    parser.add_argument('--team',
                        help='export / check-submission-dir: official Team1..Team4 label')
    parser.add_argument('--submissions-root', type=Path,
                        default=Path('/root/competition_submissions'),
                        help='root folder for --team submissions (default: /root/competition_submissions)')
    parser.add_argument('--official-dir', type=Path,
                        help='explicit official stage output directory (overrides --submissions-root/--team)')
    options = parser.parse_args()
    if options.command == 'export' and options.stage is None:
        parser.error('export needs --stage 1|2|3')
    if options.command == 'check-submission-dir' and not (options.team or options.official_dir):
        parser.error('check-submission-dir needs --team <TeamN> or --official-dir <dir>')
    if options.command != 'check-submission-dir':
        if not options.run_id:
            parser.error(f'{options.command} needs --run-id')
        if not re.fullmatch(r'run-\d{8}T\d{6}Z-[a-f0-9]{8}', options.run_id):
            parser.error('invalid --run-id')
    if options.command.startswith('reset-') or options.command.startswith('recover-'):
        if not options.approved_by:
            parser.error(f'{options.command} needs --approved-by')
    if options.command == 'recover-targets' and not (options.table and options.table.is_file()):
        parser.error('recover-targets needs --table <csv file>')
    if options.command == 'recover-map' and not (options.map and options.map.is_file()):
        parser.error('recover-map needs --map <map YAML file>')

    official_dest = _official_dest(options)
    if options.command == 'check-submission-dir':
        from edgeai_system_manager.submission import check_submission_dir
        try:
            targets = ([official_dest] if options.stage is not None or options.official_dir
                       else [official_dest / f'stage_{s}' for s in (1, 2, 3)])
            checks = [check_submission_dir(path) for path in targets]
            result = {'checks': checks}
        except OSError as error:
            print(f'check-submission-dir: {error}', file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False))
        return 0

    if options.command == 'export' and (options.no_call or options.stage == 1):
        # Stage 1 is written at the freeze; --no-call collects what was exported before.
        from edgeai_system_manager.submission import assemble, export_official
        run_dir = options.runs_root / options.run_id
        try:
            if official_dest is not None:
                result = export_official(
                    run_dir, options.stage, official_dest,
                    config_dir=Path.cwd() / 'config', allow_incomplete=True, replace=True)
                try:
                    local_pkg = assemble(run_dir, options.stage, replace=options.replace)
                except ValueError:
                    local_pkg = None
                if local_pkg is not None:
                    result['local_archive'] = local_pkg['archive']
            else:
                result = assemble(run_dir, options.stage, replace=options.replace)
        except (OSError, ValueError) as error:
            print(f'export: {error}', file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False))
        return 0

    from edgeai_common.config import load_runtime_contract
    from edgeai_common.qos import qos_from_contract
    from edgeai_robot_interfaces.msg import CompetitionState, TargetArray
    from edgeai_robot_interfaces.srv import FinalizeTask1, RequestReset, SetCompetitionPhase
    from edgeai_system_manager.audit import audit
    import rclpy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    phases = {'start': 1, 'handover': 2, 'task2a': 3, 'freeze': 4,
              'task2b': 5, 'finish': 6, 'estop': 7}
    received = {}
    contract = load_runtime_contract()
    os.environ.setdefault('CYCLONEDDS_URI', '<CycloneDDS><Domain><Discovery>'
                          '<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>'
                          '</Discovery></Domain></CycloneDDS>')
    rclpy.init()
    try:
        node = rclpy.create_node('competition_operator')
    except RuntimeError as error:
        print(f'could not start ROS operator: {error}', file=sys.stderr)
        rclpy.try_shutdown()
        return 1

    def receive(key, message):
        value = json.loads(message.data) if key == 'map' else message
        run_id = value['run_id'] if key == 'map' else value.run_id
        if run_id == options.run_id:
            received[key] = value

    def wait(predicate, seconds, description):
        deadline = time.monotonic() + seconds
        while not predicate():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(description)
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))

    def call(service_type, topic, request):
        client = node.create_client(service_type, topic)
        if not client.wait_for_service(timeout_sec=5):
            raise TimeoutError('service unavailable: ' + topic)
        future = client.call_async(request)
        wait(future.done, 190, 'service response timed out: ' + topic)
        return future.result()

    try:
        # Send ESTOP without waiting for status. The server still checks the run ID.
        if options.command in ('status', 'finalize'):
            node.create_subscription(
                CompetitionState, '/competition/state', lambda msg: receive('state', msg),
                qos_from_contract(contract, 'control_state'))
            wait(lambda: 'state' in received, 5, 'no competition state for requested run')
        if options.command == 'status':
            state = received['state']
            result = {'run_id': state.run_id, 'phase': state.phase,
                      'phase_sequence': state.phase_sequence, 'map_id': state.map_id,
                      'map_revision': state.map_revision, 'target_revision': state.target_revision,
                      'estop': state.estop_active, 'reason': state.reason}
        elif options.command == 'finalize':
            snapshot = qos_from_contract(contract, 'snapshot')
            node.create_subscription(
                TargetArray, '/edge/targets', lambda msg: receive('targets', msg), snapshot)
            node.create_subscription(
                String, '/edge/map_metadata', lambda msg: receive('map', msg), snapshot)
            wait(lambda: 'map' in received and 'targets' in received and matching_freeze(
                options.run_id, received['state'], received['map'], received['targets']),
                45, 'matching frozen snapshots unavailable')
            targets = received['targets']
            request = FinalizeTask1.Request(
                run_id=options.run_id, map_id=targets.map_id,
                expected_map_revision=targets.map_revision,
                expected_target_revision=targets.revision)
            response = call(FinalizeTask1, '/edge/finalize_task1', request)
            if not response.success:
                raise RuntimeError(response.message)
            result = {'manifest': response.manifest_uri, 'map': response.map_yaml_uri,
                      'targets': response.target_list_uri}
        elif options.command.startswith('reset-'):
            # Stop the robots (ESTOP), let the organizers put them back, then relocalize
            # them (known start pose or pose hint) and continue from FROZEN.
            action = {'reset-begin': RequestReset.Request.ACTION_BEGIN,
                      'reset-complete': RequestReset.Request.ACTION_COMPLETE,
                      'reset-abort': RequestReset.Request.ACTION_ABORT}[options.command]
            request = RequestReset.Request(
                run_id=options.run_id, action=action,
                robot_ids=[r for r in options.robots.split(',') if r],
                approved_by=options.approved_by, reason=options.reason)
            response = call(RequestReset, '/competition/request_reset', request)
            if not response.accepted:
                raise RuntimeError(response.message)
            result = {'reset_id': response.reset_id, 'reset_count': response.reset_count,
                      'message': response.message}
        elif options.command == 'export':
            # Stage 2: the rescue coordinator's export (in FROZEN after Task 2A); Stage 3
            # also the interpreter's records (after FINISHED). Then collect the package.
            from edgeai_system_manager.submission import assemble, export_official
            response = call(Trigger, '/edge/export_rescue_results', Trigger.Request())
            if not response.success:
                raise RuntimeError('export_rescue_results: ' + response.message)
            rescue, interpreter = response.message, None
            if options.stage == 3:
                response = call(Trigger, '/edge/export_interpreter_records', Trigger.Request())
                if not response.success:
                    raise RuntimeError('export_interpreter_records: ' + response.message)
                interpreter = response.message
            if Path(rescue).name != f'stage{options.stage}':
                raise RuntimeError(f'the rescue coordinator exported {rescue}, not stage '
                                   f'{options.stage}: export Stage 2 in FROZEN after Task 2A '
                                   'and Stage 3 after FINISHED')
            run_dir = options.runs_root / options.run_id
            if official_dest is not None:
                result = export_official(
                    run_dir, options.stage, official_dest, rescue, interpreter,
                    config_dir=Path.cwd() / 'config', allow_incomplete=True, replace=True)
                try:
                    local_pkg = assemble(run_dir, options.stage, rescue, interpreter,
                                         replace=options.replace)
                except ValueError:
                    local_pkg = None
                if local_pkg is not None:
                    result['local_archive'] = local_pkg['archive']
            else:
                result = assemble(run_dir, options.stage, rescue, interpreter,
                                  replace=options.replace)
        elif options.command == 'recover-targets':
            # The table goes in unchanged; system_manager applies it as a new revision.
            recovery = options.runs_root / options.run_id / 'recovery'
            recovery.mkdir(exist_ok=True)
            shutil.copyfile(options.table, recovery / 'incoming.csv')
            (recovery / 'incoming.json').write_text(json.dumps({
                'approved_by': options.approved_by, 'reason': options.reason,
                'source': options.table.name}))
            response = call(Trigger, '/edge/apply_recovery_targets', Trigger.Request())
            if not response.success:
                raise RuntimeError(response.message)
            result = {'message': response.message,
                      'targets': str(recovery / 'targets.json')}
        elif options.command == 'recover-map':
            # YAML and image go in unchanged; system_manager serves them as a new map revision.
            recovery = options.runs_root / options.run_id / 'recovery'
            incoming = recovery / 'incoming_map'
            if incoming.exists():
                shutil.rmtree(incoming)
            incoming.mkdir(parents=True)
            image = yaml.safe_load(options.map.read_text())['image']
            if Path(image).name != image:
                raise RuntimeError(f'map image {image!r} must sit next to the YAML')
            shutil.copyfile(options.map, incoming / options.map.name)
            shutil.copyfile(options.map.parent / image, incoming / image)
            (recovery / 'incoming_map.json').write_text(json.dumps({
                'approved_by': options.approved_by, 'reason': options.reason,
                'yaml': options.map.name, 'source': str(options.map)}))
            response = call(Trigger, '/edge/apply_recovery_map', Trigger.Request())
            if not response.success:
                raise RuntimeError(response.message)
            result = {'message': response.message,
                      'targets': str(recovery / 'targets.json')}
        else:
            request = SetCompetitionPhase.Request(
                run_id=options.run_id, requested_phase=phases[options.command],
                requester_type=SetCompetitionPhase.Request.REQUESTER_OPERATOR,
                requester_node='/competition_operator', reason=options.reason)
            response = call(SetCompetitionPhase, '/competition/set_phase', request)
            if not response.accepted:
                raise RuntimeError(response.message)
            result = {'phase': response.current_phase, 'phase_sequence': response.phase_sequence,
                      'message': response.message}
            if options.command == 'finish':
                result['audit'] = audit(options.runs_root / options.run_id,
                                        Path.cwd() / 'schemas', require_finished=True)
        print(json.dumps(result, ensure_ascii=False))
        return 0
    except (OSError, RuntimeError, ValueError, KeyboardInterrupt) as error:
        print(f'{options.command}: {error}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
