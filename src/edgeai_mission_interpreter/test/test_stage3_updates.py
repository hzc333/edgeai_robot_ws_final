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

"""Stage 3 (card 10c): the node sends one update at a time and reads the next after the reply."""

from collections import deque
import json
from types import SimpleNamespace

from edgeai_mission_interpreter import ros_node as R
from edgeai_mission_interpreter import stage3 as S
from edgeai_robot_interfaces.msg import MissionExecutionState, MissionIntakeResult


class Reply:
    """A /edge/submit_rescue_update future that the test completes."""

    def __init__(self):
        self.reply = None
        self.cancelled = False

    def done(self):
        return self.reply is not None

    def result(self):
        return self.reply

    def cancel(self):
        self.cancelled = True

    def answer(self, accepted, revision, message=''):
        self.reply = SimpleNamespace(accepted=accepted, revision=revision, message=message)


class Service:
    """The update service client: every call is kept with its request."""

    def __init__(self):
        self.calls = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls.append((request, Reply()))
        return self.calls[-1][1]


def add(step_id, target_id, release=()):
    return {S.OPERATION: S.ADD, S.STEP_ID: step_id, S.TARGET_ID: target_id,
            S.ROBOT_COUNT: 1, S.RELEASE: list(release)}


def update(*steps):
    return {S.VIRTUAL_TARGETS: [], S.STEPS: list(steps)}


def node():
    """Return a Stage 3 node without ROS: its own state, a stand-in service, recorded intakes."""
    n = R.MissionInterpreter.__new__(R.MissionInterpreter)
    n.stage3, n.plan, n.plan_stale = True, S.Plan(), False
    n.updating, n.pending, n.queue, n.working = {}, {}, deque(), None
    n.competition = SimpleNamespace(run_id='run', map_id='map', map_revision=1,
                                    target_revision=1)
    n.update_client = Service()
    n.finished, n.started = [], []
    n.finish = lambda intake, outcome, issues: n.finished.append(
        (intake.mission_id, outcome, [i.detail for i in issues]))
    n.start = lambda intake, registry: n.started.append(intake.mission_id)
    n.context_ready = lambda: True
    n.targets = {'targets': []}
    n.robot_states, n.mission_state = {}, None
    n.get_logger = lambda: SimpleNamespace(info=lambda *args: None)
    return n


def submit(n, mid, parts):
    """Queue a checked update as updated() does after build_update."""
    entry = {'intake': MissionIntakeResult(mission_id=mid), 'parts': parts, 'index': 0,
             'retried': False, 'record': {'sent': []}}
    n.send_part(entry)
    n.updating[mid] = entry


def test_next_instruction_waits_for_the_reply(monkeypatch):
    monkeypatch.setattr(R, 'registry_from_target_list', lambda targets: None)
    n = node()
    submit(n, 'm1', [update(add('rescue-S1', 'S1'))])
    n.queue.append(MissionIntakeResult(mission_id='m2'))
    n.tick()
    n.tick()
    assert n.started == [] and len(n.update_client.calls) == 1
    n.update_client.calls[0][1].answer(True, 1)
    n.tick()
    assert n.finished == [('m1', 3, [])]
    assert n.started == ['m2'] and n.plan.revision == 1 and 'rescue-S1' in n.plan.steps


def test_second_batch_goes_after_the_first_is_accepted():
    n = node()
    first = update(add('rescue-S5', 'S5', release=['rescue-C2']))
    second = update({S.OPERATION: S.MODIFY, S.STEP_ID: 'rescue-C2', S.TARGET_ID: 'C2',
                     S.ROBOT_COUNT: 1})
    submit(n, 'm1', [first, second])
    n.tick_updates()
    n.update_client.calls[0][1].answer(True, 4)
    n.tick_updates()
    n.tick_updates()
    requests = [r for r, _ in n.update_client.calls]
    assert [(r.update_id, r.base_revision) for r in requests] == [('m1', 0), ('m1-2', 4)]
    assert json.loads(requests[1].update_json) == second
    assert n.finished == []
    n.update_client.calls[1][1].answer(True, 5)
    n.tick_updates()
    assert n.finished == [('m1', 3, [])] and n.plan.revision == 5


def test_refusal_of_the_second_batch_says_the_first_was_accepted():
    n = node()
    submit(n, 'm1', [update(add('rescue-S5', 'S5')), update(add('rescue-S6', 'S6'))])
    n.tick_updates()
    n.update_client.calls[0][1].answer(True, 1)
    n.tick_updates()
    n.tick_updates()
    n.update_client.calls[1][1].answer(False, 1, 'no robot can reach S6')
    n.tick_updates()
    (mid, outcome, details), = n.finished
    assert outcome == 2 and 'no robot can reach S6' in details[0] and '前一部分已被接受' in details[0]


def test_timeout_then_one_resend_on_stale_revision(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(R.time, 'monotonic', lambda: clock[0])
    n = node()
    submit(n, 'm1', [update(add('rescue-S1', 'S1'))])
    n.tick_updates()
    clock[0] += R.UPDATE_TIMEOUT_S + 1
    n.tick_updates()
    assert n.plan_stale and n.update_client.calls[0][1].cancelled
    assert n.finished[0][1] == 2 and '没有回复' in n.finished[0][2][0]
    # The coordinator had applied m1 (revision 1); m2 goes from revision 0, is refused as
    # stale and goes once more from the revision in the refusal.
    submit(n, 'm2', [update(add('rescue-S2', 'S2'))])
    n.tick_updates()
    n.update_client.calls[1][1].answer(False, 1, 'stale mission revision')
    n.tick_updates()
    n.tick_updates()
    assert [r.base_revision for r, _ in n.update_client.calls] == [0, 0, 1]
    n.update_client.calls[2][1].answer(False, 2, 'stale mission revision')
    n.tick_updates()
    assert n.finished[-1][0] == 'm2' and n.finished[-1][1] == 2
    assert len(n.update_client.calls) == 3


def test_stale_refusal_is_not_resent_without_a_timeout():
    n = node()
    submit(n, 'm1', [update(add('rescue-S1', 'S1'))])
    n.tick_updates()
    n.update_client.calls[0][1].answer(False, 3, 'stale mission revision')
    n.tick_updates()
    n.tick_updates()
    assert len(n.update_client.calls) == 1 and n.finished[0][1] == 2 and n.plan.revision == 3


def state(mission_id, value):
    return MissionExecutionState(mission_id=mission_id, state=value)


def test_plan_is_forgotten_after_an_abort_or_another_plan():
    # Card 10d: after an e-stop every update to the old mission was refused as stale.
    n = node()
    n.plan = S.Plan(mission_id='m1', revision=3, steps={'rescue-S1': {}})
    n.on_mission_state(state('m1', MissionExecutionState.STATE_EXECUTING))
    assert n.plan.revision == 3
    n.on_mission_state(state('m1', MissionExecutionState.STATE_ABORTED))
    assert (n.plan.mission_id, n.plan.revision, n.plan.steps) == ('', 0, {})
    n.plan = S.Plan(mission_id='m1', revision=3)
    n.on_mission_state(state('plan-2', MissionExecutionState.STATE_EXECUTING))
    assert n.plan.mission_id == '' and n.plan.revision == 0
    assert n.stage3_context().steps == {} and n.plan.mission_id == 'plan-2', \
        'the new running mission is adopted from revision 0'


def test_old_or_finished_missions_leave_the_plan_alone():
    n = node()
    n.plan = S.Plan(mission_id='m2', revision=2)
    n.on_mission_state(state('m1', MissionExecutionState.STATE_ABORTED))
    n.on_mission_state(state('m1', MissionExecutionState.STATE_COMPLETED))
    n.on_mission_state(state('m2', MissionExecutionState.STATE_COMPLETED))
    assert (n.plan.mission_id, n.plan.revision) == ('m2', 2)


def test_an_idle_mission_is_adopted():
    n = node()
    n.mission_state = state('plan-1', MissionExecutionState.STATE_IDLE)
    n.stage3_context()
    assert n.plan.mission_id == 'plan-1' and n.plan.revision == 0
