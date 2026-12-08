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
Local model layer: every instruction goes to the model; the rule only checks afterwards.

The model runs in a local llama.cpp server (see ``model_server.py``); this
module only talks to it over HTTP on 127.0.0.1 and never calls a cloud API.
Settings live in ``config/model.yaml``.

Modes (``mode`` in the config). The final rulebook (Stage 3, 4.1 and 5.3) wants every
instruction understood by the LLM, so only ``model`` and ``model_veto`` are for the final;
``rule`` and ``stacked`` are kept for comparison (card 10a).

- ``model``: the model answers every instruction; only the converter's checks below can
  stop its plan.
- ``model_veto``: the model answers every instruction first. When it gives a plan, the rule
  reads the instruction too, and a problem the rule recognised (the refusals ``stacked``
  returns as is, see below) vetoes that plan. The rule never gives a plan and never refuses
  before the model; a rule that did not understand the instruction vetoes nothing.
- ``rule``: the rule baseline only, exactly as before.
- ``stacked``: the rule answers first. The rule has answered when
  it returns a plan, whatever the validator later says about that plan (a
  cycle or an unknown target is a problem the rule found, not one it missed).
  A rule failure goes to the model only when the rule did not understand the
  instruction: a constraint word no rule used (``不猜``), or a prerequisite or
  "before" that points at targets by a pronoun or short name the rule cannot
  resolve ("the first two", "the others"), or a plan where a step waits for
  itself (the rule misread the sentence). Every other rule failure is a
  problem the rule recognised (no mission, injection, low-level motion,
  condition or fallback, vague or unnamed targets, "or" choice,
  contradiction, a policy set to reject) and is returned as is.

The model answers in the intermediate format of ``converter.py``; a JSON
schema built per instruction constrains the output and limits target ids to
the ones written in the instruction. Its plan must name exactly the targets
written in the instruction, otherwise it is rejected with 13. When the model
cannot be used the result is a failure with 10 (unavailable), 11 (timeout)
or 12 (output not structured); no plan is returned in those cases.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import os
from pathlib import Path
import re
import socket
import time
from typing import Any, Callable, Mapping
import urllib.error
import urllib.request

import yaml

from . import stage3
from .converter import ConversionError, convert, INTERMEDIATE_CODES, PolicyRefusal
from .converter import offered_targets, semantic_problem
from .interpreter import (CODE_INSTRUCTION_AMBIGUOUS, CODE_OUTPUT_UNSTRUCTURED, interpret,
                          InterpretationResult, Issue, RULE_SELF_LOOP)
from .policy import load_policy, PACKAGE_NAME, Policy

# Values copied from src/edgeai_robot_interfaces/msg/MissionValidationIssue.msg;
# test_issue_codes.py compares them with the file.
CODE_MODEL_UNAVAILABLE = 10
CODE_MODEL_TIMEOUT = 11

MODES = ('rule', 'model', 'stacked', 'model_veto')
OUTPUTS = ('mission_plan', 'rescue_update')
# Modes where every instruction goes to the model first (card 10a).
MODEL_FIRST = ('model', 'model_veto')
ALLOWED_HOSTS = ('127.0.0.1', 'localhost')

# End of the rule's detail when a constraint word was left unused (interpreter.interpret);
# test_model_layer.py checks that the rule still words it this way.
RULE_NOT_UNDERSTOOD = '没有被任何规则用上，不猜'
# Start of the detail when the rule vetoes the model's plan (mode model_veto).
RULE_VETO = '规则检查否决了模型的计划：'
# Code 13 details (interpreter._Parser) where the rule could not tell which targets a
# reference such as "the first two" or "the others" means; the model reads those (card 05d).
RULE_UNRESOLVED_REFERENCES = ('前置条件没有指明是哪些目标', '先后关系没有指明目标')
# Code 13 details where the rule misread the instruction itself (card 05e): a step waiting for
# itself. The model reads those too.
RULE_MISREAD = (RULE_SELF_LOOP,)


def rule_did_not_understand(result: InterpretationResult) -> bool:
    """Return True only for a rule failure that the model may try again."""
    if result.ok or len(result.issues) != 1:
        return False
    issue = result.issues[0]
    return (issue.detail.endswith(RULE_NOT_UNDERSTOOD)
            or (issue.code == CODE_INSTRUCTION_AMBIGUOUS
                and issue.detail in RULE_UNRESOLVED_REFERENCES + RULE_MISREAD))


class ModelConfigError(ValueError):
    """config/model.yaml is missing a key or has a value the model layer cannot use."""


@dataclass(frozen=True)
class ModelSpec:
    name: str
    files: tuple[str, ...]
    sha256: tuple[str, ...]
    # Extra llama-server arguments for this model only (model D: chat template, no thinking).
    server_args: tuple[str, ...] = ()


@dataclass(frozen=True)
class ModelConfig:
    mode: str
    model: str
    models: dict[str, ModelSpec]
    model_dir: str
    llama_server: str
    endpoint: str
    n_gpu_layers: int
    threads: int
    context: int
    timeout_s: float
    seed: int
    max_tokens: int
    prompt_version: str
    cache_prompt: bool = True
    # mission_plan: the Task 2B path (validator node, /edge/mission_plan). rescue_update:
    # Stage 3, prompt stage3_prompt_version, checked updates to /edge/submit_rescue_update.
    output: str = 'mission_plan'
    stage3_prompt_version: str = 'en-s3-v5'
    # Send excluded_robot_ids / CANCEL steps (Ye's 1bdad3e); off refuses such instructions.
    stage3_excluded_robots: bool = True
    stage3_cancel: bool = True
    stage3_max_robots: int = 3

    def stage3_options(self) -> stage3.Options:
        return stage3.Options(excluded_robots=self.stage3_excluded_robots,
                              cancel=self.stage3_cancel, max_robots=self.stage3_max_robots)

    @property
    def spec(self) -> ModelSpec:
        return self.models[self.model]

    def model_paths(self) -> list[Path]:
        root = Path(os.path.expanduser(self.model_dir))
        return [root / f for f in self.spec.files]

    def backend(self) -> str:
        return f'GPU (n_gpu_layers={self.n_gpu_layers})' if self.n_gpu_layers > 0 else 'CPU'


def _share_file(*parts: str) -> Path:
    """Return a file from the source tree, else from the installed share dir."""
    source = Path(__file__).resolve().parent.parent.joinpath(*parts)
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(PACKAGE_NAME)).joinpath(*parts)


def default_config_path() -> Path:
    return _share_file('config', 'model.yaml')


def _flag(value: Any) -> bool:
    return str(value).lower() in ('true', '1', 'yes')


def load_config(path: Path | str | None = None, **overrides: Any) -> ModelConfig:
    """
    Read config/model.yaml.

    Environment variables override the file so the same code runs on a laptop
    CPU and on a GPU node: ``EDGEAI_MODEL_MODE``, ``EDGEAI_MODEL``,
    ``EDGEAI_MODEL_DIR``, ``EDGEAI_LLAMA_SERVER``, ``EDGEAI_N_GPU_LAYERS``,
    ``EDGEAI_MODEL_THREADS``, ``EDGEAI_CACHE_PROMPT``, ``EDGEAI_PROMPT_VERSION``,
    ``EDGEAI_OUTPUT``, ``EDGEAI_PROMPT_VERSION_S3``, ``EDGEAI_S3_EXCLUDED_ROBOTS``,
    ``EDGEAI_S3_CANCEL``, ``EDGEAI_S3_MAX_ROBOTS``.
    Keyword ``overrides`` win over both.
    """
    path = Path(path) if path is not None else default_config_path()
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ModelConfigError(f'{path}: expected a mapping')
    env = {'mode': 'EDGEAI_MODEL_MODE', 'model': 'EDGEAI_MODEL', 'model_dir': 'EDGEAI_MODEL_DIR',
           'llama_server': 'EDGEAI_LLAMA_SERVER', 'n_gpu_layers': 'EDGEAI_N_GPU_LAYERS',
           'threads': 'EDGEAI_MODEL_THREADS', 'cache_prompt': 'EDGEAI_CACHE_PROMPT',
           'prompt_version': 'EDGEAI_PROMPT_VERSION', 'output': 'EDGEAI_OUTPUT',
           'stage3_prompt_version': 'EDGEAI_PROMPT_VERSION_S3',
           'stage3_excluded_robots': 'EDGEAI_S3_EXCLUDED_ROBOTS',
           'stage3_cancel': 'EDGEAI_S3_CANCEL', 'stage3_max_robots': 'EDGEAI_S3_MAX_ROBOTS'}
    for key, var in env.items():
        if os.environ.get(var):
            data[key] = os.environ[var]
    data.update(overrides)
    try:
        models = {k: ModelSpec(name=v['name'], files=tuple(v['files']),
                               server_args=tuple(str(a) for a in v.get('server_args', ())),
                               sha256=tuple(v['sha256']))
                  for k, v in data.pop('models').items()}
        config = ModelConfig(
            mode=str(data['mode']), model=str(data['model']), models=models,
            model_dir=str(data['model_dir']), llama_server=str(data['llama_server']),
            endpoint=str(data['endpoint']), n_gpu_layers=int(data['n_gpu_layers']),
            threads=int(data['threads']), context=int(data['context']),
            timeout_s=float(data['timeout_s']), seed=int(data['seed']),
            max_tokens=int(data['max_tokens']), prompt_version=str(data['prompt_version']),
            cache_prompt=str(data.get('cache_prompt', True)).lower() in ('true', '1', 'yes'),
            output=str(data.get('output', 'mission_plan')),
            stage3_prompt_version=str(data.get('stage3_prompt_version', 'en-s3-v5')),
            stage3_excluded_robots=_flag(data.get('stage3_excluded_robots', True)),
            stage3_cancel=_flag(data.get('stage3_cancel', True)),
            stage3_max_robots=int(data.get('stage3_max_robots', 3)))
    except (KeyError, TypeError, ValueError) as err:
        raise ModelConfigError(f'{path}: {err!r}') from err
    if config.mode not in MODES:
        raise ModelConfigError(f'mode={config.mode!r} is not one of {MODES}')
    if config.output not in OUTPUTS:
        raise ModelConfigError(f'output={config.output!r} is not one of {OUTPUTS}')
    if config.model not in config.models:
        raise ModelConfigError(f'model={config.model!r} is not one of {sorted(config.models)}')
    if any(len(s.files) != len(s.sha256) for s in config.models.values()):
        raise ModelConfigError('every model needs one sha256 per file')
    match = re.fullmatch(r'http://([^:/]+):(\d+)', config.endpoint)
    if not match or match.group(1) not in ALLOWED_HOSTS:
        raise ModelConfigError('endpoint must be a local http://127.0.0.1:<port> server')
    return config


def output_schema(targets: list[str]) -> dict:
    """JSON schema of the intermediate format; target ids limited to ``targets``."""
    declined = {'type': 'object', 'additionalProperties': False, 'required': ['ok', 'code'],
                'properties': {'ok': {'const': False},
                               'code': {'enum': list(INTERMEDIATE_CODES)}}}
    if not targets:
        return declined
    target = {'enum': list(targets)}
    group = {'type': 'object', 'additionalProperties': False, 'required': ['targets', 'after'],
             'properties': {
                 'targets': {'type': 'array', 'minItems': 1, 'items': target},
                 'after': {'type': 'array', 'items': {'anyOf': [
                     {'type': 'integer', 'minimum': 1}, target]}}}}
    limit = {'type': 'object', 'additionalProperties': False, 'required': ['targets', 'text'],
             'properties': {'targets': {'type': 'array', 'items': target},
                            'text': {'type': 'string', 'minLength': 1, 'maxLength': 80}}}
    accepted = {'type': 'object', 'additionalProperties': False,
                'required': ['ok', 'groups', 'priority', 'time_limits', 'named_robots'],
                'properties': {
                    'ok': {'const': True},
                    'groups': {'type': 'array', 'minItems': 1, 'items': group},
                    'priority': {'type': 'array',
                                 'items': {'type': 'array', 'minItems': 1, 'items': target}},
                    'time_limits': {'type': 'array', 'items': limit},
                    'named_robots': {'type': 'array',
                                     'items': {'type': 'string', 'minLength': 1,
                                               'maxLength': 40}}}}
    return {'oneOf': [accepted, declined]}


def load_prompt(version: str, policy: Policy) -> str:
    """
    Prompt template with the active policy values filled in.

    Only the policy keys and values are inserted (they are English
    identifiers such as ``named_robot=drop_robot``); the prompt stays English
    and does not restate the policy table in its own words.
    """
    template = _share_file('prompts', f'{version}.txt').read_text(encoding='utf-8')
    lines = [f'{key}={value}' for key, value in asdict(policy).items()]
    return template.replace('{{POLICY}}', '\n'.join(lines))


def _fail(code: int, detail: str, notes: list[str] | None = None) -> InterpretationResult:
    return InterpretationResult(ok=False, issues=[Issue(code=code, detail=detail)],
                                notes=list(notes or []))


@dataclass
class Trace:
    """What happened for the last instruction; ``raw`` is the model text verbatim."""

    path: str = ''
    raw: str = ''
    elapsed_s: float = 0.0
    completion_tokens: int = 0
    rule: dict = field(default_factory=dict)


Transport = Callable[[dict, float], dict]


def http_transport(endpoint: str) -> Transport:
    def send(payload: dict, timeout: float) -> dict:
        request = urllib.request.Request(
            endpoint + '/v1/chat/completions',
            json.dumps(payload, ensure_ascii=False).encode('utf-8'),
            {'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=timeout) as reply:
            return json.load(reply)
    return send


class ModelInterpreter:
    """
    Interpreter with the same ``interpret(instruction, registry, policy)`` contract as the rule.

    ``transport`` sends one chat-completion request and returns the decoded
    reply; tests pass a stand-in instead of a server.
    """

    def __init__(self, config: ModelConfig | None = None, transport: Transport | None = None):
        self.config = config or load_config()
        self.transport = transport or http_transport(self.config.endpoint)
        self.trace = Trace()

    @property
    def model_name(self) -> str:
        return self.config.spec.name

    def interpret(self, instruction: str, registry: Mapping[str, str] | None = None,
                  policy: Policy | None = None) -> InterpretationResult:
        policy = policy or load_policy()
        self.trace = Trace()
        mode = self.config.mode
        if mode in MODEL_FIRST:
            result = self._model(instruction, registry or {}, policy)
            if mode == 'model_veto' and result.ok:
                return self._veto(result, instruction, registry, policy)
            return result
        ruled = interpret(instruction, registry, policy)
        self.trace.rule = ruled.to_dict()
        if mode == 'rule' or ruled.ok:
            self.trace.path = 'rule'
            ruled.notes.append('路径：规则')
            return ruled
        if not rule_did_not_understand(ruled):
            self.trace.path = 'rule'
            ruled.notes.append('路径：规则（规则认出了问题，不交模型）')
            return ruled
        return self._model(instruction, registry or {}, policy)

    def _veto(self, result: InterpretationResult, instruction: str,
              registry: Mapping[str, str] | None, policy: Policy) -> InterpretationResult:
        """Keep the model's plan unless the rule recognised a problem in the instruction."""
        ruled = interpret(instruction, registry, policy)
        self.trace.rule = ruled.to_dict()
        if ruled.ok or rule_did_not_understand(ruled):
            result.notes.append('规则检查：没有否决')
            return result
        issues = [Issue(code=i.code, detail=RULE_VETO + i.detail) for i in ruled.issues]
        return InterpretationResult(ok=False, issues=issues,
                                    notes=result.notes + ['规则检查：否决'])

    def _ask(self, payload: dict, notes: list[str]) -> dict | InterpretationResult:
        """
        Send one request; return the accepted JSON object, or a failure for the caller.

        The raw text, time and token count go into ``self.trace``. A declined answer
        ({"ok": false, "code": 12 or 13}) is returned as a failure with that code.
        """
        begin = time.perf_counter()
        try:
            reply = self.transport(payload, self.config.timeout_s)
            choice = reply['choices'][0]
            self.trace.raw = choice['message']['content'] or ''
            self.trace.completion_tokens = int(reply.get('usage', {}).get('completion_tokens', 0))
        except (TimeoutError, socket.timeout):
            return _fail(CODE_MODEL_TIMEOUT, '本地模型超时', notes)
        except urllib.error.URLError as err:
            if isinstance(err.reason, (TimeoutError, socket.timeout)):
                return _fail(CODE_MODEL_TIMEOUT, '本地模型超时', notes)
            return _fail(CODE_MODEL_UNAVAILABLE, '本地模型服务不可用', notes)
        except (OSError, KeyError, IndexError, TypeError, ValueError):
            return _fail(CODE_MODEL_UNAVAILABLE, '本地模型服务不可用或回复格式不对', notes)
        finally:
            self.trace.elapsed_s = time.perf_counter() - begin
        if choice.get('finish_reason') != 'stop':
            return _fail(CODE_OUTPUT_UNSTRUCTURED, '模型输出没有正常结束', notes)
        try:
            value = json.loads(self.trace.raw)
            if not isinstance(value, dict) or not isinstance(value.get('ok'), bool):
                raise ConversionError('output is not an intermediate object')
            if not value['ok']:
                code, reason = value.get('code'), value.get('reason')
                if (code not in INTERMEDIATE_CODES or not {'ok', 'code'} <= set(value)
                        <= {'ok', 'code', 'reason'}
                        or reason not in (None, *stage3.DECLINE_REASONS)):
                    raise ConversionError('a declined answer needs ok, code 12 or 13 and at '
                                          'most a reason')
                why = f'（原因：{reason}）' if reason else ''
                return _fail(code, f'模型判断这条指令解释不了{why}', notes)
        except (ValueError, ConversionError) as err:
            return _fail(CODE_OUTPUT_UNSTRUCTURED, f'模型输出不成结构：{err}', notes)
        return value

    def interpret_update(self, instruction: str, context: stage3.Context) -> stage3.UpdateResult:
        """
        Stage 3: ask the model what the instruction changes in the running mission.

        Every instruction goes to the model (prompt ``stage3_prompt_version``); the rule does
        not answer or veto here, because it knows neither the Stage 3 target ids (S1, C1, V1)
        nor robot names and coordinates. The result holds the model's reading
        (``meaning``); ``stage3.build_update`` turns it into update_json and checks it.
        """
        cfg = self.config
        self.trace = Trace(path='model')
        notes = [f'路径：模型 {cfg.spec.name}（提示词 {cfg.stage3_prompt_version}，{cfg.backend()}）']
        payload = {
            'messages': [
                {'role': 'system', 'content': _share_file(
                    'prompts', f'{cfg.stage3_prompt_version}.txt').read_text(encoding='utf-8')},
                {'role': 'user', 'content': context.message(instruction)}],
            'temperature': 0, 'seed': cfg.seed, 'max_tokens': cfg.max_tokens,
            'cache_prompt': cfg.cache_prompt,
            'response_format': {'type': 'json_schema', 'json_schema': {
                'name': 'rescue_update', 'strict': True, 'schema': stage3.output_schema()}}}
        value = self._ask(payload, notes)
        if isinstance(value, InterpretationResult):
            return stage3.UpdateResult(ok=False, issues=value.issues, notes=value.notes)
        return stage3.UpdateResult(ok=True, meaning=value, notes=notes)

    def _model(self, instruction: str, registry: Mapping[str, str],
               policy: Policy) -> InterpretationResult:
        cfg = self.config
        self.trace.path = 'model'
        notes = [f'路径：模型 {cfg.spec.name}（提示词 {cfg.prompt_version}，{cfg.backend()}）']
        targets = offered_targets(instruction, registry)
        payload = {
            'messages': [
                {'role': 'system', 'content': load_prompt(cfg.prompt_version, policy)},
                {'role': 'user', 'content': json.dumps(
                    {'targets': {t: registry.get(t, 'unknown') for t in targets},
                     'instruction': instruction}, ensure_ascii=False)}],
            'temperature': 0, 'seed': cfg.seed, 'max_tokens': cfg.max_tokens,
            'cache_prompt': cfg.cache_prompt,
            'response_format': {'type': 'json_schema', 'json_schema': {
                'name': 'mission', 'strict': True, 'schema': output_schema(targets)}}}
        value = self._ask(payload, notes)
        if isinstance(value, InterpretationResult):
            return value
        try:
            steps, policy_notes = convert(value, instruction, policy)
        except PolicyRefusal as err:
            return _fail(CODE_INSTRUCTION_AMBIGUOUS, str(err), notes)
        except (ValueError, ConversionError) as err:
            return _fail(CODE_OUTPUT_UNSTRUCTURED, f'模型输出不成结构：{err}', notes)
        problem = semantic_problem(instruction, steps, registry)
        if problem:
            return _fail(CODE_INSTRUCTION_AMBIGUOUS, f'模型计划和指令的目标不一致：{problem}', notes)
        return InterpretationResult(ok=True, steps=steps, notes=notes + policy_notes)
