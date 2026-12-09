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
Start the local llama.cpp server for the model layer.

Reads config/model.yaml, checks the sha256 of every weight file, prints
which model and which backend (CPU, or GPU with how many layers) it starts,
then replaces itself with llama-server listening on 127.0.0.1 only.
"""

from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import sys
from urllib.parse import urlparse

from .model import load_config, ModelConfig


def sha256_of(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def check_weights(config: ModelConfig) -> list[str]:
    """Return problems with the configured weight files; empty when all match."""
    problems = []
    for path, expected in zip(config.model_paths(), config.spec.sha256):
        if not path.is_file():
            problems.append(f'missing: {path}')
        elif sha256_of(path) != expected:
            problems.append(f'sha256 mismatch: {path}')
    return problems


def server_command(config: ModelConfig) -> list[str]:
    port = str(urlparse(config.endpoint).port)
    threads = str(config.threads)
    return [os.path.expanduser(config.llama_server), '-m', str(config.model_paths()[0]),
            '--host', '127.0.0.1', '--port', port, '-t', threads, '-tb', threads,
            '-c', str(config.context), '-ngl', str(config.n_gpu_layers), '-np', '1',
            '--seed', str(config.seed), '--temp', '0', '--no-webui', *config.spec.server_args]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--config', help='model.yaml (default: the package config)')
    parser.add_argument('--skip-sha256', action='store_true',
                        help='skip the weight check (only when it was just checked)')
    args = parser.parse_args(argv)
    config = load_config(args.config)
    if not args.skip_sha256:
        problems = check_weights(config)
        if problems:
            print('model_server: weights not usable:\n  ' + '\n  '.join(problems),
                  file=sys.stderr)
            return 2
        print(f'model_server: sha256 ok for {len(config.spec.files)} file(s)', flush=True)
    command = server_command(config)
    print(f'model_server: model {config.model} ({config.spec.name}), '
          f'backend {config.backend()}, threads {config.threads}, '
          f'context {config.context}, endpoint {config.endpoint}', flush=True)
    print('model_server: ' + ' '.join(command), flush=True)
    os.execv(command[0], command)
    return 0  # not reached


if __name__ == '__main__':
    sys.exit(main())
