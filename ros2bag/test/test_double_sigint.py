# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""A second Ctrl+C, as sent by both the terminal and ros2 launch, must not change the exit code."""

import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import pytest

pytestmark = pytest.mark.skipif(
    sys.platform == 'win32', reason='Sends POSIX signals to a process group')


def _start(cmd, ready_text, timeout=30.0):
    process = subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        start_new_session=True)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        readable, _, _ = select.select([process.stdout], [], [], 0.5)
        if readable and ready_text in process.stdout.readline():
            return process
    process.kill()
    pytest.fail(f'{cmd} did not print {ready_text!r}')


def _send_two_sigints(process, delay):
    time.sleep(1.0)
    os.killpg(process.pid, signal.SIGINT)
    time.sleep(delay)
    os.killpg(process.pid, signal.SIGINT)
    process.communicate(timeout=60)
    return process.returncode


@pytest.mark.parametrize('delay', [0.0, 0.01, 0.02])
def test_record_and_play_exit_cleanly_on_two_sigints(tmp_path: Path, delay):
    bag = tmp_path / 'bag'
    recorder = _start(['ros2', 'bag', 'record', '-a', '-o', str(bag)], 'Recording...')
    assert _send_two_sigints(recorder, delay) == 0
    assert (bag / 'metadata.yaml').exists()

    player = _start(['ros2', 'bag', 'play', '--loop', str(bag)], 'Press SPACE')
    assert _send_two_sigints(player, delay) == 0
