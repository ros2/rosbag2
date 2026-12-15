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

import argparse

import pytest

from ros2bag.verb.record import add_recorder_arguments
from ros2bag.verb.record import validate_parsed_arguments


@pytest.fixture
def parser():
    parser = argparse.ArgumentParser()
    add_recorder_arguments(parser)
    return parser


@pytest.mark.parametrize('mode', ['file', 'message'])
def test_compression_mode_needs_format(parser, mode):
    args = parser.parse_args(['--topics', '/chatter', '--compression-mode', mode])
    error = validate_parsed_arguments(args, '/nonexistent/ros2bag_test_bag')
    assert error is not None
    assert '--compression-format' in error
    assert 'zstd' in error


def test_compression_mode_with_format(parser):
    args = parser.parse_args(
        ['--topics', '/chatter', '--compression-mode', 'file', '--compression-format', 'zstd'])
    assert validate_parsed_arguments(args, '/nonexistent/ros2bag_test_bag') is None


def test_compression_format_without_mode(parser):
    args = parser.parse_args(['--topics', '/chatter', '--compression-format', 'zstd'])
    error = validate_parsed_arguments(args, '/nonexistent/ros2bag_test_bag')
    assert 'without a compression mode' in error


def test_compression_help(parser):
    help_text = ' '.join(parser.format_help().split())
    assert 'Has no effect if no compression mode is chosen' not in help_text
    assert 'Default: .' not in help_text
    assert 'files or messages that may be queued' not in help_text
