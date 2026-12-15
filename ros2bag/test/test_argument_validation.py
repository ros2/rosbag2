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

from ros2bag import api
from ros2bag.verb.burst import BurstVerb
from ros2bag.verb.play import PlayVerb
from ros2bag.verb.record import add_recorder_arguments
from ros2bag.verb.record import validate_parsed_arguments


def test_check_not_negative_int_with_text():
    with pytest.raises(argparse.ArgumentTypeError, match="'?abc'? is not the valid type"):
        api.check_not_negative_int('abc')


@pytest.mark.parametrize('verb, args', [
    (PlayVerb, ['--wait-for-all-acked', 'abc']),
    (PlayVerb, ['--progress-bar-separation-lines', 'abc']),
    (BurstVerb, ['-n', 'abc']),
])
def test_invalid_int_is_an_argument_error(tmp_path, capsys, verb, args):
    parser = argparse.ArgumentParser()
    verb().add_arguments(parser, 'ros2 bag')
    with pytest.raises(SystemExit):
        parser.parse_args([str(tmp_path)] + args)
    assert 'abc is not the valid type (int)' in capsys.readouterr().err


def test_play_delay_zero(tmp_path):
    parser = argparse.ArgumentParser()
    PlayVerb().add_arguments(parser, 'ros2 bag play')
    assert parser.parse_args([str(tmp_path), '-d', '0']).delay == 0.0
    assert parser.parse_args([str(tmp_path), '-d', '1.5']).delay == 1.5
    with pytest.raises(SystemExit):
        parser.parse_args([str(tmp_path), '-d', '-1'])


def test_record_serialization_format_of_rmw():
    parser = argparse.ArgumentParser()
    add_recorder_arguments(parser)
    args = parser.parse_args(['-f', 'cdr', '--topics', '/chatter'])
    assert args.serialization_format == 'cdr'


def test_record_without_selection_lists_all_options():
    parser = argparse.ArgumentParser()
    add_recorder_arguments(parser)
    error = validate_parsed_arguments(parser.parse_args([]), 'bag')
    for option in ['--all', '--all-actions', '--actions', '--topic-types',
                   '--static-topics-path', '--regex']:
        assert option in error
    assert ',-' not in error


def test_default_preset_without_cli_extension(monkeypatch):
    # A storage plugin without CLI extension gets the 'none' preset
    monkeypatch.setattr(api, 'get_entry_points', lambda group: {})
    parser = argparse.ArgumentParser()
    api.add_writer_storage_plugin_extensions(parser)
    args = parser.parse_args([])
    assert args.storage_preset_profile == 'none'
    assert parser.parse_args(['--storage-preset-profile', 'none']).storage_preset_profile == 'none'
