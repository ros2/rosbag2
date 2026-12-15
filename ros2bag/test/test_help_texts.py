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

from ros2bag.verb.burst import BurstVerb
from ros2bag.verb.play import PlayVerb
from ros2bag.verb.record import RecordVerb


def help_text(verb):
    parser = argparse.ArgumentParser()
    verb().add_arguments(parser, 'ros2 bag')
    # Join the lines that argparse wraps
    return ' '.join(parser.format_help().split())


@pytest.mark.parametrize('verb, wrong_text', [
    (RecordVerb, 'types.Recorder'),
    (PlayVerb, 'publishing.If'),
    (PlayVerb, ' Then number'),
    (BurstVerb, 'At least one topic needs to be specified'),
])
def test_help_text_typos(verb, wrong_text):
    assert wrong_text not in help_text(verb)


def test_burst_selection_help():
    text = help_text(BurstVerb)
    assert 'If this option is not given, all topics are replayed.' in text
