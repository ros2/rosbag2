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

import importlib.util
import pathlib

import pytest


def _load_launch_module():
    path = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'benchmark_launch.py'
    spec = importlib.util.spec_from_file_location('benchmark_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_declares_benchmark_and_producers_arguments():
    ld = _load_launch_module().generate_launch_description()
    names = [arg.name for arg in ld.get_launch_arguments()]
    assert names == ['benchmark', 'producers']


def test_missing_config_files_are_reported(tmp_path):
    module = _load_launch_module()
    existing = tmp_path / 'producers.yaml'
    existing.write_text('{}')
    with pytest.raises(RuntimeError, match='Batch config file .* does not exist'):
        module._parse_arguments(str(tmp_path / 'nope.yaml'), str(existing))
    with pytest.raises(RuntimeError, match='Producers config file .* does not exist'):
        module._parse_arguments(str(existing), str(tmp_path / 'nope.yaml'))
