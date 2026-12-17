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

import yaml

HEADER = ('storage_id instances frequency message_size total_messages_sent cache_size '
          'max_bagfile_size storage_config compression compression_queue compression_threads '
          'total_produced total_recorded_count producer_cpu_usage recorder_cpu_usage')


def _load_report_module():
    path = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'report_gen.py'
    spec = importlib.util.spec_from_file_location('report_gen', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _write_benchmark(directory):
    benchmark = {'rosbag2_performance_benchmarking': {'benchmark_node': {'ros__parameters': {
        'benchmark': {
            'repeat_each': 1,
            'parameters': {
                'compression': [''],
                'compression_queue_size': [1],
                'compression_threads': [0],
                'max_bag_size': [0],
            },
        },
    }}}}
    producers = {'rosbag2_performance_benchmarking_node': {'ros__parameters': {
        'publishers': {'publisher_groups': ['g']},
    }}}
    (directory / 'benchmark.yaml').write_text(yaml.dump(benchmark))
    (directory / 'producers.yaml').write_text(yaml.dump(producers))
    # The same cache size with two storage plugins: 100% recorded with mcap, 50% with sqlite3.
    rows = [
        'mcap 1 10 100 10 1000 0  "" 1 0 10 10 1.0 1.0',
        'sqlite3 1 10 100 10 1000 0  "" 1 0 10 5 1.0 1.0',
    ]
    (directory / 'results.csv').write_text('\n'.join([HEADER] + rows) + '\n')


def test_storage_plugins_are_reported_separately(tmp_path, capsys):
    _write_benchmark(tmp_path)
    _load_report_module().Report(str(tmp_path)).generate()
    output = capsys.readouterr().out
    assert 'storage: mcap, storage config: default:' in output
    assert 'storage: sqlite3, storage config: default:' in output
    assert 'average: 100.00%' in output
    assert 'average: 50.00%' in output
