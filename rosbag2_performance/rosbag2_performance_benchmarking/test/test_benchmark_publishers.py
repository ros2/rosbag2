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

import os
import subprocess

import pytest

BENCHMARK_PUBLISHERS = os.environ.get('BENCHMARK_PUBLISHERS')

pytestmark = pytest.mark.skipif(
    not BENCHMARK_PUBLISHERS, reason='BENCHMARK_PUBLISHERS is not set')


def _run(tmp_path, group):
    config = tmp_path / 'producers.yaml'
    config.write_text(
        'rosbag2_performance_benchmarking_node:\n'
        '  ros__parameters:\n'
        '    publishers:\n'
        '      publisher_groups: ["g"]\n'
        '      wait_for_subscriptions: False\n'
        '      g: {' + group + '}\n')
    return subprocess.run(
        [BENCHMARK_PUBLISHERS, '--ros-args', '--params-file', str(config)],
        capture_output=True, text=True, timeout=30)


def test_zero_messages_finishes(tmp_path):
    result = _run(
        tmp_path,
        'publishers_count: 1, topic_root: "z", msg_size_bytes: 100, msg_count_each: 0, '
        'rate_hz: 10')
    assert result.returncode == 0
    assert 'Benchmark terminated' in result.stderr


def test_invalid_qos_is_rejected(tmp_path):
    result = _run(
        tmp_path,
        'publishers_count: 1, topic_root: "t", msg_size_bytes: 100, msg_count_each: 1, '
        'rate_hz: 10, qos: {qos_reliability: "best-effort"}')
    assert result.returncode == 1
    assert "qos_reliability 'best-effort': use 'reliable' or 'best_effort'" in result.stderr


def test_size_of_a_type_that_cant_be_resized_is_rejected(tmp_path):
    result = _run(
        tmp_path,
        'publishers_count: 1, topic_root: "t", msg_type: "sensor_msgs::msg::Imu", '
        'msg_size_bytes: 100, msg_count_each: 1, rate_hz: 10')
    assert result.returncode == 1
    assert "msg_size_bytes can't be used with sensor_msgs::msg::Imu" in result.stderr
