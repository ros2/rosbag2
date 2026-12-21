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

"""
Write the same messages to sqlite3 bags with different settings and time it.

Usage: python3 write_speed.py [MESSAGES] [CACHE_SIZE]

CACHE_SIZE is in bytes, like ``ros2 bag record --max-cache-size``.
The default is the default of ``ros2 bag record``; 0 writes each message on its own.
"""

import shutil
import sys
import time

from rclpy.serialization import serialize_message
import rosbag2_py
from std_msgs.msg import String

COUNT = int(sys.argv[1]) if len(sys.argv) > 1 else 20000
CACHE_SIZE = int(sys.argv[2]) if len(sys.argv) > 2 else 100 * 1024 * 1024
DATA = serialize_message(String(data='x' * 1000))

SETTINGS = [
    ('none', {}),
    ('resilient', {'storage_preset_profile': 'resilient'}),
    ('safe_write.yaml', {'storage_config_uri': 'safe_write.yaml'}),
]

for name, options in SETTINGS:
    shutil.rmtree('speed_bag', ignore_errors=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(
            uri='speed_bag', storage_id='sqlite3', max_cache_size=CACHE_SIZE, **options),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(0, '/data', 'std_msgs/msg/String', 'cdr'))
    start = time.perf_counter()
    for i in range(COUNT):
        writer.write('/data', DATA, i)
    writer.close()
    seconds = time.perf_counter() - start
    print(f'{name:16} {COUNT / seconds:8.0f} messages/s')
