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

"""Print the messages of a .db3 file, reading it with the sqlite3 module of Python."""

import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# Open the file read-only, so the script never changes the bag.
connection = sqlite3.connect(f'file:{sys.argv[1]}?mode=ro', uri=True)

# Map each topic id to the topic name and the Python class of its type.
topics = {
    topic_id: (name, get_message(type_name))
    for topic_id, name, type_name in connection.execute('SELECT id, name, type FROM topics')
}

rows = connection.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp')
for topic_id, timestamp, data in rows:
    name, message_type = topics[topic_id]
    message = deserialize_message(data, message_type)
    print(f'{timestamp} {name}: {message}')

connection.close()
