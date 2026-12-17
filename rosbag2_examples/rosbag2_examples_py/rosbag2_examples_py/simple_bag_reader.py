# Copyright 2024 Sony Group Corporation.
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
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from rclpy.utilities import remove_ros_args
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


class SimpleBagReader(Node):

    def __init__(self, bag_filename):
        super().__init__('simple_bag_reader')
        self.reader = rosbag2_py.SequentialReader()
        # An empty storage_id lets rosbag2 detect the storage plugin (sqlite3 or mcap).
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_filename,
            storage_id='')
        converter_options = rosbag2_py.ConverterOptions('', '')
        self.reader.open(storage_options, converter_options)

        topic_types = {t.name: t.type for t in self.reader.get_all_topics_and_types()}
        if '/chatter' not in topic_types:
            raise RuntimeError(f"The bag '{bag_filename}' has no /chatter topic")
        msg_type = get_message(topic_types['/chatter'])

        self.publisher = self.create_publisher(msg_type, '/chatter', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.done = Future()

    def timer_callback(self):
        while self.reader.has_next():
            msg = self.reader.read_next_ext()
            if msg[0] != '/chatter':
                continue
            self.publisher.publish(msg[1])
            self.get_logger().info('Publish serialized data to ' + msg[0])
            return
        self.get_logger().info('No more messages, stopping.')
        self.timer.cancel()
        self.done.set_result(True)


def main():
    args = remove_ros_args(sys.argv)
    if len(args) != 2:
        print('usage: simple_bag_reader <bag>', file=sys.stderr)
        return 2
    try:
        with rclpy.init():
            sbr = SimpleBagReader(args[1])
            rclpy.spin_until_future_complete(sbr, sbr.done)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
