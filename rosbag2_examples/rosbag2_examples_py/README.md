# rosbag2_examples_py

Small Python programs that write and read ROS 2 bags with the [rosbag2_py](https://docs.ros.org/en/rolling/p/rosbag2_py/) API:

- `simple_bag_recorder`: records `/chatter` into `my_bag`.
- `simple_bag_reader`: publishes the `/chatter` messages of a bag.
- `data_generator_node`: a node that writes a counter to `timed_synthetic_bag` once a second.
- `data_generator_executable`: a script that writes 100 messages to `big_synthetic_bag`.
- `compressed_bag_recorder`: records `/chatter` with zstd compression.
- `rosbag2csv`: converts the messages of a bag into a CSV file.

For example, record what the `demo_nodes_py` talker publishes, each command in its own terminal:

```bash
ros2 run rosbag2_examples_py simple_bag_recorder
```

```bash
ros2 run demo_nodes_py talker
```

The documentation explains how to run each example and how its code works:
https://docs.ros.org/en/rolling/p/rosbag2_examples_py/

The same examples in C++ are in [rosbag2_examples_cpp](https://docs.ros.org/en/rolling/p/rosbag2_examples_cpp/).
