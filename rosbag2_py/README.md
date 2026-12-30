# rosbag2_py

Python API for rosbag2: write and read bags, record and play topics, and convert, inspect and
repair bags from Python.

```python
import rosbag2_py

reader = rosbag2_py.SequentialReader()
reader.open_uri('my_bag')
while reader.has_next():
    topic, data, recv_timestamp, send_timestamp = reader.read_next_ext()
```

See the [documentation](https://docs.ros.org/en/rolling/p/rosbag2_py/) for the user guide,
tutorials and API reference.

## Regenerating Python stub files (.pyi)

Python stub files allow to supply type-hinting information for binary Python modules (e.g. pybind-based).

In rosbag2_py stub files are generated with utility called `stubgen`.

To regenerate stub files
```
cd <workspace>
colcon build --packages-up-to rosbag2_py
source install/setup.sh
# Make sure rosbag2_py can be imported
python3 -c 'import rosbag2_py'

# Ubuntu 24.04
sudo apt update && sudo apt install mypy

# Older Ubuntu
# pip3 install -U mypy==1.9

cd <rosbag2 git repo>
stubgen -p rosbag2_py -o rosbag2_py
```
