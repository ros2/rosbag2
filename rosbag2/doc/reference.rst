Reference
=========

Components
----------

The components are in the ``librosbag2_nodes`` library and registered with ``rclcpp_components``.

``rosbag2::Recorder``
   Records ROS data into a bag.
   Default node name: ``rosbag2_recorder``.
   It subclasses ``rosbag2_transport::Recorder``, and starts recording when it is created.

``rosbag2::Player``
   Plays back ROS data from a bag.
   Default node name: ``rosbag2_player``.
   It subclasses ``rosbag2_transport::Player``, and starts playing when it is created.

Both take all their settings from node parameters (``storage.*``, ``record.*`` and
``play.*``), and offer services to control them, such as ``~/pause``, ``~/resume`` and
``~/stop``.
The recorder throws ``std::invalid_argument`` when it's created if no parameter selects
anything to record.
Unknown ``storage.*``, ``record.*`` and ``play.*`` parameters are ignored with a warning.
Both are documented in
`rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`_.

The ``rosbag2_transport::Recorder`` and ``rosbag2_transport::Player`` components, and the
``recorder`` and ``player`` executables of ``rosbag2_transport``, are deprecated.
Use the ones of this package instead.

Executables
-----------

``ros2 run rosbag2 recorder [--ros-args ...]``
   Runs a ``rosbag2::Recorder`` node.

``ros2 run rosbag2 player [--ros-args ...]``
   Runs a ``rosbag2::Player`` node.

Each executable creates its node with the default node name, and spins it in a single-threaded
executor until ``Ctrl+C`` (SIGINT) or SIGTERM.
The node is then destroyed before ROS is shut down, so the recorder writes the rest of the
messages and closes the bag.
On Windows, a ``Ctrl+Break`` event is handled like ``Ctrl+C``.

Give the parameters with ``--ros-args -p name:=value`` or ``--ros-args --params-file file.yaml``,
and rename the node with ``--ros-args -r __node:=name``.
The player node keeps running after the bag ends, until it is stopped.

C++ API
-------

``#include "rosbag2/composable_recorder.hpp"``
   The ``rosbag2::Recorder`` class.

``#include "rosbag2/composable_player.hpp"``
   The ``rosbag2::Player`` class.

Each class has two constructors: one that takes only ``rclcpp::NodeOptions`` and uses the default
node name, and one that takes a node name and ``rclcpp::NodeOptions``.

To use them, link with the ``rosbag2::rosbag2_nodes`` CMake target:

.. code-block:: cmake

   find_package(rosbag2 REQUIRED)
   target_link_libraries(my_target PRIVATE rosbag2::rosbag2_nodes)

Installed packages
------------------

Besides ``rosbag2_transport``, which the components are built on, ``rosbag2`` installs:

``ros2bag``
   The ``ros2 bag`` command line tool.

``rosbag2_cpp`` and ``rosbag2_py``
   Reading and writing bags from C++ and Python.

``rosbag2_storage``
   The storage plugin interface and the common types.

``rosbag2_storage_default_plugins``
   The default storage plugins: ``rosbag2_storage_mcap`` and ``rosbag2_storage_sqlite3``.

``rosbag2_compression`` and ``rosbag2_compression_zstd``
   Compression of bags, with the ``zstd`` compressor.
