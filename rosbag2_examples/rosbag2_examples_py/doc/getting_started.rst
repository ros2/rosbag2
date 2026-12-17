Getting started
===============

``rosbag2_examples_py`` is a set of small Python programs that write and read ROS 2 bags with the
`rosbag2_py <https://docs.ros.org/en/rolling/p/rosbag2_py/>`_ API.
Each one shows one way of using the API, and they are short enough to copy into your own package.
This page runs the first two examples, a recorder and a reader, from start to end.
:doc:`the_examples` explains every example and its code.

The same examples written in C++ are in
`rosbag2_examples_cpp <https://docs.ros.org/en/rolling/p/rosbag2_examples_cpp/>`_.

The examples
------------

.. image:: images/examples.png
   :alt: The examples, the bags they write and the programs that read them.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Executable
     - What it does
   * - ``simple_bag_recorder``
     - Subscribes to ``/chatter`` and writes each message to ``my_bag``.
   * - ``simple_bag_reader``
     - Reads a bag and publishes its ``/chatter`` messages on ``/chatter``.
   * - ``data_generator_node``
     - A node that writes a counter to ``timed_synthetic_bag`` once a second.
   * - ``data_generator_executable``
     - A plain script that writes 100 messages to ``big_synthetic_bag`` at once.
   * - ``compressed_bag_recorder``
     - Like ``simple_bag_recorder``, but compresses each message with zstd.
   * - ``rosbag2csv``
     - Converts the messages of a bag into a CSV file.

The recorders and generators write their bag in the current directory and stop with an error if a
bag with that name is already there, so run them in an empty directory:

.. code-block:: bash

   mkdir -p ~/bags
   cd ~/bags

Record a bag from a node
------------------------

``simple_bag_recorder`` records the messages that arrive on ``/chatter``.
The ``talker`` from ``demo_nodes_py`` publishes one every second.

In a first terminal, start the recorder:

.. code-block:: bash

   ros2 run rosbag2_examples_py simple_bag_recorder

.. code-block:: text

   [INFO] [1797527655.993628457] [rosbag2_storage]: Opened database 'my_bag/0_my_bag_2026_12_17-18_14_15.db3' for READ_WRITE.

In a second terminal, start the talker:

.. code-block:: bash

   ros2 run demo_nodes_py talker

.. code-block:: text

   [INFO] [1797527658.942879134] [talker]: Publishing: "Hello World: 0"
   [INFO] [1797527659.938316495] [talker]: Publishing: "Hello World: 1"
   [INFO] [1797527660.938290178] [talker]: Publishing: "Hello World: 2"
   [INFO] [1797527661.938190857] [talker]: Publishing: "Hello World: 3"
   [INFO] [1797527662.938370954] [talker]: Publishing: "Hello World: 4"

After a few messages, stop the talker with :kbd:`Ctrl+C`, and then the recorder.
The recorder writes ``metadata.yaml`` when it closes the bag, so ``ros2 bag info`` can read it:

.. code-block:: bash

   ros2 bag info my_bag

.. code-block:: text

   Files:             0_my_bag_2026_12_17-18_14_15.db3
   Bag size:          28.8 KiB
   Storage id:        sqlite3
   ROS Distro:        rolling
   Duration:          3.995365518s
   Start:             Dec 17 2026 18:14:18.943379553 (1797527658.943379553)
   End:               Dec 17 2026 18:14:22.938745071 (1797527662.938745071)
   Messages:          5
   Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 5 | Serialization Format: cdr
   Services:          0
   Service information:
   Actions:           0
   Action information:

The bag uses the ``sqlite3`` storage plugin, because the recorder asks for it.

Read the bag back
-----------------

``simple_bag_reader`` opens the bag given as its argument and publishes one ``/chatter`` message
every 100 ms.

In a first terminal, print what arrives on ``/chatter``:

.. code-block:: bash

   ros2 topic echo /chatter std_msgs/msg/String

In a second terminal, from the directory with ``my_bag``, start the reader:

.. code-block:: bash

   ros2 run rosbag2_examples_py simple_bag_reader my_bag

.. code-block:: text

   [INFO] [1797527667.407215354] [rosbag2_storage]: Opened database 'my_bag/0_my_bag_2026_12_17-18_14_15.db3' for READ_ONLY.
   [INFO] [1797527667.520226764] [simple_bag_reader]: Publish serialized data to /chatter
   [INFO] [1797527667.616032521] [simple_bag_reader]: Publish serialized data to /chatter
   [INFO] [1797527667.715532539] [simple_bag_reader]: Publish serialized data to /chatter
   [INFO] [1797527667.815668916] [simple_bag_reader]: Publish serialized data to /chatter
   [INFO] [1797527667.915592404] [simple_bag_reader]: Publish serialized data to /chatter
   [INFO] [1797527668.015471063] [simple_bag_reader]: No more messages, stopping.

The first terminal shows the messages:

.. code-block:: text

   data: 'Hello World: 0'
   ---
   data: 'Hello World: 1'
   ---
   data: 'Hello World: 2'
   ---
   data: 'Hello World: 3'
   ---
   data: 'Hello World: 4'
   ---

The reader publishes its first message 100 ms after it starts, so if ``ros2 topic echo`` hasn't
discovered it yet, the first message can be missed.
When the reader has published every message it stops by itself.

Use an example in your own package
----------------------------------

The examples are meant to be copied.
For example, to use ``simple_bag_recorder`` in a new ``ament_python`` package in a workspace
``~/ws``:

.. code-block:: bash

   cd ~/ws/src
   ros2 pkg create my_bag_tools --build-type ament_python --license Apache-2.0 --dependencies rclpy rosbag2_py std_msgs

Copy ``simple_bag_recorder.py`` from the
`rosbag2 repository <https://github.com/ros2/rosbag2/tree/rolling/rosbag2_examples/rosbag2_examples_py/rosbag2_examples_py>`_
into ``my_bag_tools/my_bag_tools/``, and add an entry point for it in ``my_bag_tools/setup.py``:

.. code-block:: python

   entry_points={
       'console_scripts': [
           'simple_bag_recorder = my_bag_tools.simple_bag_recorder:main',
       ],
   },

Then build the package and run the recorder from it:

.. code-block:: bash

   cd ~/ws
   colcon build --packages-select my_bag_tools
   source install/setup.bash
   ros2 run my_bag_tools simple_bag_recorder

.. code-block:: text

   [INFO] [1797518310.769217057] [rosbag2_storage]: Opened database 'my_bag/0_my_bag_2026_12_17-15_38_30.db3' for READ_WRITE.

``rosbag2_py`` doesn't depend on the storage and compression plugins, so a package that writes
bags should also have ``<exec_depend>`` entries in its ``package.xml`` for the plugins it uses:
``rosbag2_storage_default_plugins`` (``sqlite3`` and ``mcap``) and, for
``compressed_bag_recorder``, ``rosbag2_compression_zstd``.
The data generators also need ``example_interfaces``, and ``rosbag2csv`` needs
``rosidl_runtime_py``.

Where to go next
----------------

- :doc:`the_examples`: every example, how to run it and how its code works.
- `rosbag2_py <https://docs.ros.org/en/rolling/p/rosbag2_py/>`_: the API that the examples use.
- `ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`_: ``ros2 bag record``, ``play`` and
  ``info``.
- The ROS 2 tutorials
  `Recording a bag from a node (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Recording-A-Bag-From-Your-Own-Node-Py.html>`_
  and
  `Reading from a bag file (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Reading-From-A-Bag-File-Python.html>`_,
  which are built around these examples.
