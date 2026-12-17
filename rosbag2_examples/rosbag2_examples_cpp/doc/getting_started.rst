Getting started
===============

``rosbag2_examples_cpp`` is a set of six small programs that use the rosbag2 C++ API.
Each one does one thing, so you can run it, look at the bag it writes, and copy the code into your
own package.

This page explains how to build and run them.
:doc:`running_the_examples` goes through each program: what it shows, how to run it, what it prints and
the important lines of its code.

The API itself is explained in the `rosbag2_cpp documentation
<https://docs.ros.org/en/rolling/p/rosbag2_cpp/>`__.
The same examples written in Python are in `rosbag2_examples_py
<https://docs.ros.org/en/rolling/p/rosbag2_examples_py/>`__.

The examples
------------

.. image:: images/examples.png
   :alt: The talker feeds simple_bag_recorder and compressed_bag_recorder, which write my_bag.
         data_generator_node and data_generator_executable write synthetic bags without any
         topic. simple_bag_reader reads my_bag and publishes chatter.
         compressed_bag_rewriter turns input_bag into a compressed output_bag.

``simple_bag_recorder``
   Subscribes to ``chatter`` and writes every message it receives to ``my_bag``.
   See :ref:`simple-bag-recorder`.

``compressed_bag_recorder``
   Same as ``simple_bag_recorder``, but the bag file is compressed with zstd when it is closed.
   See :ref:`compressed-bag-recorder`.

``data_generator_node``
   A node that writes a counter to ``timed_synthetic_bag`` once per second, without publishing
   anything.
   See :ref:`data-generator-node`.

``data_generator_executable``
   A plain program, with no node, that writes 100 messages with timestamps one second apart to
   ``big_synthetic_bag`` in one go.
   See :ref:`data-generator-executable`.

``simple_bag_reader``
   Reads the ``/chatter`` messages of a bag, such as the one written by ``simple_bag_recorder``
   or by ``ros2 bag record``, publishes them on ``chatter`` again, one every 100 ms, and exits.
   See :ref:`simple-bag-reader`.

``compressed_bag_rewriter``
   Copies ``input_bag`` to ``output_bag``, compressing every message with zstd.
   See :ref:`compressed-bag-rewriter`.

All of them write or read bags in the **current directory**, with fixed names.
Run them from an empty directory.

Building the examples
---------------------

The package is part of the rosbag2 repository, so a ROS 2 workspace built from source already
has it.
Check that the executables are there:

.. code-block:: console

   $ ros2 pkg executables rosbag2_examples_cpp
   rosbag2_examples_cpp compressed_bag_recorder
   rosbag2_examples_cpp compressed_bag_rewriter
   rosbag2_examples_cpp data_generator_executable
   rosbag2_examples_cpp data_generator_node
   rosbag2_examples_cpp simple_bag_reader
   rosbag2_examples_cpp simple_bag_recorder

To build them from source, put the ``rosbag2`` repository in your workspace and build only this
package:

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select rosbag2_examples_cpp
   $ source install/setup.bash

The programs use ``example_interfaces`` messages, so the talker and listener in the examples
come from ``demo_nodes_py``, which publishes ``example_interfaces/msg/String`` on ``chatter``.

Your first bag
--------------

Make an empty directory and start ``simple_bag_recorder`` in it:

.. code-block:: console

   $ mkdir -p ~/bags && cd ~/bags
   $ ros2 run rosbag2_examples_cpp simple_bag_recorder

The recorder prints nothing.
In a second terminal, start a talker:

.. code-block:: console

   $ ros2 run demo_nodes_py talker
   [INFO] [<time>] [talker]: Publishing: "Hello World: 0"
   [INFO] [<time>] [talker]: Publishing: "Hello World: 1"
   [INFO] [<time>] [talker]: Publishing: "Hello World: 2"
   [INFO] [<time>] [talker]: Publishing: "Hello World: 3"

After a few seconds, press :kbd:`Ctrl+C` in the talker's terminal, and then in the recorder's
terminal.
The bag is closed when the recorder exits.
It is a directory with the data file and its ``metadata.yaml``:

.. code-block:: console

   $ ls my_bag
   0_my_bag_2026_12_17-17_43_17.mcap
   metadata.yaml
   $ ros2 bag info my_bag
   Files:             0_my_bag_2026_12_17-17_43_17.mcap
   Bag size:          3.7 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          2.996232419s
   Start:             Dec 17 2026 17:43:21.077914035 (1797525801.077914035)
   End:               Dec 17 2026 17:43:24.074146454 (1797525804.074146454)
   Messages:          4
   Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 4 | Serialization Format: cdr
   Services:          0
   Service information: 
   Actions:           0
   Action information: 

To check what is inside, start a listener in one terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

and play the bag in another one:

.. code-block:: console

   $ cd ~/bags
   $ ros2 bag play my_bag

The listener prints the recorded messages:

.. code-block:: text

   [INFO] [<time>] [listener]: I heard: [Hello World: 1]
   [INFO] [<time>] [listener]: I heard: [Hello World: 2]
   [INFO] [<time>] [listener]: I heard: [Hello World: 3]

``ros2 bag play``, ``ros2 bag info`` and the other commands are explained in the `ros2bag
documentation <https://docs.ros.org/en/rolling/p/ros2bag/>`__.

Running an example twice
------------------------

The examples never overwrite a bag.
Running one again in the same directory stops it with an exception:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp data_generator_executable
   terminate called after throwing an instance of 'std::runtime_error'
     what():  Bag directory already exists (big_synthetic_bag), can't overwrite existing bag
   [ros2run]: Aborted

Remove the old bag first (``rm -r big_synthetic_bag``), or run the example in another directory.

Using an example in your own package
------------------------------------

The examples are meant to be copied.
For example, to build ``simple_bag_recorder`` in a package of your own, create the package with
the same dependencies:

.. code-block:: console

   $ cd ~/ws/src
   $ ros2 pkg create my_bag_tools --build-type ament_cmake --license Apache-2.0 --dependencies rclcpp rosbag2_cpp example_interfaces

Copy ``src/simple_bag_recorder.cpp`` from this package to ``my_bag_tools/src/``.
Then add the executable to ``my_bag_tools/CMakeLists.txt``, after the ``find_package()`` lines:

.. code-block:: cmake

   add_executable(simple_bag_recorder src/simple_bag_recorder.cpp)
   target_link_libraries(simple_bag_recorder
     rclcpp::rclcpp
     rosbag2_cpp::rosbag2_cpp
     example_interfaces::example_interfaces
   )

   install(TARGETS
     simple_bag_recorder
     DESTINATION lib/${PROJECT_NAME}
   )

The package created by ``ros2 pkg create`` already depends on ``rclcpp``, ``rosbag2_cpp`` and
``example_interfaces`` in its ``package.xml``.
Build it and run it like the original:

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select my_bag_tools
   $ source install/setup.bash
   $ ros2 run my_bag_tools simple_bag_recorder

The compression examples also need ``rosbag2_compression``, and ``simple_bag_reader`` and
``compressed_bag_rewriter`` need ``rosbag2_transport``: add them to ``--dependencies`` and to
``target_link_libraries()``, as in this package's ``CMakeLists.txt``.

Where to go next
----------------

- :doc:`running_the_examples` explains each program.
- The `rosbag2_cpp documentation <https://docs.ros.org/en/rolling/p/rosbag2_cpp/>`__ covers the
  ``Writer`` and ``Reader`` API: storage options, filters, splitting, metadata.
- `rosbag2_compression <https://docs.ros.org/en/rolling/p/rosbag2_compression/>`__ explains the
  compression modes used by ``compressed_bag_recorder`` and ``compressed_bag_rewriter``.
- `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`__ explains the
  recorder and player classes, and ``bag_rewrite()``.
- The ROS 2 tutorials `Recording a bag from a node (C++)
  <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Recording-A-Bag-From-Your-Own-Node-CPP.html>`__
  and `Reading from a bag file (C++)
  <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Reading-From-A-Bag-File-CPP.html>`__
  write programs like these step by step.
