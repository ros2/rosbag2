Getting started
===============

``rosbag2`` is the package to install to get the whole rosbag2 tool set.
It also provides the ``rosbag2::Recorder`` and ``rosbag2::Player`` composable nodes, and the
``recorder`` and ``player`` executables that run them.

.. image:: images/package.png
   :alt: The rosbag2 package: the recorder and player executables run the rosbag2::Recorder and
         rosbag2::Player components of librosbag2_nodes, which subclass rosbag2_transport.
         ros2bag, rosbag2_py, rosbag2_cpp, rosbag2_storage, rosbag2_compression with zstd and the
         default storage plugins are installed with it.

What you get
------------

Installing ``rosbag2`` installs:

* ``ros2bag``, the ``ros2 bag`` command line tool.
* The libraries to read and write bags from C++ (``rosbag2_cpp``) and Python (``rosbag2_py``).
* The default storage plugins, MCAP and SQLite, and the ``zstd`` compression plugin:

  .. code-block:: console

     $ ros2 bag list storage
     sqlite3
     mcap
     $ ros2 bag list compressor
     zstd

* The ``rosbag2::Recorder`` and ``rosbag2::Player`` components:

  .. code-block:: console

     $ ros2 component types
     ...
     rosbag2
       rosbag2::Player
       rosbag2::Recorder
     ...

* The ``recorder`` and ``player`` executables, which run one of those components on its own.

Most people use ``ros2 bag``, which is documented in
`ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`_.
This page is about the components and the executables, which are useful when the recorder or the
player has to be started like any other node: configured with parameters, started from a launch
file, or loaded next to other components in one process.

Their settings are node parameters, documented in
`rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`_, which also describes
the services to control them.

Record with the recorder executable
-----------------------------------

Write the settings in a parameter file, ``recorder.yaml``.
The top-level key is the node name, which is ``rosbag2_recorder`` by default:

.. code-block:: yaml

   rosbag2_recorder:
     ros__parameters:
       record:
         topics: ["/chatter"]
       storage:
         uri: "chatter_bag"

Start a talker in a terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

And the recorder in another terminal:

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args --params-file recorder.yaml
   [INFO] [1797518589.014779177] [rosbag2_recorder]: Press SPACE for pausing/resuming
   [INFO] [1797518589.014817684] [rosbag2_recorder]: Event publisher thread: Started
   [INFO] [1797518589.016940223] [rosbag2_recorder]: Starting recording to 'chatter_bag'
   [INFO] [1797518589.017908470] [rosbag2_recorder]: Listening for topics...
   [INFO] [1797518589.017924255] [rosbag2_recorder]: Recording...
   [INFO] [1797518589.017931809] [rosbag2_recorder]: Topics discovery started.
   [INFO] [1797518589.123102289] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [INFO] [1797518589.123159162] [rosbag2_recorder]: All requested topics are subscribed. Stopping discovery...
   [INFO] [1797518589.123169195] [rosbag2_recorder]: Topics discovery stopped.

The recorder is a normal node:

.. code-block:: console

   $ ros2 node list
   /rosbag2_recorder
   /talker

Press ``Ctrl+C`` in the recorder terminal to stop it.
It writes the rest of the messages and closes the bag:

.. code-block:: console

   [INFO] [1797518595.685614248] [rosbag2_cpp]: Writing remaining messages from cache to the bag. It may take a while
   [INFO] [1797518595.686586876] [rosbag2_recorder]: Recording stopped

.. code-block:: console

   $ ros2 bag info chatter_bag
   ...
   Duration:          5.996236632s
   ...
   Messages:          7
   Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 7 | Serialization Format: cdr
   ...

The recorder needs at least one topic selection parameter, such as ``record.topics``,
``record.all_topics`` or ``record.regex``.
Without one, it doesn't start:

.. code-block:: text

   terminate called after throwing an instance of 'std::invalid_argument'
     what():  Nothing to record: set at least one of the record.all_topics, record.all_services, record.all_actions, record.topics, record.topic_types, record.services, record.actions or record.regex parameters.

A ``record.*`` or ``storage.*`` parameter that the recorder doesn't know, for example a typo,
is ignored with a warning:

.. code-block:: text

   [WARN] [...] [rosbag2_recorder]: Ignoring unknown parameter 'record.all'.

Play with the player executable
-------------------------------

The player is configured the same way, with ``rosbag2_player`` as the default node name.
``player.yaml`` plays the bag at twice the recorded speed:

.. code-block:: yaml

   rosbag2_player:
     ros__parameters:
       play:
         rate: 2.0
       storage:
         uri: "chatter_bag"

Start a listener in a terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

And the player in another terminal:

.. code-block:: console

   $ ros2 run rosbag2 player --ros-args --params-file player.yaml
   [INFO] [1797518601.071771987] [rosbag2_player]: Set rate to 2
   [INFO] [1797518601.076430448] [rosbag2_player]: Press SPACE for Pause/Resume
   ...

The listener gets the messages every 0.5 seconds, instead of every second:

.. code-block:: console

   [INFO] [1797518601.181833685] [listener]: I heard: [Hello World: 0]
   [INFO] [1797518601.676041351] [listener]: I heard: [Hello World: 1]
   [INFO] [1797518602.176141399] [listener]: I heard: [Hello World: 2]
   ...

When the bag ends, the player node keeps running, so it can still be controlled with its services.
Press ``Ctrl+C`` to stop it.

Load the components into a container
------------------------------------

The components can be loaded into a running component container.
Start a container in a terminal:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

And load a player into it from another terminal, giving the parameters with ``-p``:

.. code-block:: console

   $ ros2 component load /ComponentManager rosbag2 rosbag2::Player -p storage.uri:=chatter_bag -p play.loop:=true
   Loaded component 1 into '/ComponentManager' container node as '/rosbag2_player'

The same can be done from a launch file.
This one loads the player with the parameters of ``player.yaml``, with intra-process
communication enabled, so it can publish to other components in the same container without
copying the messages.
Change the top-level key of ``player.yaml`` to ``player``, the node name used here:

.. code-block:: python

   import launch
   import launch_ros.actions
   import launch_ros.descriptions


   def generate_launch_description():
       return launch.LaunchDescription([
           launch_ros.actions.ComposableNodeContainer(
               name='bag_container',
               namespace='',
               package='rclcpp_components',
               executable='component_container',
               composable_node_descriptions=[
                   launch_ros.descriptions.ComposableNode(
                       package='rosbag2',
                       plugin='rosbag2::Player',
                       name='player',
                       parameters=['player.yaml'],
                       extra_arguments=[{'use_intra_process_comms': True}],
                   ),
               ],
               output='screen',
           ),
       ])

.. code-block:: console

   $ ros2 param get /player play.rate
   Double value is: 2.0

Record from your own process
----------------------------

The components can also be created in your own C++ program, for example to record topics of nodes
in the same process.
This program creates a talker and a recorder, and records ``/chatter`` into ``in_process_bag``.
The recorder starts recording as soon as it is created, with the settings given as parameter
overrides:

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <string>
   #include <vector>

   #include "rclcpp/rclcpp.hpp"
   #include "rosbag2/composable_recorder.hpp"
   #include "std_msgs/msg/string.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);

     // A talker and the recorder in the same process, with intra-process communication.
     auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
     auto talker = std::make_shared<rclcpp::Node>("talker", options);
     auto publisher = talker->create_publisher<std_msgs::msg::String>("chatter", 10);
     int count = 0;
     auto timer = talker->create_wall_timer(
       500ms, [&]() {
         std_msgs::msg::String msg;
         msg.data = "Hello " + std::to_string(count++);
         publisher->publish(msg);
       });

     // The recorder reads its settings from node parameters, here given in code.
     auto recorder_options = rclcpp::NodeOptions(options).parameter_overrides({
       {"storage.uri", "in_process_bag"},
       {"record.topics", std::vector<std::string>{"/chatter"}},
     });
     auto recorder = std::make_shared<rosbag2::Recorder>("my_recorder", recorder_options);

     rclcpp::executors::SingleThreadedExecutor executor;
     executor.add_node(talker);
     executor.add_node(recorder);
     executor.spin();

     executor.remove_node(recorder);
     executor.remove_node(talker);
     // Destroy the recorder before shutdown so it closes the bag.
     recorder.reset();
     rclcpp::shutdown();
     return 0;
   }

Link it with the ``rosbag2::rosbag2_nodes`` target in ``CMakeLists.txt``:

.. code-block:: cmake

   find_package(rclcpp REQUIRED)
   find_package(rosbag2 REQUIRED)
   find_package(std_msgs REQUIRED)

   add_executable(record_in_process src/record_in_process.cpp)
   target_link_libraries(record_in_process PRIVATE
     rclcpp::rclcpp
     rosbag2::rosbag2_nodes
     ${std_msgs_TARGETS}
   )

And add ``rclcpp``, ``rosbag2`` and ``std_msgs`` as ``<depend>`` in ``package.xml``.
After building the package, run it and stop it with ``Ctrl+C``:

.. code-block:: console

   $ ros2 run bag_composition record_in_process
   [INFO] [1797518571.455225499] [my_recorder]: Starting recording to 'in_process_bag'
   [INFO] [1797518571.456737328] [my_recorder]: Subscribed to topic '/chatter'
   ...
   ^C
   [INFO] [1797518575.960170393] [my_recorder]: Recording stopped
   $ ros2 bag info in_process_bag
   ...
   Messages:          9
   Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 9 | Serialization Format: cdr
   ...

To start recording later instead, use the ``rosbag2_transport::Recorder`` constructor that takes
a ``start_recording`` argument, and call ``record()`` when ready.

Where to go next
----------------

* `ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`_: the ``ros2 bag`` command line tool.
* `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`_: every node
  parameter, and the services to control the recorder and the player.
* `rosbag2_cpp <https://docs.ros.org/en/rolling/p/rosbag2_cpp/>`_ and
  `rosbag2_py <https://docs.ros.org/en/rolling/p/rosbag2_py/>`_: reading and writing bags from
  code.
* `rosbag2_storage_mcap <https://docs.ros.org/en/rolling/p/rosbag2_storage_mcap/>`_ and
  `rosbag2_storage_sqlite3 <https://docs.ros.org/en/rolling/p/rosbag2_storage_sqlite3/>`_: the
  storage plugins and their settings.
* `rosbag2_compression <https://docs.ros.org/en/rolling/p/rosbag2_compression/>`_: compressed
  bags.
* The :doc:`reference` of this package.
