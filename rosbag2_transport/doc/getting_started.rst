Getting started
===============

``rosbag2_transport`` is the layer of rosbag2 that talks to ROS.
It has two classes, and both are ROS nodes:

* The **Recorder** subscribes to topics, services and actions, and writes what it receives to a
  bag with a ``rosbag2_cpp::Writer``.
* The **Player** reads a bag with a ``rosbag2_cpp::Reader`` and publishes the messages again,
  with the same timing.

.. image:: images/overview.png
   :alt: The Recorder subscribes to ROS topics and writes to the bag through rosbag2_cpp::Writer.
         The Player reads the bag through rosbag2_cpp::Reader and publishes the messages.

You can use them in three ways:

* With ``ros2 bag record`` and ``ros2 bag play``.
  The command line tool creates a Recorder or a Player for you; see the
  `ros2bag documentation <https://docs.ros.org/en/rolling/p/ros2bag/>`_.
* As the ``rosbag2::Recorder`` and ``rosbag2::Player`` nodes of the ``rosbag2`` package,
  configured with ROS parameters.
  You can load them into a component container, start them from a launch file, or run them on
  their own with ``ros2 run rosbag2 recorder`` and ``ros2 run rosbag2 player``.
  This is the way to record or play from your own launch files, next to your other nodes.
* From your own C++ code, with the classes of this package.

This page shows the last two.
The ``rosbag2_transport::Recorder`` and ``rosbag2_transport::Player`` components still exist, but
they are deprecated: use ``rosbag2::Recorder`` and ``rosbag2::Player``, which take the same
parameters.

The examples use the ``talker`` and ``listener`` nodes of ``demo_nodes_py``.
Start each command in its own terminal, with ROS 2 sourced.

Record with the Recorder node
-----------------------------

In a first terminal, start a talker:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

In a second terminal, start an empty component container:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

In a third terminal, load a Recorder into the container.
``record.topics`` selects the topics to record, and ``storage.uri`` is the bag to write, relative
to the directory where the container runs:

.. code-block:: console

   $ ros2 component load /ComponentManager rosbag2 rosbag2::Recorder -p record.topics:="['/chatter']" -p storage.uri:=my_bag
   Loaded component 1 into '/ComponentManager' container node as '/rosbag2_recorder'

The container shows that the recorder started (excerpt):

.. code-block:: text

   [INFO] [1797505753.298641301] [rosbag2_recorder]: Starting recording to 'my_bag'
   [INFO] [1797505753.306508913] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [INFO] [1797505753.306585577] [rosbag2_recorder]: Listening for topics...
   [INFO] [1797505753.306592476] [rosbag2_recorder]: Recording...

The recorder writes until it is destroyed.
After a few seconds, unload it to close the bag:

.. code-block:: console

   $ ros2 component list
   /ComponentManager
     1  /rosbag2_recorder
   $ ros2 component unload /ComponentManager 1
   Unloaded component 1 from '/ComponentManager' container node

The container prints:

.. code-block:: text

   [INFO] [1797505758.938753650] [rosbag2_cpp]: Writing remaining messages from cache to the bag. It may take a while
   [INFO] [1797505758.939469002] [rosbag2_recorder]: Recording stopped

The bag is ready.
Look at it with ``ros2 bag info``, in the directory where the container runs:

.. code-block:: console

   $ ros2 bag info my_bag

   Files:             0_my_bag_2026_12_17-12_09_13.mcap
   Bag size:          5.6 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          4.999944576s
   Start:             Dec 17 2026 12:09:13.827191354 (1797505753.827191354)
   End:               Dec 17 2026 12:09:18.827135930 (1797505758.827135930)
   Messages:          6
   Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 6 | Serialization Format: cdr
   Services:          0
   Service information:
   Actions:           0
   Action information:

Stop the talker and the container with :kbd:`Ctrl+C`.

Play it back with the Player node
---------------------------------

In the first terminal, start a listener:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

In the second terminal, start the container again, in the same directory as before:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

In the third terminal, load a Player that reads ``my_bag``:

.. code-block:: console

   $ ros2 component load /ComponentManager rosbag2 rosbag2::Player -p storage.uri:=my_bag
   Loaded component 1 into '/ComponentManager' container node as '/rosbag2_player'

The player starts right away, and the listener receives the recorded messages, one per second as
they were recorded:

.. code-block:: text

   [INFO] [1797505805.973035615] [listener]: I heard: [Hello World: 3]
   [INFO] [1797505806.971735479] [listener]: I heard: [Hello World: 4]
   [INFO] [1797505807.969605973] [listener]: I heard: [Hello World: 5]
   [INFO] [1797505808.969492257] [listener]: I heard: [Hello World: 6]
   [INFO] [1797505809.969703822] [listener]: I heard: [Hello World: 7]
   [INFO] [1797505810.969310068] [listener]: I heard: [Hello World: 8]

The container also shows a progress bar and the keyboard controls of the player.
Inside a container they are not useful, so the next examples turn them off with
``play.progress_bar_update_rate: 0`` and ``play.disable_keyboard_controls: true``.

Use a launch file and a parameter file
--------------------------------------

To record or play next to your other nodes, put the node in a launch file and its parameters in a
YAML file.
The parameters are grouped by prefix: ``record.*`` and ``play.*`` for the recorder and the player,
and ``storage.*`` for the bag.
All of them are listed in the :doc:`reference`.

``recorder.yaml``:

.. code-block:: yaml

   rosbag2_recorder:
     ros__parameters:
       record:
         topics: ["/chatter"]
         disable_keyboard_controls: true
       storage:
         uri: "chatter_bag"
         storage_id: "mcap"

``record.launch.py`` starts a container with a ``rosbag2::Recorder`` that reads
``recorder.yaml``, next to the launch file:

.. code-block:: python

   import os

   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       return LaunchDescription([
           ComposableNodeContainer(
               name='recorder_container',
               namespace='',
               package='rclcpp_components',
               executable='component_container',
               composable_node_descriptions=[
                   ComposableNode(
                       package='rosbag2',
                       plugin='rosbag2::Recorder',
                       name='rosbag2_recorder',
                       parameters=[os.path.join(os.path.dirname(__file__), 'recorder.yaml')],
                   ),
               ],
               output='screen',
           ),
       ])

With a talker running in another terminal, start it, and stop it with :kbd:`Ctrl+C` after a few
seconds (excerpt):

.. code-block:: console

   $ ros2 launch record.launch.py
   [INFO] [component_container-1]: process started with pid [1000622]
   [component_container-1] [INFO] [1797505852.707804578] [rosbag2_recorder]: Starting recording to 'chatter_bag'
   [component_container-1] [INFO] [1797505852.711290556] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [component_container-1] [INFO] [1797505852.711379844] [rosbag2_recorder]: Listening for topics...
   [component_container-1] [INFO] [1797505852.711386073] [rosbag2_recorder]: Recording...
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/rosbag2_recorder' in container '/recorder_container'
   ^C
   [component_container-1] [INFO] [1797505858.179487955] [rosbag2_cpp]: Writing remaining messages from cache to the bag. It may take a while
   [component_container-1] [INFO] [1797505858.180408008] [rosbag2_recorder]: Recording stopped

   $ ros2 bag info chatter_bag | grep -E "Messages|Topic information"
   Messages:          5
   Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 5 | Serialization Format: cdr

Playing works the same way.
``player.yaml`` plays ``chatter_bag`` twice as fast:

.. code-block:: yaml

   rosbag2_player:
     ros__parameters:
       play:
         rate: 2.0
         disable_keyboard_controls: true
         progress_bar_update_rate: 0
       storage:
         uri: "chatter_bag"

``play.launch.py`` is ``record.launch.py`` with ``rosbag2::Player``, the name
``rosbag2_player`` and ``player.yaml``.
With a listener running in another terminal:

.. code-block:: console

   $ ros2 launch play.launch.py

The listener receives a message every half second:

.. code-block:: text

   [INFO] [1797505861.180062850] [listener]: I heard: [Hello World: 2]
   [INFO] [1797505861.676379291] [listener]: I heard: [Hello World: 3]
   [INFO] [1797505862.176329856] [listener]: I heard: [Hello World: 4]
   [INFO] [1797505862.676259537] [listener]: I heard: [Hello World: 5]
   [INFO] [1797505863.176272034] [listener]: I heard: [Hello World: 6]

The first messages of the bag are published before the listener has matched the player, so the
listener misses them.

Run the nodes without a container
---------------------------------

The ``rosbag2`` package also installs the two nodes as executables, ``recorder`` and ``player``.
They take the same parameters, so the same YAML file works.
Here ``-p`` changes the bag name (output excerpt):

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args --params-file recorder.yaml -p storage.uri:=standalone_bag
   [INFO] [1797505866.901279087] [rosbag2_recorder]: Starting recording to 'standalone_bag'
   [INFO] [1797505866.902393484] [rosbag2_recorder]: Listening for topics...
   [INFO] [1797505866.902412541] [rosbag2_recorder]: Recording...
   [INFO] [1797505866.902448394] [rosbag2_recorder]: Topics discovery started.
   [INFO] [1797505867.016908441] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [INFO] [1797505867.016947136] [rosbag2_recorder]: All requested topics are subscribed. Stopping discovery...
   [INFO] [1797505867.016950321] [rosbag2_recorder]: Topics discovery stopped.

:kbd:`Ctrl+C` stops the recording and closes the bag.

Record and play from C++
------------------------

In your own C++ code, create a ``rosbag2_transport::Recorder`` or ``rosbag2_transport::Player``
with option structures instead of parameters:

* ``rosbag2_storage::StorageOptions``: the bag (``uri``, ``storage_id``, splitting, cache).
* ``rosbag2_transport::RecordOptions``: what and how to record.
* ``rosbag2_transport::PlayOptions``: what and how to play.

The fields have the same names as the parameters, without the prefix.
Some defaults are different, though: for example, the parameter ``storage.max_cache_size`` is
100 MiB by default, while ``StorageOptions::max_cache_size`` is 0, which writes each message
right away.
``RecordOptions`` also has no default serialization format, so set it to ``cdr``.

Create a package that depends on ``rclcpp``, ``rosbag2_storage`` and ``rosbag2_transport``.
``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(transport_examples)

   find_package(ament_cmake REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(rosbag2_storage REQUIRED)
   find_package(rosbag2_transport REQUIRED)

   add_executable(record_chatter src/record_chatter.cpp)
   target_link_libraries(record_chatter
     rclcpp::rclcpp rosbag2_storage::rosbag2_storage rosbag2_transport::rosbag2_transport)

   add_executable(play_bag src/play_bag.cpp)
   target_link_libraries(play_bag
     rclcpp::rclcpp rosbag2_storage::rosbag2_storage rosbag2_transport::rosbag2_transport)

   install(TARGETS record_chatter play_bag DESTINATION lib/${PROJECT_NAME})

   ament_package()

``src/record_chatter.cpp`` records ``/chatter`` to ``cpp_bag`` until :kbd:`Ctrl+C`.
The recorder needs a writer, which ``ReaderWriterFactory`` creates from the record options:

.. code-block:: cpp

   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rosbag2_storage/storage_options.hpp"
   #include "rosbag2_transport/reader_writer_factory.hpp"
   #include "rosbag2_transport/record_options.hpp"
   #include "rosbag2_transport/recorder.hpp"

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);

     rosbag2_storage::StorageOptions storage_options;
     storage_options.uri = "cpp_bag";
     storage_options.storage_id = "mcap";

     rosbag2_transport::RecordOptions record_options;
     record_options.topics = {"/chatter"};
     record_options.input_serialization_format = "cdr";
     record_options.output_serialization_format = "cdr";
     record_options.disable_keyboard_controls = true;

     std::shared_ptr<rosbag2_cpp::Writer> writer =
       rosbag2_transport::ReaderWriterFactory::make_writer(record_options);
     auto recorder = std::make_shared<rosbag2_transport::Recorder>(
       writer, storage_options, record_options);
     recorder->record();

     // The recorder is a node: spin it so that it can discover topics and receive messages.
     rclcpp::spin(recorder);

     recorder->stop();
     rclcpp::shutdown();
     return 0;
   }

``src/play_bag.cpp`` plays ``cpp_bag`` at twice the speed and returns when the bag ends.
It also registers a callback that runs just before each message is published:

.. code-block:: cpp

   #include <memory>
   #include <thread>

   #include "rclcpp/rclcpp.hpp"
   #include "rosbag2_storage/storage_options.hpp"
   #include "rosbag2_transport/play_options.hpp"
   #include "rosbag2_transport/player.hpp"

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);

     rosbag2_storage::StorageOptions storage_options;
     storage_options.uri = "cpp_bag";

     rosbag2_transport::PlayOptions play_options;
     play_options.rate = 2.0;
     play_options.disable_keyboard_controls = true;

     auto player = std::make_shared<rosbag2_transport::Player>(storage_options, play_options);

     // Called for every message, just before the player publishes it.
     player->add_on_play_message_pre_callback(
       [&player](std::shared_ptr<rosbag2_storage::SerializedBagMessage> msg) {
         RCLCPP_INFO(
           player->get_logger(), "Publishing %zu bytes on %s",
           msg->serialized_data->buffer_length, msg->topic_name.c_str());
       });

     // Spin the player node in the background for its services and clock.
     rclcpp::executors::SingleThreadedExecutor executor;
     executor.add_node(player);
     std::thread spin_thread([&executor]() {executor.spin();});

     player->play();
     player->wait_for_playback_to_finish();

     executor.cancel();
     spin_thread.join();
     rclcpp::shutdown();
     return 0;
   }

Build the package, and with a talker running, record for a few seconds (output excerpt):

.. code-block:: console

   $ ros2 run transport_examples record_chatter
   [INFO] [1797505928.194302846] [rosbag2_recorder]: Starting recording to 'cpp_bag'
   [INFO] [1797505928.195303580] [rosbag2_recorder]: Listening for topics...
   [INFO] [1797505928.195323985] [rosbag2_recorder]: Recording...
   [INFO] [1797505928.195320061] [rosbag2_recorder]: Topics discovery started.
   [INFO] [1797505928.310791179] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [INFO] [1797505928.310832237] [rosbag2_recorder]: All requested topics are subscribed. Stopping discovery...
   [INFO] [1797505928.310837255] [rosbag2_recorder]: Topics discovery stopped.
   ^C
   [INFO] [1797505933.011692763] [rosbag2_recorder]: Recording stopped

Then stop the talker, start a listener, and play the bag:

.. code-block:: console

   $ ros2 run transport_examples play_bag
   [INFO] [1797505935.581532050] [rosbag2_player]: Set rate to 2
   [INFO] [1797505935.586213090] [rosbag2_player]: Playback until timestamp: -1
   [INFO] [1797505935.686825674] [rosbag2_player]: Publishing 24 bytes on /chatter
   [INFO] [1797505936.186809514] [rosbag2_player]: Publishing 24 bytes on /chatter
   [INFO] [1797505936.686396399] [rosbag2_player]: Publishing 24 bytes on /chatter
   [INFO] [1797505937.186351419] [rosbag2_player]: Publishing 24 bytes on /chatter
   [INFO] [1797505937.686616120] [rosbag2_player]: Publishing 24 bytes on /chatter

The program ends when the last message is published.

Where to go next
----------------

* :doc:`tutorials`: choose what to record, override QoS, control the recorder and the player with
  services, snapshot mode, and play part of a bag with ``/clock``.
* :doc:`reference`: every parameter, service and topic of the two nodes.
* `ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`_: the same features from the command line,
  and the keyboard controls.
* `rosbag2_cpp <https://docs.ros.org/en/rolling/p/rosbag2_cpp/>`_: read and write bags directly,
  without ROS topics.
