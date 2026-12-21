Getting started
===============

``rosbag2_cpp`` is the C++ library behind ``ros2 bag``.
Use it to write bags from your own programs, to read them back, or to inspect them, without
starting the ``ros2 bag`` command line tool.

The two classes you need most of the time are:

- ``rosbag2_cpp::Writer``: creates a new bag and writes messages to it.
- ``rosbag2_cpp::Reader``: opens an existing bag and returns its messages in order.

Both work with serialized messages.
They hand the messages to a storage plugin, which writes the files of the bag: MCAP by default, or
SQLite 3.

.. image:: images/layers.png
   :alt: Your code calls Writer or Reader, which use SequentialWriter or SequentialReader, a
         converter when needed, and a storage plugin loaded by the StorageFactory, which writes
         the files of the bag directory.

Related packages:

- `ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`_: the ``ros2 bag`` command line tool.
- `rosbag2_py <https://docs.ros.org/en/rolling/p/rosbag2_py/>`_: the same API in Python.
- `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`_: records and plays
  topics from a ROS graph (what ``ros2 bag record`` and ``ros2 bag play`` use).
- `rosbag2_storage_mcap <https://docs.ros.org/en/rolling/p/rosbag2_storage_mcap/>`_ and
  `rosbag2_storage_sqlite3 <https://docs.ros.org/en/rolling/p/rosbag2_storage_sqlite3/>`_: the
  storage plugins.
- `rosbag2_compression <https://docs.ros.org/en/rolling/p/rosbag2_compression/>`_: compressed bags.

Create a package
----------------

Create an ``ament_cmake`` package that depends on ``rosbag2_cpp`` and on the message packages you
want to write:

.. code-block:: console

   $ cd ~/ws/src
   $ ros2 pkg create bag_tutorial_cpp --build-type ament_cmake --license Apache-2.0 \
       --dependencies rclcpp rosbag2_cpp std_msgs geometry_msgs

Add the programs to ``CMakeLists.txt``, before ``ament_package()``.
The list also includes the programs of the :doc:`tutorials`:

.. code-block:: cmake

   foreach(example write_bag read_bag write_options read_filtered bag_info split_writer
       topic_recorder reindex)
     add_executable(${example} src/${example}.cpp)
     target_link_libraries(${example} PRIVATE
       rclcpp::rclcpp rosbag2_cpp::rosbag2_cpp
       ${std_msgs_TARGETS} ${geometry_msgs_TARGETS})
     install(TARGETS ${example} DESTINATION lib/${PROJECT_NAME})
   endforeach()

Write a bag
-----------

``src/write_bag.cpp`` writes ten ``std_msgs/msg/String`` messages on ``/chatter`` and ten
``geometry_msgs/msg/Point`` messages on ``/point``, 100 ms apart:

.. code-block:: cpp

   #include <memory>
   #include <string>

   #include "geometry_msgs/msg/point.hpp"
   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp/serialization.hpp"
   #include "rosbag2_cpp/writer.hpp"
   #include "std_msgs/msg/string.hpp"

   int main(int argc, char ** argv)
   {
     const std::string uri = argc > 1 ? argv[1] : "my_bag";

     rosbag2_cpp::Writer writer;
     writer.open(uri);

     // All messages get timestamps 100 ms apart, starting now.
     rclcpp::Time time(rclcpp::Clock(RCL_SYSTEM_TIME).now());
     const rclcpp::Duration step = rclcpp::Duration::from_seconds(0.1);

     for (int i = 0; i < 10; ++i) {
       // A typed message: the writer serializes it and creates the topic on first use.
       std_msgs::msg::String text;
       text.data = "Hello " + std::to_string(i);
       writer.write(text, "/chatter", time);

       // An already serialized message: the type name must be given.
       geometry_msgs::msg::Point point;
       point.x = i;
       point.y = 2.0 * i;
       auto serialized = std::make_shared<rclcpp::SerializedMessage>();
       rclcpp::Serialization<geometry_msgs::msg::Point> serialization;
       serialization.serialize_message(&point, serialized.get());
       writer.write(serialized, "/point", "geometry_msgs/msg/Point", time);

       time += step;
     }
     // The destructor closes the bag too; close() makes it explicit.
     writer.close();
     return 0;
   }

It shows the two most common ways to write:

- **A typed message**: ``write(message, topic, time)`` serializes the message and takes the type
  name from the message type.
- **A serialized message**: ``write(serialized, topic, type, time)`` stores the bytes as they are.
  Use it when the data is already serialized, for example in a generic subscription.

In both cases the topic is created the first time a message is written to it.
``open()`` fails if the bag directory already exists.

Build the package and run the program:

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select bag_tutorial_cpp
   $ source install/setup.bash
   $ ros2 run bag_tutorial_cpp write_bag

It creates the bag directory ``my_bag``, with one MCAP file and the ``metadata.yaml`` file that
describes the bag:

.. code-block:: console

   $ ls my_bag
   0_my_bag_2026_12_17-12_15_25.mcap
   metadata.yaml

Check it with ``ros2 bag info``:

.. code-block:: console

   $ ros2 bag info my_bag

   Files:             0_my_bag_2026_12_17-12_15_25.mcap
   Bag size:          5.5 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          0.900000000s
   Start:             Dec 17 2026 12:15:25.167614767 (1797506125.167614767)
   End:               Dec 17 2026 12:15:26.067614767 (1797506126.067614767)
   Messages:          20
   Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 10 | Serialization Format: cdr
                      Topic: /point | Type: geometry_msgs/msg/Point | Count: 10 | Serialization Format: cdr
   Services:          0
   Service information: 
   Actions:           0
   Action information: 

Read the bag
------------

``src/read_bag.cpp`` opens the bag and prints every message, in the order they were received:

.. code-block:: cpp

   #include <iostream>
   #include <string>

   #include "geometry_msgs/msg/point.hpp"
   #include "rclcpp/serialization.hpp"
   #include "rclcpp/serialized_message.hpp"
   #include "rosbag2_cpp/reader.hpp"
   #include "std_msgs/msg/string.hpp"

   int main(int argc, char ** argv)
   {
     const std::string uri = argc > 1 ? argv[1] : "my_bag";

     rosbag2_cpp::Reader reader;
     reader.open(uri);

     rclcpp::Serialization<std_msgs::msg::String> string_serialization;
     rclcpp::Serialization<geometry_msgs::msg::Point> point_serialization;

     while (reader.has_next()) {
       auto bag_message = reader.read_next();
       rclcpp::SerializedMessage serialized(*bag_message->serialized_data);

       if (bag_message->topic_name == "/chatter") {
         std_msgs::msg::String text;
         string_serialization.deserialize_message(&serialized, &text);
         std::cout << bag_message->recv_timestamp << " /chatter: " << text.data << "\n";
       } else if (bag_message->topic_name == "/point") {
         geometry_msgs::msg::Point point;
         point_serialization.deserialize_message(&serialized, &point);
         std::cout << bag_message->recv_timestamp << " /point: (" << point.x << ", " <<
           point.y << ")\n";
       }
     }
     return 0;
   }

``read_next()`` returns a ``rosbag2_storage::SerializedBagMessage`` with the topic name, the
timestamps and the serialized data.
The reader doesn't know the C++ types of your messages, so deserialize them with
``rclcpp::Serialization`` for the type of each topic.

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_bag
   1797506125167614767 /chatter: Hello 0
   1797506125167614767 /point: (0, 0)
   1797506125267614767 /chatter: Hello 1
   1797506125267614767 /point: (1, 2)
   1797506125367614767 /chatter: Hello 2
   1797506125367614767 /point: (2, 4)
   ...

If a bag has a single topic, or you only need one, ``read_next<MessageT>()`` reads and
deserializes in one call.
It doesn't check the type of the topic, so filter the topics first (see :doc:`tutorials`).

Play the bag
------------

A bag written with ``rosbag2_cpp`` is an ordinary bag, so ``ros2 bag`` can play it.

In a first terminal, wait for one message on ``/chatter``:

.. code-block:: console

   $ ros2 topic echo /chatter std_msgs/msg/String --once

In a second terminal, play the bag:

.. code-block:: console

   $ ros2 bag play my_bag

The first terminal prints the first message of the bag:

.. code-block:: console

   data: Hello 0
   ---

Next steps
----------

- :doc:`tutorials`: storage options, filters, seeking, metadata, splitting, recording from a node
  and rebuilding ``metadata.yaml``.
- :doc:`reference`: the main classes and options.
