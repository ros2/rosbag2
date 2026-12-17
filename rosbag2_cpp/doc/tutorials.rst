Tutorials
=========

These tutorials use the ``bag_tutorial_cpp`` package from :doc:`getting_started`, and the bag
``my_bag`` written there.
Each program is in the package's ``src/`` directory and is built with the others.

Choose the storage and declare topics
-------------------------------------

``Writer::open(uri)`` uses the default storage plugin, MCAP.
To choose another plugin, or any other option, open the bag with a
``rosbag2_storage::StorageOptions``.

You can also declare a topic before writing to it, with a ``rosbag2_storage::TopicMetadata``.
This is the only way to store the QoS profiles that ``ros2 bag play`` should use for the topic.
Then write ``SerializedBagMessage`` objects, which carry their own timestamps.

``src/write_options.cpp``:

.. code-block:: cpp

   #include <iostream>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp/serialization.hpp"
   #include "rosbag2_cpp/writer.hpp"
   #include "rosbag2_storage/serialized_bag_message.hpp"
   #include "rosbag2_storage/storage_options.hpp"
   #include "rosbag2_storage/topic_metadata.hpp"
   #include "std_msgs/msg/int32.hpp"

   int main(int argc, char ** argv)
   {
     if (argc < 3) {
       std::cerr << "usage: write_options <uri> <storage_id>\n";
       return 1;
     }

     rosbag2_storage::StorageOptions storage_options;
     storage_options.uri = argv[1];
     storage_options.storage_id = argv[2];  // "mcap" or "sqlite3"

     rosbag2_cpp::Writer writer;
     writer.open(storage_options);

     // Declare the topic first, with the QoS profile a player should use for it.
     rosbag2_storage::TopicMetadata topic;
     topic.name = "/counter";
     topic.type = "std_msgs/msg/Int32";
     topic.serialization_format = "cdr";
     topic.offered_qos_profiles.push_back(rclcpp::QoS(1).reliable().transient_local());
     writer.create_topic(topic);

     rclcpp::Serialization<std_msgs::msg::Int32> serialization;
     const rcutils_time_point_value_t start = 1'700'000'000'000'000'000;  // nanoseconds
     for (int i = 0; i < 5; ++i) {
       std_msgs::msg::Int32 msg;
       msg.data = i;
       auto serialized = std::make_shared<rclcpp::SerializedMessage>();
       serialization.serialize_message(&msg, serialized.get());

       // Build the bag message by hand. The aliasing shared_ptr keeps `serialized` alive
       // for as long as the bag message needs its buffer.
       auto bag_message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
       bag_message->topic_name = topic.name;
       bag_message->recv_timestamp = start + i * 1'000'000'000LL;
       bag_message->send_timestamp = bag_message->recv_timestamp;
       bag_message->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
         serialized, &serialized->get_rcl_serialized_message());
       writer.write(bag_message);
     }
     return 0;
   }

The aliasing ``shared_ptr`` lets the bag message use the buffer of ``serialized`` without copying
it, and keeps ``serialized`` alive while the writer needs it.

Write the same bag with both storage plugins:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp write_options counter_mcap mcap
   $ ros2 run bag_tutorial_cpp write_options counter_sqlite sqlite3
   [INFO] [1797506131.177154252] [rosbag2_storage]: Opened database 'counter_sqlite/0_counter_sqlite_2026_12_17-12_15_31.db3' for READ_WRITE.
   $ ls counter_mcap counter_sqlite
   counter_mcap:
   0_counter_mcap_2026_12_17-12_15_30.mcap
   metadata.yaml

   counter_sqlite:
   0_counter_sqlite_2026_12_17-12_15_31.db3
   metadata.yaml

The storage ID is the name of the plugin: ``mcap`` or ``sqlite3``.
The QoS profile is stored in ``metadata.yaml``:

.. code-block:: yaml

     topics_with_message_count:
       - topic_metadata:
           name: /counter
           type: std_msgs/msg/Int32
           serialization_format: cdr
           offered_qos_profiles:
             - history: keep_last
               depth: 1
               reliability: reliable
               durability: transient_local
               deadline:
                 sec: 0
                 nsec: 0
               lifespan:
                 sec: 0
                 nsec: 0
               liveliness: system_default
               liveliness_lease_duration:
                 sec: 0
                 nsec: 0
               avoid_ros_namespace_conventions: false
           type_description_hash: ""

Other useful ``StorageOptions`` fields are ``max_bagfile_size`` and ``max_bagfile_duration``
(see `Split a bag`_), ``max_cache_size``, ``storage_preset_profile`` and ``storage_config_uri``.
The presets and the configuration file depend on the plugin; see the
`rosbag2_storage_mcap <https://docs.ros.org/en/rolling/p/rosbag2_storage_mcap/>`_ and
`rosbag2_storage_sqlite3 <https://docs.ros.org/en/rolling/p/rosbag2_storage_sqlite3/>`_ docs.

Read part of a bag
------------------

The reader can skip messages before returning them:

- ``set_filter()`` with a ``rosbag2_storage::StorageFilter``: only some topics, topics matching a
  regular expression, or every topic except some.
- ``seek(timestamp)``: continue from the first message at or after a timestamp, in nanoseconds.
- ``set_read_order()``: read by received timestamp in reverse order.

``src/read_filtered.cpp`` prints the first six messages it gets, with their time from the start of
the bag:

.. code-block:: cpp

   #include <iostream>
   #include <string>

   #include "rosbag2_cpp/reader.hpp"
   #include "rosbag2_storage/storage_filter.hpp"

   int main(int argc, char ** argv)
   {
     if (argc < 3) {
       std::cerr << "usage: read_filtered <uri> <topics|regex|exclude|seek|reverse>\n";
       return 1;
     }
     const std::string mode = argv[2];

     rosbag2_cpp::Reader reader;
     reader.open(argv[1]);
     const auto start = reader.get_metadata().starting_time.time_since_epoch().count();

     rosbag2_storage::StorageFilter filter;
     if (mode == "topics") {
       filter.topics = {"/point"};
       reader.set_filter(filter);
     } else if (mode == "regex") {
       filter.regex = "/ch.*";
       reader.set_filter(filter);
     } else if (mode == "exclude") {
       filter.exclude_topics = {"/chatter"};
       reader.set_filter(filter);
     } else if (mode == "seek") {
       // Skip the first 0.75 s of the bag: reading starts at the first message at or after it.
       reader.seek(start + 750'000'000);
     } else if (mode == "reverse") {
       // Start from the end and read backwards.
       reader.seek(reader.get_metadata().starting_time.time_since_epoch().count() +
         reader.get_metadata().duration.count());
       reader.set_read_order(rosbag2_storage::ReadOrder(
           rosbag2_storage::ReadOrder::ReceivedTimestamp, true));
     }

     int count = 0;
     while (reader.has_next() && count < 6) {
       auto message = reader.read_next();
       std::cout << "+" << (message->recv_timestamp - start) / 1'000'000 << " ms " <<
         message->topic_name << "\n";
       ++count;
     }
     return 0;
   }

Only the topics in ``filter.topics``:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_filtered my_bag topics
   +0 ms /point
   +100 ms /point
   +200 ms /point
   +300 ms /point
   +400 ms /point
   +500 ms /point

Topics matching ``filter.regex``:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_filtered my_bag regex
   +0 ms /chatter
   +100 ms /chatter
   +200 ms /chatter
   +300 ms /chatter
   +400 ms /chatter
   +500 ms /chatter

Every topic except those in ``filter.exclude_topics``:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_filtered my_bag exclude
   +0 ms /point
   +100 ms /point
   +200 ms /point
   +300 ms /point
   +400 ms /point
   +500 ms /point

``seek()`` 750 ms after the start, so reading continues at the messages of 800 ms:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_filtered my_bag seek
   +800 ms /chatter
   +800 ms /point
   +900 ms /chatter
   +900 ms /point

In reverse order, after a ``seek()`` to the end of the bag:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp read_filtered my_bag reverse
   +900 ms /point
   +900 ms /chatter
   +800 ms /point
   +800 ms /chatter
   +700 ms /point
   +700 ms /chatter

``reset_filter()`` removes the filter.
``StorageFilter`` also has fields for service and action introspection topics
(``services_events``, ``actions_interfaces`` and their ``exclude_`` versions), and
``regex_to_exclude``.

Read the metadata
-----------------

``rosbag2_cpp::Info::read_metadata()`` reads ``metadata.yaml`` without opening the bag for
reading.
A ``Reader`` gives the same ``BagMetadata`` with ``get_metadata()``, and also the message
definitions stored in the bag.

``src/bag_info.cpp``:

.. code-block:: cpp

   #include <iostream>
   #include <string>
   #include <vector>

   #include "rosbag2_cpp/info.hpp"
   #include "rosbag2_cpp/reader.hpp"
   #include "rosbag2_storage/message_definition.hpp"

   int main(int argc, char ** argv)
   {
     const std::string uri = argc > 1 ? argv[1] : "my_bag";

     // Info reads the metadata without opening the bag for reading.
     rosbag2_cpp::Info info;
     const auto metadata = info.read_metadata(uri);
     std::cout << "storage: " << metadata.storage_identifier << "\n" <<
       "duration: " << metadata.duration.count() / 1e9 << " s\n" <<
       "messages: " << metadata.message_count << "\n" <<
       "files:\n";
     for (const auto & file : metadata.files) {
       std::cout << "  " << file.path << " (" << file.message_count << " messages)\n";
     }
     std::cout << "topics:\n";
     for (const auto & topic : metadata.topics_with_message_count) {
       std::cout << "  " << topic.topic_metadata.name << " [" << topic.topic_metadata.type <<
         "] " << topic.message_count << " messages\n";
     }

     // A Reader gives the same metadata, plus the message definitions stored in the bag.
     rosbag2_cpp::Reader reader;
     reader.open(uri);
     std::vector<rosbag2_storage::MessageDefinition> definitions;
     reader.get_all_message_definitions(definitions);
     std::cout << "message definitions:\n";
     for (const auto & definition : definitions) {
       std::cout << "  " << definition.topic_type << " (" << definition.encoding << ", " <<
         definition.encoded_message_definition.size() << " bytes)\n";
     }
     return 0;
   }

.. code-block:: console

   $ ros2 run bag_tutorial_cpp bag_info my_bag
   storage: mcap
   duration: 0.9 s
   messages: 20
   files:
     0_my_bag_2026_12_17-12_15_25.mcap (20 messages)
   topics:
     /point [geometry_msgs/msg/Point] 10 messages
     /chatter [std_msgs/msg/String] 10 messages
   message definitions:
     geometry_msgs/msg/Point (ros2msg, 84 bytes)
     std_msgs/msg/String (ros2msg, 263 bytes)

``read_metadata()`` also accepts the path of a single storage file instead of a bag directory.
Only then is its optional second argument, the storage ID, used, to choose the plugin that opens
the file.

Split a bag
-----------

A bag can be split into several files:

- By size: ``max_bagfile_size``, in bytes.
- By duration: ``max_bagfile_duration``, in seconds, measured with the timestamps of the messages.
- On request: ``Writer::split_bagfile()``.

A ``WRITE_SPLIT`` callback tells you when a file is closed and the next one is opened.

``src/split_writer.cpp`` writes ten messages, one per second of bag time:

.. code-block:: cpp

   #include <iostream>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rosbag2_cpp/bag_events.hpp"
   #include "rosbag2_cpp/writer.hpp"
   #include "rosbag2_storage/storage_options.hpp"
   #include "std_msgs/msg/int32.hpp"

   int main(int argc, char ** argv)
   {
     rosbag2_storage::StorageOptions storage_options;
     storage_options.uri = argc > 1 ? argv[1] : "split_bag";
     // Start a new file when the messages in the current one span more than 2 seconds.
     storage_options.max_bagfile_duration = 2;

     rosbag2_cpp::Writer writer;
     rosbag2_cpp::bag_events::WriterEventCallbacks callbacks;
     callbacks.write_split_callback = [](rosbag2_cpp::bag_events::BagSplitInfo & info) {
         std::cout << "split: closed " << info.closed_file << ", opened " << info.opened_file << "\n";
       };
     writer.add_event_callbacks(callbacks);
     writer.open(storage_options);

     // Ten messages, one per second of bag time.
     const rclcpp::Time start(1'700'000'000, 0);
     for (int i = 0; i < 10; ++i) {
       std_msgs::msg::Int32 msg;
       msg.data = i;
       writer.write(msg, "/counter", start + rclcpp::Duration::from_seconds(i));
       if (i == 7) {
         // Splits can also be requested at any time.
         std::cout << "requesting a split\n";
         writer.split_bagfile();
       }
     }
     return 0;
   }

.. code-block:: console

   $ ros2 run bag_tutorial_cpp split_writer split_bag
   split: closed split_bag/0_split_bag_2026_12_17-13_22_02.mcap, opened split_bag/1_split_bag_2026_12_17-13_22_03.mcap
   split: closed split_bag/1_split_bag_2026_12_17-13_22_03.mcap, opened split_bag/2_split_bag_2026_12_17-13_22_03.mcap
   requesting a split
   split: closed split_bag/2_split_bag_2026_12_17-13_22_03.mcap, opened split_bag/3_split_bag_2026_12_17-13_22_03.mcap

.. image:: images/bag_directory.png
   :alt: The writer starts a new file each time the messages span more than 2 s, and once more
         on split_bagfile(); close() writes metadata.yaml with the list of files.

``metadata.yaml`` lists the files and their message counts:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp bag_info split_bag
   storage: mcap
   duration: 9 s
   messages: 10
   files:
     0_split_bag_2026_12_17-13_22_02.mcap (3 messages)
     1_split_bag_2026_12_17-13_22_03.mcap (3 messages)
     2_split_bag_2026_12_17-13_22_03.mcap (2 messages)
     3_split_bag_2026_12_17-13_22_03.mcap (2 messages)
   topics:
     /counter [std_msgs/msg/Int32] 10 messages
   message definitions:
     std_msgs/msg/Int32 (ros2msg, 262 bytes)

A ``Reader`` opened on ``split_bag`` reads all the files in order, as one bag.
Register a ``READ_SPLIT`` callback with ``Reader::add_event_callbacks()`` to know when it moves to
the next file.

Record topics from a node
-------------------------

To record topics without ``ros2 bag record``, subscribe to them in your node and write what
arrives.
A generic subscription gives the messages already serialized, so the node doesn't need their C++
types.

``src/topic_recorder.cpp``:

.. code-block:: cpp

   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rosbag2_cpp/writer.hpp"

   // Records every message published on /chatter, without knowing its type at compile time.
   class TopicRecorder : public rclcpp::Node
   {
   public:
     TopicRecorder()
     : Node("topic_recorder")
     {
       writer_.open(declare_parameter("uri", "chatter_bag"));
       subscription_ = create_generic_subscription(
         "/chatter", "std_msgs/msg/String", rclcpp::QoS(10),
         [this](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
           writer_.write(msg, "/chatter", "std_msgs/msg/String", now());
           RCLCPP_INFO(get_logger(), "recorded a message of %zu bytes", msg->size());
         });
     }

   private:
     rosbag2_cpp::Writer writer_;
     rclcpp::GenericSubscription::SharedPtr subscription_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<TopicRecorder>());
     rclcpp::shutdown();
     return 0;
   }

In a first terminal, start a talker:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

In a second terminal, start the recorder, and press :kbd:`Ctrl+C` after a few seconds:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp topic_recorder
   [INFO] [1797506134.035639187] [topic_recorder]: recorded a message of 24 bytes
   [INFO] [1797506135.028574587] [topic_recorder]: recorded a message of 24 bytes
   [INFO] [1797506136.029400929] [topic_recorder]: recorded a message of 24 bytes
   [INFO] [1797506137.028588801] [topic_recorder]: recorded a message of 24 bytes
   [INFO] [1797506138.028657490] [topic_recorder]: recorded a message of 24 bytes
   [ros2run]: Received signal: Interrupt
   [INFO] [1797506138.272939148] [rclcpp]: signal_handler(signum=2)
   [INFO] [1797506138.273495396] [rclcpp]: signal_handler(signum=2)

The writer is closed when the node is destroyed, which writes ``metadata.yaml``:

.. code-block:: console

   $ ros2 bag info chatter_bag

   Files:             0_chatter_bag_2026_12_17-12_15_33.mcap
   Bag size:          3.7 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          3.993214002s
   Start:             Dec 17 2026 12:15:34.035428643 (1797506134.035428643)
   End:               Dec 17 2026 12:15:38.028642645 (1797506138.028642645)
   Messages:          5
   Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 5 | Serialization Format: cdr
   Services:          0
   Service information: 
   Actions:           0
   Action information: 

To record whole graphs, with topic discovery, QoS adaptation and services, use the ``Recorder``
of `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`_ instead.

Rebuild metadata.yaml
---------------------

If a program stops without closing its writer, for example because it crashed, the bag directory
has the data files but no ``metadata.yaml``, and it can't be opened.
``rosbag2_cpp::Reindexer`` reads the files and writes ``metadata.yaml`` again.
``ros2 bag reindex`` does the same from the command line.

``src/reindex.cpp``:

.. code-block:: cpp

   #include <iostream>
   #include <string>

   #include "rosbag2_cpp/reindexer.hpp"
   #include "rosbag2_storage/storage_options.hpp"

   int main(int argc, char ** argv)
   {
     if (argc < 3) {
       std::cerr << "usage: reindex <uri> <storage_id>\n";
       return 1;
     }
     rosbag2_storage::StorageOptions storage_options;
     storage_options.uri = argv[1];
     storage_options.storage_id = argv[2];

     // Rebuilds metadata.yaml from the files in the bag directory.
     rosbag2_cpp::Reindexer reindexer;
     reindexer.reindex(storage_options);
     std::cout << "reindexed " << storage_options.uri << "\n";
     return 0;
   }

Copy the split bag from the previous section and remove its ``metadata.yaml``:

.. code-block:: console

   $ cp -r split_bag lost_bag
   $ rm lost_bag/metadata.yaml
   $ ros2 bag info lost_bag
   Could not find metadata in bag directory lost_bag

Rebuild it:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp reindex lost_bag mcap
   [INFO] [1797510123.595060579] [rosbag2_cpp]: Beginning reindexing bag in directory: "lost_bag"
   [INFO] [1797510123.599456336] [rosbag2_cpp]: Reindexing complete.
   reindexed lost_bag

The rebuilt ``metadata.yaml`` lists the files in order of their file number, whatever their order
in the directory, with the start time, duration and message count of each one:

.. code-block:: console

   $ ros2 run bag_tutorial_cpp bag_info lost_bag
   storage: mcap
   duration: 9 s
   messages: 10
   files:
     0_split_bag_2026_12_17-13_22_02.mcap (3 messages)
     1_split_bag_2026_12_17-13_22_03.mcap (3 messages)
     2_split_bag_2026_12_17-13_22_03.mcap (2 messages)
     3_split_bag_2026_12_17-13_22_03.mcap (2 messages)
   topics:
     /counter [std_msgs/msg/Int32] 10 messages
   message definitions:
     std_msgs/msg/Int32 (ros2msg, 262 bytes)

Serialization formats and compression
-------------------------------------

Messages are stored in the serialization format of the RMW implementation, ``cdr``.
``open()`` takes a ``rosbag2_cpp::ConverterOptions`` as its second argument:

- For a ``Writer``, set ``input_serialization_format`` to the format of the messages you write
  and ``output_serialization_format`` to the format to store.
  They are converted only when the two differ.
- For a ``Reader``, ``output_serialization_format`` is the format ``read_next()`` should return.
  ``input_serialization_format`` is ignored.

Conversions use converter plugins.
To write one, see
`Converter plugin development <https://github.com/ros2/rosbag2/blob/rolling/docs/converter_plugin_development.md>`_.

Storage plugins are also plugins; see
`Storage plugin development <https://github.com/ros2/rosbag2/blob/rolling/docs/storage_plugin_development.md>`_.
How message definitions are stored in a bag is described in
`Message definition encoding <https://github.com/ros2/rosbag2/blob/rolling/docs/message_definition_encoding.md>`_.

To write compressed bags, pass a ``rosbag2_compression::SequentialCompressionWriter`` to the
``Writer`` constructor.
To read them, pass a ``rosbag2_compression::SequentialCompressionReader`` to the ``Reader``
constructor.
See `rosbag2_compression <https://docs.ros.org/en/rolling/p/rosbag2_compression/>`_.
