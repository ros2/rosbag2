The examples
============

Each section shows how to run one program, what it prints, and the lines of code that matter.
Run every example from an empty directory, because they read and write bags with fixed names
in the current directory.

The ``Writer`` and ``Reader`` classes used here are explained in the `rosbag2_cpp documentation
<https://docs.ros.org/en/rolling/p/rosbag2_cpp/>`__.

.. _simple-bag-recorder:

``simple_bag_recorder``: record a topic from a node
---------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/simple_bag_recorder.cpp>`__

A node that subscribes to ``chatter`` and writes every message it receives to the bag
``my_bag``.
The messages are written as they arrive, without being deserialized.

Start the recorder in one terminal:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp simple_bag_recorder

and a talker in a second terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

After a few seconds, stop the talker and then the recorder with :kbd:`Ctrl+C`.
The bag is complete once the recorder has exited:

.. code-block:: console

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

The topic is stored as ``/chatter``, the fully qualified name the program passes to
``write()``, the same name ``ros2 bag record`` stores.

How it works
~~~~~~~~~~~~

The constructor creates a ``rosbag2_cpp::Writer``, opens the bag and subscribes to ``chatter``:

.. code-block:: cpp

   writer_ = std::make_unique<rosbag2_cpp::Writer>();

   writer_->open("my_bag");

   subscription_ = create_subscription<example_interfaces::msg::String>(
     "chatter", 10, std::bind(&SimpleBagRecorder::topic_callback, this, _1));

``open()`` with just a name uses the default storage plugin (MCAP) and creates the directory
``my_bag``.
The subscription is declared with the message type, but the callback takes a
``rclcpp::SerializedMessage``, so rclcpp hands over the raw bytes without deserializing them:

.. code-block:: cpp

   void topic_callback(std::shared_ptr<const rclcpp::SerializedMessage> msg) const
   {
     rclcpp::Time time_stamp = this->now();
     writer_->write(msg, "/chatter", "example_interfaces/msg/String", time_stamp);
   }

This overload of ``write()`` takes the serialized message, the topic name, the type name and the
time stamp.
It creates the topic in the bag the first time it is called.
The bag is closed when ``writer_`` is destroyed, that is, when the node is destroyed after
:kbd:`Ctrl+C`.

.. _compressed-bag-recorder:

``compressed_bag_recorder``: record into a compressed bag
---------------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/compressed_bag_recorder.cpp>`__

The same recorder as above, but the bag file is compressed with zstd when it is closed.
It also writes ``my_bag``, so run it in another directory than ``simple_bag_recorder``.

Start it in one terminal and the talker in another one, as before:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp compressed_bag_recorder

.. code-block:: console

   $ ros2 run demo_nodes_py talker

When the recorder is stopped with :kbd:`Ctrl+C`, it compresses the file:

.. code-block:: text

   [INFO] [<time>] [rosbag2_compression]: Compressing file: my_bag/0_my_bag_2026_12_17-17_43_51.mcap

The data file now ends in ``.zstd``:

.. code-block:: console

   $ ls my_bag
   0_my_bag_2026_12_17-17_43_51.mcap.zstd
   metadata.yaml

``ros2 bag play my_bag`` decompresses it when it opens the bag; a listener receives the messages as with
an uncompressed bag:

.. code-block:: text

   [INFO] [<time>] [listener]: I heard: [Hello World: 0]
   [INFO] [<time>] [listener]: I heard: [Hello World: 1]
   [INFO] [<time>] [listener]: I heard: [Hello World: 2]
   [INFO] [<time>] [listener]: I heard: [Hello World: 3]

How it works
~~~~~~~~~~~~

Only the construction of the writer changes:

.. code-block:: cpp

   rosbag2_compression::CompressionOptions compression_options;

   compression_options.compression_format = "zstd";
   compression_options.compression_mode = rosbag2_compression::CompressionMode::FILE;

   auto compressed_writer = std::make_unique<rosbag2_compression::SequentialCompressionWriter>(
     compression_options);

   writer_ = std::make_unique<rosbag2_cpp::Writer>(std::move(compressed_writer));
   writer_->open("my_bag");

A ``rosbag2_cpp::Writer`` delegates to a writer implementation.
Here it is given a ``rosbag2_compression::SequentialCompressionWriter`` with the zstd format in
``FILE`` mode, which compresses each bag file once it is closed.
The compression formats and modes are explained in the `rosbag2_compression documentation
<https://docs.ros.org/en/rolling/p/rosbag2_compression/>`__.

.. _data-generator-node:

``data_generator_node``: write data from a node, without topics
---------------------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/data_generator_node.cpp>`__

A node that writes an ``example_interfaces/msg/Int32`` counter to ``timed_synthetic_bag`` once
per second.
Nothing is published or subscribed: the data goes straight into the bag.

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp data_generator_node

The node prints nothing.
Stop it with :kbd:`Ctrl+C` after a few seconds:

.. code-block:: console

   $ ros2 bag info timed_synthetic_bag
   Files:             0_timed_synthetic_bag_2026_12_17-15_35_02.mcap
   Bag size:          3.7 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          2.999958583s
   Start:             Dec 17 2026 15:35:03.527452534 (1797518103.527452534)
   End:               Dec 17 2026 15:35:06.527411117 (1797518106.527411117)
   Messages:          4
   Topic information: Topic: synthetic | Type: example_interfaces/msg/Int32 | Count: 4 | Serialization Format: cdr
   Services:          0
   Service information: 
   Actions:           0
   Action information: 

How it works
~~~~~~~~~~~~

Because no subscription tells the writer the topic type, the constructor creates the topic
first, with its metadata:

.. code-block:: cpp

   writer_->open("timed_synthetic_bag");

   writer_->create_topic(
   {
     0u,
     "synthetic",
     "example_interfaces/msg/Int32",
     rmw_get_serialization_format(),
     {},
     "",
   });

The fields are the topic ID (0 lets the storage choose one), the name, the type, the
serialization format of the middleware, the offered QoS profiles and the type description hash.

The timer callback then writes a typed message:

.. code-block:: cpp

   void timer_callback()
   {
     writer_->write(data, "synthetic", now());

     ++data.data;
   }

This ``write()`` template serializes the message itself, so no ``SerializedMessage`` is needed.

.. _data-generator-executable:

``data_generator_executable``: write a bag without a node
---------------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/data_generator_executable.cpp>`__

A program with no node and no ROS 2 context: it writes 100 messages to ``big_synthetic_bag``
and exits immediately.
The time stamps are made up, one second apart, so the bag lasts 99 seconds:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp data_generator_executable
   $ ros2 bag info big_synthetic_bag
   Files:             0_big_synthetic_bag_2026_12_17-15_35_08.mcap
   Bag size:          8.9 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          99.000000000s
   Start:             Dec 17 2026 15:35:08.758318046 (1797518108.758318046)
   End:               Dec 17 2026 15:36:47.758318046 (1797518207.758318046)
   Messages:          100
   Topic information: Topic: synthetic | Type: example_interfaces/msg/Int32 | Count: 100 | Serialization Format: cdr
   Services:          0
   Service information: 
   Actions:           0
   Action information: 

Play it 20 times faster and echo the topic in another terminal to see the counter:

.. code-block:: console

   $ ros2 topic echo /synthetic example_interfaces/msg/Int32

.. code-block:: console

   $ ros2 bag play big_synthetic_bag --rate 20

.. code-block:: text

   data: 0
   ---
   data: 1
   ---
   data: 2
   ---
   data: 3
   ---
   ...

How it works
~~~~~~~~~~~~

The topic is created as in ``data_generator_node``.
Then a loop writes the messages with time stamps from a clock that is read only once:

.. code-block:: cpp

   rclcpp::Clock clock;
   rclcpp::Time time_stamp = clock.now();
   for (int32_t ii = 0; ii < 100; ++ii) {
     writer_->write(data, "synthetic", time_stamp);
     ++data.data;
     time_stamp += rclcpp::Duration(1s);
   }

The bag is closed when ``writer_`` goes out of scope at the end of ``main()``.
This is the pattern to use when the data does not come from ROS 2 topics, for example when
converting a log file into a bag.

.. _simple-bag-reader:

``simple_bag_reader``: read a bag and publish its messages
----------------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/simple_bag_reader.cpp>`__

A node that reads a bag and publishes the messages of the topic ``/chatter`` on ``chatter``,
one every 100 ms, with the type they were recorded with.
It takes the bag as its only argument:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp simple_bag_reader
   Usage: <prefix>/lib/rosbag2_examples_cpp/simple_bag_reader <bag>
   [ros2run]: Process exited with failure 1

Use it with the bag written by ``simple_bag_recorder``, or with one recorded with
``ros2 bag record --topics /chatter``.
Start ``ros2 topic echo`` in one terminal (give the type, because nobody publishes ``chatter``
yet):

.. code-block:: console

   $ ros2 topic echo /chatter example_interfaces/msg/String

and the reader in another one, in the directory with ``my_bag``:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp simple_bag_reader my_bag
   Publish serialized data to /chatter.
   Publish serialized data to /chatter.
   Publish serialized data to /chatter.
   Publish serialized data to /chatter.
   No more messages, stopping.

``ros2 topic echo`` prints the messages as they are published:

.. code-block:: text

   data: 'Hello World: 1'
   ---
   data: 'Hello World: 2'
   ---
   data: 'Hello World: 3'
   ---

The first message can be missed while ``ros2 topic echo`` connects to the new publisher.
After the last message the reader exits.

The reader compares the topic name with ``/chatter``, the fully qualified name that both
``simple_bag_recorder`` and ``ros2 bag record`` store.
If the bag has no ``/chatter`` topic, it stops with the error ``The bag has no /chatter topic``.

How it works
~~~~~~~~~~~~

The constructor opens the bag, looks up the type recorded for ``/chatter``, and creates a
generic publisher, which takes serialized messages of a type given by name:

.. code-block:: cpp

   rosbag2_storage::StorageOptions storage_options;
   storage_options.uri = bag_filename;
   reader_ = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
   reader_->open(storage_options);

   // Publish /chatter with the type it was recorded with.
   std::string type;
   for (const auto & topic : reader_->get_all_topics_and_types()) {
     if (topic.name == "/chatter") {
       type = topic.type;
     }
   }
   if (type.empty()) {
     throw std::runtime_error("The bag has no /chatter topic");
   }
   publisher_ = this->create_generic_publisher("chatter", type, 10);

``ReaderWriterFactory::make_reader()`` returns a reader that can also open compressed bags, so
the reader works with the bags of ``compressed_bag_recorder`` too.

Every 100 ms the timer reads messages until it finds one of ``/chatter``, and publishes its
bytes as they are.
When the bag has no more messages, it shuts down rclcpp, so ``rclcpp::spin()`` returns and the
program exits:

.. code-block:: cpp

   void timer_callback()
   {
     while (reader_->has_next()) {
       rosbag2_storage::SerializedBagMessageSharedPtr msg = reader_->read_next();

       if (msg->topic_name != "/chatter") {
         continue;
       }
       rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
       std::cout << "Publish serialized data to " << msg->topic_name << ".\n";
       publisher_->publish(serialized_msg);
       return;
     }
     std::cout << "No more messages, stopping.\n";
     rclcpp::shutdown();
   }

To publish the messages at the times they were recorded, use ``ros2 bag play`` or the
``Player`` class from `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`__.

.. _compressed-bag-rewriter:

``compressed_bag_rewriter``: compress an existing bag
-----------------------------------------------------

`Source <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_examples/rosbag2_examples_cpp/src/compressed_bag_rewriter.cpp>`__

A program that copies the bag ``input_bag`` to ``output_bag``, compressing each message with
zstd.
Without ``input_bag`` it stops with an exception:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp compressed_bag_rewriter
   [ERROR] [<time>] [rosbag2_storage]: No storage id specified, and no plugin found that could open URI: 'input_bag'
   [INFO] [<time>] [rosbag2_storage]: Available storage plugins: 'sqlite3', 'mcap', 
   terminate called after throwing an instance of 'std::runtime_error'
     what():  No storage could be initialized for the input URI: input_bag
   [ros2run]: Aborted

Make an input bag, for example with ``data_generator_executable``, and run it again:

.. code-block:: console

   $ ros2 run rosbag2_examples_cpp data_generator_executable
   $ mv big_synthetic_bag input_bag
   $ ros2 run rosbag2_examples_cpp compressed_bag_rewriter
   $ ls input_bag output_bag
   input_bag:
   0_big_synthetic_bag_2026_12_17-17_44_08.mcap
   metadata.yaml

   output_bag:
   0_output_bag_2026_12_17-17_44_09.mcap
   metadata.yaml

The output has the same 100 messages; its ``metadata.yaml`` records the compression:

.. code-block:: console

   $ grep compression output_bag/metadata.yaml
     compression_format: zstd
     compression_mode: MESSAGE

In ``MESSAGE`` mode each message is compressed on its own, inside the normal MCAP file.
With messages as small as these 4-byte counters, the compressed bag is even a little bigger
than the original (``du -b`` gives 9094 bytes for ``input_bag`` and 9973 for ``output_bag``);
the mode pays off with large messages such as images or point clouds.

How it works
~~~~~~~~~~~~

The whole program is one call to ``rosbag2_transport::bag_rewrite()``, with the input bags and,
for each output bag, its storage options and record options:

.. code-block:: cpp

   rosbag2_storage::StorageOptions input_storage;
   input_storage.uri = "input_bag";

   rosbag2_storage::StorageOptions output_storage;
   output_storage.uri = "output_bag";

   rosbag2_transport::RecordOptions record_options;
   record_options.all_topics = true;
   record_options.compression_format = "zstd";
   record_options.compression_mode = "message";

   std::vector<rosbag2_storage::StorageOptions> input_bags;
   input_bags.push_back(input_storage);

   std::vector<std::pair<rosbag2_storage::StorageOptions,
     rosbag2_transport::RecordOptions>> output_bags;
   output_bags.push_back({output_storage, record_options});

   rosbag2_transport::bag_rewrite(input_bags, output_bags);

The record options choose which topics go to the output (here ``all_topics``) and how it is
compressed.
The same function is behind ``ros2 bag convert``, which takes these options from a YAML file;
see the `ros2bag documentation <https://docs.ros.org/en/rolling/p/ros2bag/>`__.
