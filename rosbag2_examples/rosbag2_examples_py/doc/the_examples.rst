The examples
============

Each section shows how to run one example, what it prints, how to look at the bag it writes, and
the part of its code that uses the `rosbag2_py <https://docs.ros.org/en/rolling/p/rosbag2_py/>`_
API.
The ``rosbag2_py`` documentation explains that API in detail.

Run the examples from an empty directory such as ``~/bags``: they write their bags in the current
directory, and they stop with ``Bag directory already exists`` if a bag with the same name is
already there.

.. contents:: Examples
   :local:
   :depth: 1

simple_bag_recorder
-------------------

A node that subscribes to ``/chatter`` and writes every ``std_msgs/msg/String`` it receives to
``my_bag``.
:doc:`getting_started` runs it with the ``demo_nodes_py`` talker.

The node opens a ``SequentialWriter`` with the ``sqlite3`` storage plugin and creates the topic
before it subscribes:

.. code-block:: python
   :caption: simple_bag_recorder.py

   def __init__(self):
       super().__init__('simple_bag_recorder')
       self.writer = rosbag2_py.SequentialWriter()

       storage_options = rosbag2_py.StorageOptions(
           uri='my_bag',
           storage_id='sqlite3')
       converter_options = rosbag2_py.ConverterOptions('', '')
       self.writer.open(storage_options, converter_options)

       topic_info = rosbag2_py.TopicMetadata(
           id=0,
           name='/chatter',
           type='std_msgs/msg/String',
           serialization_format='cdr')
       self.writer.create_topic(topic_info)

       self.subscription = self.create_subscription(
           String,
           'chatter',
           self.topic_callback,
           10)
       self.subscription

Each message is serialized and written with the time it was received:

.. code-block:: python
   :caption: simple_bag_recorder.py

   def topic_callback(self, msg):
       self.writer.write(
           '/chatter',
           serialize_message(msg),
           self.get_clock().now().nanoseconds)

The writer is closed, and ``metadata.yaml`` written, when the node is destroyed after
:kbd:`Ctrl+C`.
The topic is stored as ``/chatter``, the name given to ``TopicMetadata``, the same name that
``ros2 bag record`` uses.

simple_bag_reader
-----------------

A node that opens the bag given on the command line and publishes the ``/chatter`` messages from it
on ``/chatter``, one every 100 ms, and stops after the last one.
:doc:`getting_started` runs it on the bag written by ``simple_bag_recorder``.

.. code-block:: python
   :caption: simple_bag_reader.py

   class SimpleBagReader(Node):

       def __init__(self, bag_filename):
           super().__init__('simple_bag_reader')
           self.reader = rosbag2_py.SequentialReader()
           # An empty storage_id lets rosbag2 detect the storage plugin (sqlite3 or mcap).
           storage_options = rosbag2_py.StorageOptions(
               uri=bag_filename,
               storage_id='')
           converter_options = rosbag2_py.ConverterOptions('', '')
           self.reader.open(storage_options, converter_options)

           topic_types = {t.name: t.type for t in self.reader.get_all_topics_and_types()}
           if '/chatter' not in topic_types:
               raise RuntimeError(f"The bag '{bag_filename}' has no /chatter topic")
           msg_type = get_message(topic_types['/chatter'])

           self.publisher = self.create_publisher(msg_type, '/chatter', 10)
           self.timer = self.create_timer(0.1, self.timer_callback)
           self.done = Future()

       def timer_callback(self):
           while self.reader.has_next():
               msg = self.reader.read_next_ext()
               if msg[0] != '/chatter':
                   continue
               self.publisher.publish(msg[1])
               self.get_logger().info('Publish serialized data to ' + msg[0])
               return
           self.get_logger().info('No more messages, stopping.')
           self.timer.cancel()
           self.done.set_result(True)

The reader leaves ``storage_id`` empty, so ``rosbag2_py`` detects the storage plugin from the bag:
it reads ``sqlite3`` bags, such as the ones from ``simple_bag_recorder``, and ``mcap`` bags, such
as the ones from ``ros2 bag record``.

The publisher uses the type that the bag stores for ``/chatter``, found with
``get_all_topics_and_types()``.
For a bag recorded with ``ros2 bag record`` from the ``demo_nodes_py`` talker that type is
``example_interfaces/msg/String``, so echo it with that type:

.. code-block:: bash

   ros2 topic echo /chatter example_interfaces/msg/String

``read_next_ext()`` returns the topic name, the serialized message and its timestamps.
The serialized message is published as it is, without deserializing it: ``Publisher.publish()``
accepts the serialized bytes.
Messages of other topics are skipped.
When the bag has no more messages, the timer is cancelled and the ``done`` future completes, which
ends ``spin_until_future_complete()`` in ``main()``:

.. code-block:: python
   :caption: simple_bag_reader.py

   def main():
       args = remove_ros_args(sys.argv)
       if len(args) != 2:
           print('usage: simple_bag_reader <bag>', file=sys.stderr)
           return 2
       try:
           with rclpy.init():
               sbr = SimpleBagReader(args[1])
               rclpy.spin_until_future_complete(sbr, sbr.done)
       except (KeyboardInterrupt, ExternalShutdownException):
           pass
       except RuntimeError as e:
           print(e, file=sys.stderr)
           return 1

Without an argument the reader prints ``usage: simple_bag_reader <bag>``.
For a bag that doesn't exist, or has no ``/chatter`` topic, it prints the error and exits with
code 1, for example:

.. code-block:: text

   The bag 'big_synthetic_bag' has no /chatter topic

data_generator_node
-------------------

A node that writes an increasing counter (``example_interfaces/msg/Int32``) to
``timed_synthetic_bag`` once a second, from a timer.
It writes the bag directly, without publishing or subscribing.

.. code-block:: bash

   ros2 run rosbag2_examples_py data_generator_node

The node prints nothing.
Stop it with :kbd:`Ctrl+C` after a few seconds and look at the bag:

.. code-block:: bash

   ros2 bag info timed_synthetic_bag

.. code-block:: text

   Files:             0_timed_synthetic_bag_2026_12_17-15_36_21.mcap
   Bag size:          3.8 KiB
   Storage id:        mcap
   ROS Distro:        rolling
   Duration:          3.998446921s
   Start:             Dec 17 2026 15:36:22.978171374 (1797518182.978171374)
   End:               Dec 17 2026 15:36:26.976618295 (1797518186.976618295)
   Messages:          5
   Topic information: Topic: synthetic | Type: example_interfaces/msg/Int32 | Count: 5 | Serialization Format: cdr
   Services:          0
   Service information:
   Actions:           0
   Action information:

This bag uses the ``mcap`` storage plugin:

.. code-block:: python
   :caption: data_generator_node.py

   class DataGeneratorNode(Node):

       def __init__(self):
           super().__init__('data_generator_node')
           self.data = Int32()
           self.data.data = 0
           self.writer = rosbag2_py.SequentialWriter()

           storage_options = rosbag2_py.StorageOptions(
               uri='timed_synthetic_bag',
               storage_id='mcap')
           converter_options = rosbag2_py.ConverterOptions('', '')
           self.writer.open(storage_options, converter_options)

           topic_info = rosbag2_py.TopicMetadata(
               id=0,
               name='synthetic',
               type='example_interfaces/msg/Int32',
               serialization_format='cdr')
           self.writer.create_topic(topic_info)

           self.timer = self.create_timer(1, self.timer_callback)

       def timer_callback(self):
           self.writer.write(
               'synthetic',
               serialize_message(self.data),
               self.get_clock().now().nanoseconds)
           self.data.data += 1

data_generator_executable
-------------------------

A script, without a node, that writes 100 counter messages to ``big_synthetic_bag`` in one go.
It gives each message a timestamp one second after the previous one, so the bag lasts 99 seconds
even though it is written in a fraction of a second.

.. code-block:: bash

   ros2 run rosbag2_examples_py data_generator_executable

.. code-block:: text

   [INFO] [1797518187.944060532] [rosbag2_storage]: Opened database 'big_synthetic_bag/0_big_synthetic_bag_2026_12_17-15_36_27.db3' for READ_WRITE.
   Generated data saved into the 'big_synthetic_bag'

.. code-block:: bash

   ros2 bag info big_synthetic_bag

.. code-block:: text

   Files:             0_big_synthetic_bag_2026_12_17-15_36_27.db3
   Bag size:          28.8 KiB
   Storage id:        sqlite3
   ROS Distro:        rolling
   Duration:          99.000000000s
   Start:             Dec 17 2026 15:36:27.944449131 (1797518187.944449131)
   End:               Dec 17 2026 15:38:06.944449131 (1797518286.944449131)
   Messages:          100
   Topic information: Topic: synthetic | Type: example_interfaces/msg/Int32 | Count: 100 | Serialization Format: cdr
   Services:          0
   Service information:
   Actions:           0
   Action information:

The timestamps come from a ``Clock`` and a ``Duration`` added in the loop.
No ``rclpy.init()`` is needed, because nothing is published:

.. code-block:: python
   :caption: data_generator_executable.py

   def main():
       writer = rosbag2_py.SequentialWriter()

       storage_options = rosbag2_py.StorageOptions(
           uri='big_synthetic_bag',
           storage_id='sqlite3')
       converter_options = rosbag2_py.ConverterOptions('', '')
       writer.open(storage_options, converter_options)

       topic_info = rosbag2_py.TopicMetadata(
           id=0,
           name='synthetic',
           type='example_interfaces/msg/Int32',
           serialization_format='cdr')
       writer.create_topic(topic_info)

       time_stamp = Clock().now()
       for ii in range(0, 100):
           data = Int32()
           data.data = ii
           writer.write(
               'synthetic',
               serialize_message(data),
               time_stamp.nanoseconds)
           time_stamp += Duration(seconds=1)
       writer.close()
       print("Generated data saved into the '%s'" % storage_options.uri)

``ros2 bag play`` respects those timestamps, so playing the bag takes 99 seconds.
To check its contents faster, play it at 10 times the speed.
In a first terminal:

.. code-block:: bash

   ros2 topic echo /synthetic example_interfaces/msg/Int32

In a second terminal:

.. code-block:: bash

   ros2 bag play big_synthetic_bag --rate 10

After about 10 seconds the first terminal ends with:

.. code-block:: text

   data: 98
   ---
   data: 99
   ---

compressed_bag_recorder
-----------------------

The same recorder as ``simple_bag_recorder``, but each message is compressed with zstd before it is
written.
It also writes ``my_bag``, so run it in another directory, or remove the bag from
``simple_bag_recorder`` first.

In a first terminal:

.. code-block:: bash

   ros2 run rosbag2_examples_py compressed_bag_recorder

.. code-block:: text

   [INFO] [1797518215.769715091] [rosbag2_storage]: Opened database 'my_bag/0_my_bag_2026_12_17-15_36_55.db3' for READ_WRITE.

In a second terminal, start the talker, and stop both after a few messages:

.. code-block:: bash

   ros2 run demo_nodes_py talker

The compression settings are stored in ``metadata.yaml``:

.. code-block:: bash

   grep compression my_bag/metadata.yaml

.. code-block:: text

     compression_format: zstd
     compression_mode: MESSAGE

The only difference from ``simple_bag_recorder`` is the writer, a ``SequentialCompressionWriter``
created with ``CompressionOptions``:

.. code-block:: python
   :caption: compressed_bag_recorder.py

   compression_options = rosbag2_py.CompressionOptions(
       compression_format='zstd',
       compression_mode=rosbag2_py.CompressionMode.MESSAGE)

   storage_options = rosbag2_py.StorageOptions(
       uri='my_bag',
       storage_id='sqlite3')
   converter_options = rosbag2_py.ConverterOptions('', '')

   self.compressed_writer = rosbag2_py.SequentialCompressionWriter(compression_options)
   self.compressed_writer.open(storage_options, converter_options)

With ``MESSAGE`` mode each message is compressed on its own, so the ``.db3`` file can still be
opened, but the message data in it is zstd data.
The talker's messages are so short that the compressed ones are larger: 32 bytes instead of 23.
``ros2 bag play`` decompresses the messages, so the compressed bag plays like the plain one.
See `rosbag2_compression <https://docs.ros.org/en/rolling/p/rosbag2_compression/>`_ for the
compression modes.

rosbag2csv
----------

A command line tool that writes every message of a bag to a CSV file, with one row per message.
It takes the bag with ``-i`` and writes ``<bag>.csv`` next to it:

.. code-block:: bash

   ros2 run rosbag2_examples_py rosbag2csv -i big_synthetic_bag

.. code-block:: text

   [INFO] [1797518253.390284725] [rosbag2_storage]: Opened database 'big_synthetic_bag/0_big_synthetic_bag_2026_12_17-15_36_27.db3' for READ_ONLY.

.. code-block:: bash

   head -7 big_synthetic_bag.csv

.. code-block:: text

   topic_name,topic_type,timestamp_ns,data
   synthetic,Int32,1797518187944449131,"data: 0
   "
   synthetic,Int32,1797518188944449131,"data: 1
   "
   synthetic,Int32,1797518189944449131,"data: 2
   "

The ``data`` column holds the message as YAML, so each value ends with a line break and a row can
span several lines.
The ``topic_type`` column has the message class name, ``Int32``.

The reader doesn't set a storage plugin, so it reads both ``sqlite3`` and ``mcap`` bags.
It looks up the type of every topic and deserializes each message with it:

.. code-block:: python
   :caption: rosbag2csv.py

   def read_messages(input_bag: str):
       reader = rosbag2_py.SequentialReader()
       reader.open(
           rosbag2_py.StorageOptions(uri=input_bag),
           rosbag2_py.ConverterOptions('', ''),
       )

       topic_types = reader.get_all_topics_and_types()

       # Create a map for quicker lookup
       type_map = {topic_types[i].name: topic_types[i].type for i in range(len(topic_types))}

       while reader.has_next():
           topic, data, timestamp, _ = reader.read_next_ext()
           msg_type = get_message(type_map[topic])
           msg = deserialize_message(data, msg_type)
           yield topic, msg, timestamp
       del reader

``SequentialReader`` returns the message data as it is stored, so ``rosbag2csv`` reads bags without
compression.
