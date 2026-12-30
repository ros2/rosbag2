Tutorials
=========

The tutorials use scripts that you save and run from the same directory.
Open a terminal and source your ROS 2 installation first.
Each tutorial uses the bag written in the first one.

.. contents::
   :local:

Writing a bag
-------------

1. Save this script as ``write_bag.py``.
   It writes ten ``std_msgs/msg/String`` messages on ``/chatter`` and ten
   ``geometry_msgs/msg/Point`` messages on ``/position``, one of each every
   0.1 s:

   .. code-block:: python
      :caption: write_bag.py

      import rosbag2_py
      from geometry_msgs.msg import Point
      from rclpy.serialization import serialize_message
      from std_msgs.msg import String

      writer = rosbag2_py.SequentialWriter()
      writer.open(
          rosbag2_py.StorageOptions(uri='my_bag', storage_id='mcap'),
          rosbag2_py.ConverterOptions(
              input_serialization_format='cdr', output_serialization_format='cdr'))

      writer.create_topic(rosbag2_py.TopicMetadata(
          id=0, name='/chatter', type='std_msgs/msg/String', serialization_format='cdr'))
      writer.create_topic(rosbag2_py.TopicMetadata(
          id=1, name='/position', type='geometry_msgs/msg/Point', serialization_format='cdr'))

      start = 1_700_000_000 * 10**9  # nanoseconds since the epoch
      for i in range(10):
          stamp = start + i * 100_000_000  # one message every 0.1 s
          writer.write('/chatter', serialize_message(String(data=f'Hello {i}')), stamp)
          writer.write('/position', serialize_message(Point(x=0.1 * i, y=0.0, z=0.0)), stamp)

      del writer  # closes the bag and writes metadata.yaml
      print('Wrote my_bag')

2. Run it:

   .. code-block:: console

      $ python3 write_bag.py
      Wrote my_bag

3. The bag is a directory with the storage file and ``metadata.yaml``.
   Check it with ``ros2 bag info``:

   .. code-block:: console

      $ ros2 bag info my_bag
      Files:             0_my_bag_2026_12_15-16_26_32.mcap
      Bag size:          5.5 KiB
      Storage id:        mcap
      ROS Distro:        rolling
      Duration:          0.900000000s
      Start:             Nov 14 2023 23:13:20.000000000 (1700000000.000000000)
      End:               Nov 14 2023 23:13:20.900000000 (1700000000.900000000)
      Messages:          20
      Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 10 | Serialization Format: cdr
                         Topic: /position | Type: geometry_msgs/msg/Point | Count: 10 | Serialization Format: cdr

   The bag has the timestamps given to ``write()``, not the time when the
   script ran.

Reading a bag
-------------

1. Save this script as ``read_bag.py``.
   It finds the message class of each topic and prints every message:

   .. code-block:: python
      :caption: read_bag.py

      import sys

      import rosbag2_py
      from rclpy.serialization import deserialize_message
      from rosidl_runtime_py.utilities import get_message

      bag = sys.argv[1] if len(sys.argv) > 1 else 'my_bag'
      reader = rosbag2_py.SequentialReader()
      reader.open_uri(bag)

      # Map each topic to the Python class of its messages.
      types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}

      while reader.has_next():
          topic, data, recv_stamp, send_stamp = reader.read_next_ext()
          msg = deserialize_message(data, types[topic])
          print(f'{recv_stamp} {topic}: {msg}')

2. Run it:

   .. code-block:: console

      $ python3 read_bag.py
      1700000000000000000 /chatter: std_msgs.msg.String(data='Hello 0')
      1700000000000000000 /position: geometry_msgs.msg.Point(x=0.0, y=0.0, z=0.0)
      1700000000100000000 /chatter: std_msgs.msg.String(data='Hello 1')
      1700000000100000000 /position: geometry_msgs.msg.Point(x=0.1, y=0.0, z=0.0)
      ...
      1700000000900000000 /position: geometry_msgs.msg.Point(x=0.9, y=0.0, z=0.0)

Reading part of a bag
---------------------

1. Save this script as ``filter_bag.py``.
   It reads only ``/chatter``, starting 0.5 s after the first message:

   .. code-block:: python
      :caption: filter_bag.py

      import rosbag2_py
      from rclpy.serialization import deserialize_message
      from std_msgs.msg import String

      reader = rosbag2_py.SequentialReader()
      reader.open_uri('my_bag')

      # Read only /chatter, starting 0.5 s after the first message.
      reader.set_filter(rosbag2_py.StorageFilter(topics=['/chatter']))
      start = reader.get_metadata().starting_time.nanoseconds
      reader.seek(start + 500_000_000)

      while reader.has_next():
          topic, data, recv_stamp, send_stamp = reader.read_next_ext()
          print(topic, deserialize_message(data, String).data)

2. Run it:

   .. code-block:: console

      $ python3 filter_bag.py
      /chatter Hello 5
      /chatter Hello 6
      /chatter Hello 7
      /chatter Hello 8
      /chatter Hello 9

Splitting a bag
---------------

``bag_rewrite`` converts bags, like ``ros2 bag convert``.
This tutorial splits the bag into two bags, one per topic, each with a
different storage.

1. Save the description of the output bags as ``split.yaml``:

   .. code-block:: yaml
      :caption: split.yaml

      output_bags:
      - uri: chatter_bag
        storage_id: sqlite3
        topics: [/chatter]
      - uri: position_bag
        storage_id: mcap
        topics: [/position]

2. Save this script as ``split_bag.py``:

   .. code-block:: python
      :caption: split_bag.py

      import rosbag2_py

      # Split my_bag into two bags, one per topic, as described in split.yaml.
      rosbag2_py.bag_rewrite(
          [rosbag2_py.StorageOptions(uri='my_bag')],
          input_config_file='',
          output_config_file='split.yaml')
      print('Done')

3. Run it, and check one of the new bags:

   .. code-block:: console

      $ python3 split_bag.py
      [INFO] [1765800000.000000000] [rosbag2_storage]: Opened database 'chatter_bag/0_chatter_bag_2026_12_15-16_26_33.db3' for READ_WRITE.
      Done

   .. code-block:: console

      $ ros2 bag info chatter_bag | grep -E "Storage id|Messages|Topic"
      Storage id:        sqlite3
      Messages:          10
      Topic information: Topic: /chatter | Type: std_msgs/msg/String | Count: 10 | Serialization Format: cdr

Checking and repairing a bag
----------------------------

1. Save this script as ``info_bag.py``.
   It reads the metadata of the bag, like ``ros2 bag info``:

   .. code-block:: python
      :caption: info_bag.py

      import rosbag2_py

      metadata = rosbag2_py.Info().read_metadata('my_bag', '')
      print('Storage:', metadata.storage_identifier)
      print('Duration:', metadata.duration.nanoseconds / 1e9, 's')
      print('Messages:', metadata.message_count)
      for info in metadata.topics_with_message_count:
          print(f'  {info.topic_metadata.name} ({info.topic_metadata.type}): {info.message_count}')

2. Run it:

   .. code-block:: console

      $ python3 info_bag.py
      Storage: mcap
      Duration: 0.9 s
      Messages: 20
        /position (geometry_msgs/msg/Point): 10
        /chatter (std_msgs/msg/String): 10

3. When a recording is interrupted, ``metadata.yaml`` may be missing and the
   bag cannot be opened.
   Save this script as ``reindex_bag.py``.
   It removes ``metadata.yaml`` to simulate that, and rebuilds it:

   .. code-block:: python
      :caption: reindex_bag.py

      import os

      import rosbag2_py

      # Simulate a bag whose recording was interrupted: remove its metadata.
      os.remove('my_bag/metadata.yaml')

      rosbag2_py.Reindexer().reindex(rosbag2_py.StorageOptions(uri='my_bag', storage_id='mcap'))
      print('metadata.yaml restored:', os.path.exists('my_bag/metadata.yaml'))

4. Run it, and check that the bag can be read again:

   .. code-block:: console

      $ python3 reindex_bag.py
      [INFO] [1765800000.000000000] [rosbag2_cpp]: Beginning reindexing bag in directory: "my_bag"
      [INFO] [1765800000.000000000] [rosbag2_cpp]: Reindexing complete.
      metadata.yaml restored: True

   .. code-block:: console

      $ python3 info_bag.py
      Storage: mcap
      Duration: 0.9 s
      Messages: 20
        /position (geometry_msgs/msg/Point): 10
        /chatter (std_msgs/msg/String): 10

Recording and playing
---------------------

``Recorder`` and ``Player`` work like ``ros2 bag record`` and
``ros2 bag play``.
This tutorial records the ``talker`` demo and plays the bag back to the
``listener`` demo.

1. Save this script as ``record.py``.
   It records ``/chatter`` for 5 seconds:

   .. code-block:: python
      :caption: record.py

      import time

      import rosbag2_py

      storage_options = rosbag2_py.StorageOptions(uri='talker_bag')
      record_options = rosbag2_py.RecordOptions()
      record_options.topics = ['/chatter']
      record_options.disable_keyboard_controls = True

      recorder = rosbag2_py.Recorder(storage_options, record_options)
      recorder.start_spin()
      recorder.record()
      print('Recording /chatter for 5 seconds')
      time.sleep(5)
      recorder.stop()
      recorder.stop_spin()
      print('Done')

2. Save this script as ``play.py``.
   It plays the bag twice as fast as it was recorded:

   .. code-block:: python
      :caption: play.py

      import rosbag2_py

      play_options = rosbag2_py.PlayOptions()
      play_options.rate = 2.0  # twice as fast as recorded
      play_options.delay = 1.0  # seconds to wait before playing, so subscribers can connect
      play_options.disable_keyboard_controls = True

      player = rosbag2_py.Player(rosbag2_py.StorageOptions(uri='talker_bag'), play_options)
      player.start_spin()
      player.play()
      player.wait_for_playback_to_finish()
      player.stop()
      player.stop_spin()
      print('Done')

   ``delay`` gives the subscribers time to connect to the new publishers;
   without it, the first messages can be lost.

3. In a first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

4. In a second terminal, record:

   .. code-block:: console

      $ python3 record.py
      ...
      Recording /chatter for 5 seconds
      [INFO] [1765800000.000000000] [rosbag2_recorder]: Recording stopped
      Done

5. Stop the talker with ``Ctrl+C`` and check the bag:

   .. code-block:: console

      $ ros2 bag info talker_bag | grep -E "Duration|Messages|Topic"
      Duration:          4.000172994s
      Messages:          5
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 5 | Serialization Format: cdr

6. In the first terminal, start the listener:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp listener

7. In the second terminal, play the bag:

   .. code-block:: console

      $ python3 play.py
      ...
      Done

   The listener prints the five recorded messages, one every 0.5 s:

   .. code-block:: console

      [INFO] [1765800000.000000000] [listener]: I heard: [Hello World: 2]
      [INFO] [1765800000.500000000] [listener]: I heard: [Hello World: 3]
      [INFO] [1765800001.000000000] [listener]: I heard: [Hello World: 4]
      [INFO] [1765800001.500000000] [listener]: I heard: [Hello World: 5]
      [INFO] [1765800002.000000000] [listener]: I heard: [Hello World: 6]

8. Stop the listener with ``Ctrl+C``.
