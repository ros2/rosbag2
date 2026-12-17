Tutorials
=========

The tutorials record the ``talker`` of the ``demo_nodes_py`` package.
Run each command in its own terminal and source your ROS 2 installation in
each one.
The file names, times and message counts in the outputs depend on when and
how long you record.

To look inside the files, install the ``sqlite3`` command:

.. code-block:: console

   $ sudo apt install sqlite3

.. contents::
   :local:

Recording a bag and looking inside
----------------------------------

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_py talker

2. In a second terminal, record a few seconds and stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -s sqlite3 -o talker_bag --topics /chatter
      ...
      [INFO] [1797506138.646240654] [rosbag2_storage]: Opened database 'talker_bag/0_talker_bag_2026_12_17-12_15_38.db3' for READ_WRITE.
      ...

3. Look at the bag:

   .. code-block:: console

      $ ls talker_bag
      0_talker_bag_2026_12_17-12_15_38.db3  metadata.yaml
      $ ros2 bag info talker_bag
      Files:             0_talker_bag_2026_12_17-12_15_38.db3
      Bag size:          29.3 KiB
      Storage id:        sqlite3
      ROS Distro:        rolling
      Duration:          4.999957062s
      Start:             Dec 17 2026 12:15:38.764916440 (1797506138.764916440)
      End:               Dec 17 2026 12:15:43.764873502 (1797506143.764873502)
      Messages:          6
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 6 | Serialization Format: cdr
      Services:          0
      Service information:
      Actions:           0
      Action information:

4. List the tables of the ``.db3`` file and how they are defined:

   .. code-block:: console

      $ sqlite3 talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 ".tables"
      message_definitions  metadata             topics
      messages             schema
      $ sqlite3 talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 ".schema"
      CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL);
      CREATE TABLE metadata(id INTEGER PRIMARY KEY,metadata_version INTEGER NOT NULL,metadata TEXT NOT NULL);
      CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL,type_description_hash TEXT NOT NULL);
      CREATE TABLE message_definitions(id INTEGER PRIMARY KEY,topic_type TEXT NOT NULL,encoding TEXT NOT NULL,encoded_message_definition TEXT NOT NULL,type_description_hash TEXT NOT NULL);
      CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,timestamp INTEGER NOT NULL, data BLOB NOT NULL);
      CREATE INDEX timestamp_idx ON messages (timestamp ASC);

5. Query the tables.
   ``-header -column`` makes the output easier to read.

   .. code-block:: console

      $ sqlite3 -header -column talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 "SELECT * FROM schema;"
      schema_version  ros_distro
      --------------  ----------
      4               rolling
      $ sqlite3 -header -column talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 "SELECT id, name, type, serialization_format FROM topics;"
      id  name      type                           serialization_format
      --  --------  -----------------------------  --------------------
      1   /chatter  example_interfaces/msg/String  cdr
      $ sqlite3 -header -column talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 "SELECT id, topic_id, timestamp, length(data) FROM messages LIMIT 3;"
      id  topic_id  timestamp            length(data)
      --  --------  -------------------  ------------
      1   1         1797506138764916440  24
      2   1         1797506139764828669  24
      3   1         1797506140764878466  24

   Each message is a row with its topic, its receive time in nanoseconds,
   and 24 bytes of serialized data.

6. The type definitions and the metadata are also in the file:

   .. code-block:: text

      $ sqlite3 talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 "SELECT encoded_message_definition FROM message_definitions;"
      # This is an example message of using a primitive datatype, string.
      # If you want to test with this that's fine, but if you are deploying
      # it into a system you should create a semantically meaningful message type.
      # If you want to embed it in another message, use the primitive data type instead.
      string data

      $ sqlite3 -header -column talker_bag/0_talker_bag_2026_12_17-12_15_38.db3 "SELECT id, metadata_version, length(metadata) FROM metadata;"
      id  metadata_version  length(metadata)
      --  ----------------  ----------------
      1   9                 497
      2   9                 1213

   The first metadata row was written when the recording started, and the
   second one when it stopped.

Keep the talker running for the next tutorials.

Reading the messages with Python
--------------------------------

A ``.db3`` file can be read without the rosbag2 libraries.
This script uses the ``sqlite3`` module of Python to read the rows, and
``rclpy`` to turn the serialized data back into messages.

1. Save it as ``read_db3.py``:

   .. literalinclude:: examples/read_db3.py
      :language: python
      :lines: 15-

2. Run it with the file of the previous tutorial:

   .. code-block:: console

      $ python3 read_db3.py talker_bag/0_talker_bag_2026_12_17-12_15_38.db3
      1797506138764916440 /chatter: example_interfaces.msg.String(data='Hello World: 1')
      1797506139764828669 /chatter: example_interfaces.msg.String(data='Hello World: 2')
      1797506140764878466 /chatter: example_interfaces.msg.String(data='Hello World: 3')
      1797506141764828292 /chatter: example_interfaces.msg.String(data='Hello World: 4')
      1797506142764764340 /chatter: example_interfaces.msg.String(data='Hello World: 5')
      1797506143764873502 /chatter: example_interfaces.msg.String(data='Hello World: 6')

To read bags in any storage format, with all the features of ``ros2 bag``,
use ``rosbag2_py`` instead.

Recording that survives a crash
-------------------------------

This tutorial records with the ``resilient`` preset and stops the recorder
as if it had crashed.

1. In the second terminal, record with the ``resilient`` preset:

   .. code-block:: console

      $ ros2 bag record -s sqlite3 -o crash_bag --topics /chatter --storage-preset-profile resilient

2. After a few seconds, in a third terminal, kill the recorder so that it
   cannot close the bag:

   .. code-block:: console

      $ pkill -9 -f "ros2 bag record"

3. Look at the bag directory.
   There is no ``metadata.yaml``, and the ``.db3-wal`` and ``.db3-shm`` files of
   WAL mode are still there:

   .. code-block:: console

      $ ls crash_bag
      0_crash_bag_2026_12_17-12_15_52.db3  0_crash_bag_2026_12_17-12_15_52.db3-shm  0_crash_bag_2026_12_17-12_15_52.db3-wal
      $ ros2 bag info crash_bag
      Could not find metadata in bag directory crash_bag

4. Rebuild ``metadata.yaml`` from the database:

   .. code-block:: console

      $ ros2 bag reindex crash_bag
      [INFO] [1797506159.140212993] [rosbag2_cpp]: Beginning reindexing bag in directory: "crash_bag"
      [INFO] [1797506159.141622768] [rosbag2_storage]: Opened database 'crash_bag/0_crash_bag_2026_12_17-12_15_52.db3' for READ_ONLY.
      [INFO] [1797506159.141959067] [rosbag2_cpp]: Reindexing complete.
      $ ros2 bag info crash_bag
      Files:             0_crash_bag_2026_12_17-12_15_52.db3
      Bag size:          141.8 KiB
      ...
      Messages:          5
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 5 | Serialization Format: cdr
      ...

   All the messages up to the crash are in the bag.

5. The messages are still in the ``.db3-wal`` file.
   Move them into the ``.db3`` file before copying the bag:

   .. code-block:: console

      $ sqlite3 crash_bag/0_crash_bag_2026_12_17-12_15_52.db3 "PRAGMA journal_mode=DELETE;"
      delete
      $ ls crash_bag
      0_crash_bag_2026_12_17-12_15_52.db3  metadata.yaml

With the default preset, ``ros2 bag reindex`` works the same way, but a crash
in the middle of a write can damage the file.

Choosing the SQLite settings in a file
--------------------------------------

1. Save these settings as ``safe_write.yaml``: WAL mode, and wait for the
   disk after each transaction.
   It has a ``read`` section too, so it can also be given to
   ``ros2 bag play``.

   .. literalinclude:: examples/safe_write.yaml
      :language: yaml

2. In the second terminal, record with these settings:

   .. code-block:: console

      $ ros2 bag record -s sqlite3 -o safe_bag --topics /chatter --storage-config-file safe_write.yaml

   While it records, list the bag directory in the third terminal.
   The WAL files are there:

   .. code-block:: console

      $ ls safe_bag
      0_safe_bag_2026_12_17-13_43_03.db3  0_safe_bag_2026_12_17-13_43_03.db3-shm  0_safe_bag_2026_12_17-13_43_03.db3-wal

3. Stop the recording with ``Ctrl+C``.
   The messages are now in the ``.db3`` file, and the file is back in the
   default journal mode:

   .. code-block:: console

      $ ls safe_bag
      0_safe_bag_2026_12_17-13_43_03.db3  metadata.yaml
      $ sqlite3 safe_bag/0_safe_bag_2026_12_17-13_43_03.db3 "PRAGMA journal_mode;"
      delete

To see what the settings cost, this script writes the same 1 KB messages
with ``none``, with ``resilient`` and with ``safe_write.yaml``, and prints
how many messages per second each one writes.

1. Save it as ``write_speed.py`` in the same directory as ``safe_write.yaml``:

   .. literalinclude:: examples/write_speed.py
      :language: python
      :lines: 15-

2. Run it with the default cache of ``ros2 bag record``:

   .. code-block:: console

      $ python3 write_speed.py
      none               554097 messages/s
      resilient          252792 messages/s
      safe_write.yaml    244590 messages/s

3. Run it again without cache, like ``ros2 bag record --max-cache-size 0``.
   Each message is then its own transaction:

   .. code-block:: console

      $ python3 write_speed.py 2000 0
      none                89076 messages/s
      resilient            8887 messages/s
      safe_write.yaml      1667 messages/s

   The numbers depend on the disk, but waiting for the disk after each message
   (``synchronous = FULL``) is always much slower.

Splitting a recording
---------------------

1. Stop the talker with ``Ctrl+C``.
   In the first terminal, publish images of 160×120 pixels instead:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p frequency:=10.0 -p width:=160 -p height:=120

2. In the second terminal, try a size limit below the SQLite minimum:

   .. code-block:: console

      $ ros2 bag record -s sqlite3 -o split_small --topics /image -b 50000
      ...
      Invalid bag splitting size given. Please provide a value greater than 86016. Specified value of 50000

3. Record with files of 500000 bytes, and stop with ``Ctrl+C`` after a few
   seconds:

   .. code-block:: console

      $ ros2 bag record -s sqlite3 -o split_bag --topics /image -b 500000
      ...
      [INFO] [1797506199.134279028] [rosbag2_storage]: Opened database 'split_bag/0_split_bag_2026_12_17-12_16_39.db3' for READ_WRITE.
      [INFO] [1797506200.156011832] [rosbag2_storage]: Opened database 'split_bag/1_split_bag_2026_12_17-12_16_40.db3' for READ_WRITE.
      [INFO] [1797506201.057381110] [rosbag2_storage]: Opened database 'split_bag/2_split_bag_2026_12_17-12_16_41.db3' for READ_WRITE.
      ...

4. Look at the files:

   .. code-block:: console

      $ ls -l split_bag
      ... 552960 ... 0_split_bag_2026_12_17-12_16_39.db3
      ... 552960 ... 1_split_bag_2026_12_17-12_16_40.db3
      ... 552960 ... 2_split_bag_2026_12_17-12_16_41.db3
      ... 552960 ... 3_split_bag_2026_12_17-12_16_41.db3
      ... 561152 ... 4_split_bag_2026_12_17-12_16_42.db3
      ... 561152 ... 5_split_bag_2026_12_17-12_16_43.db3
      ... 208896 ... 6_split_bag_2026_12_17-12_16_44.db3
      ...   2720 ... metadata.yaml

   Each file is a little bigger than 500000 bytes, because the size is
   checked after the batch of images is written.
   ``ros2 bag play split_bag`` plays all the files in order.

5. Stop ``cam2image`` with ``Ctrl+C``.

Converting to MCAP
------------------

``ros2 bag convert`` writes a new bag with other settings, also in another
storage.

1. Save the options of the new bag as ``to_mcap.yaml``.
   ``all_topics: true`` is needed: without a topic selection, the new bag is
   empty.

   .. literalinclude:: examples/to_mcap.yaml
      :language: yaml

2. Convert the bag of the first tutorial:

   .. code-block:: console

      $ ros2 bag convert -i talker_bag -o to_mcap.yaml
      [INFO] [1797506209.244106721] [rosbag2_storage]: Opened database 'talker_bag/0_talker_bag_2026_12_17-12_15_38.db3' for READ_ONLY.
      $ ros2 bag info talker_bag_mcap
      Files:             0_talker_bag_mcap_2026_12_17-12_16_49.mcap
      Bag size:          5.4 KiB
      Storage id:        mcap
      ...
      Messages:          6
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 6 | Serialization Format: cdr
      ...

   The new bag has the same 6 messages.
   To convert an MCAP bag to SQLite, use ``storage_id: sqlite3`` in the
   output options.
