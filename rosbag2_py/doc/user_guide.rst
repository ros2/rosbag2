Using rosbag2_py
================

``rosbag2_py`` is the Python API of `rosbag2 <https://github.com/ros2/rosbag2>`_.
It wraps the C++ libraries ``rosbag2_cpp`` and ``rosbag2_transport``, so a
Python program can do the same as ``ros2 bag``: write and read bags, record
and play topics, convert bags and repair them.

.. image:: images/api.png
   :alt: The main classes of rosbag2_py: SequentialWriter and SequentialReader
         work on bag files directly; Recorder and Player work with ROS topics;
         bag_rewrite, Reindexer and Info work on existing bags.

There are two groups of classes:

* **Bag files**: ``SequentialWriter`` and ``SequentialReader`` write and read
  messages directly.
  The messages are serialized bytes; ``rclpy.serialization`` converts them to
  and from Python messages.
  No ROS node is involved.
* **ROS topics**: ``Recorder`` and ``Player`` create a ROS node, like
  ``ros2 bag record`` and ``ros2 bag play``.

See :doc:`tutorials` for complete examples.

Options
-------

``StorageOptions``
   Where and how the bag is stored.
   The main fields are ``uri`` (the bag directory) and ``storage_id``
   (``mcap`` or ``sqlite3``; when empty, the default ``mcap`` is used when
   writing, and the format is detected when reading).
   It also sets how to split the bag (``max_bagfile_size``,
   ``max_bagfile_duration``), the time range to read (``start_time_ns``,
   ``end_time_ns``) and the storage configuration (``storage_preset_profile``,
   ``storage_config_uri``).

``ConverterOptions``
   The serialization format of the messages.
   ROS 2 uses ``cdr``; use it for both ``input_serialization_format`` and
   ``output_serialization_format``.

``RecordOptions`` and ``PlayOptions``
   The options of ``ros2 bag record`` and ``ros2 bag play``, for the
   ``Recorder`` and the ``Player``.

Writing
-------

1. Open a ``SequentialWriter`` with ``open(storage_options, converter_options)``.
2. Register each topic with ``create_topic(TopicMetadata(...))``, giving its id,
   name, type (for example ``std_msgs/msg/String``) and serialization format.
3. Write each message with ``write(topic_name, data, timestamp)``, where
   ``data`` is the serialized message (``rclpy.serialization.serialize_message``)
   and ``timestamp`` is in nanoseconds.
   A second form, ``write(topic_name, data, recv_timestamp, send_timestamp)``,
   stores the two timestamps separately.
4. Delete the writer, or call ``close()``, to finish the bag.
   This writes ``metadata.yaml``.

``SequentialCompressionWriter`` does the same and compresses the bag, with a
``CompressionOptions`` argument.

Reading
-------

1. Open a ``SequentialReader`` with ``open_uri(path)``, or with
   ``open(storage_options, converter_options)`` to choose the options.
2. ``get_all_topics_and_types()`` returns the ``TopicMetadata`` of every topic.
   ``rosidl_runtime_py.utilities.get_message(type)`` returns the Python class
   for a type.
3. Read with ``has_next()`` and ``read_next_ext()``, which returns
   ``(topic, data, recv_timestamp, send_timestamp)``.
   ``rclpy.serialization.deserialize_message(data, cls)`` converts the data to a
   message.
   The older ``read_next()``, which returned only the receive timestamp, has
   been removed.

Compressed bags must be read with ``SequentialCompressionReader``, which has
the same methods and also reads uncompressed bags, so it works for any bag.
``SequentialReader`` cannot decompress: it gives an error for a compressed bag.

To read only part of a bag:

* ``set_filter(StorageFilter(topics=[...]))`` reads only some topics.
  ``StorageFilter`` also accepts a regular expression and lists of topics,
  services and actions to include or exclude.
  ``reset_filter()`` removes the filter.
* ``seek(timestamp)`` jumps to the first message at or after a timestamp, in
  nanoseconds.
* ``set_read_order(ReadOrder(...))`` reads the messages by receive timestamp
  (the default), by publish timestamp or in file order, forward or in reverse.
  It returns ``False`` when the storage does not support the order: ``mcap``
  does not support the publish timestamp, and ``sqlite3`` supports only the
  receive timestamp.
  The reader keeps its position, so to read in reverse from the end, call
  ``seek()`` with the end time after setting the order.

``get_metadata()`` returns the ``BagMetadata``: start time, duration, number
of messages, files, and the topics with their number of messages.
The times are ``rclpy.time.Time`` and ``rclpy.duration.Duration``.

Recording and playing
---------------------

``Recorder(storage_options, record_options)`` and
``Player(storage_options, play_options)`` create a node, named
``rosbag2_recorder`` and ``rosbag2_player`` by default.

* ``start_spin()`` starts a thread that spins the node, so that its services
  (pause, resume, ...) work; ``stop_spin()`` stops it.
* ``Recorder.record()`` starts recording and returns; ``stop()`` finishes the
  bag.
  ``pause()`` and ``resume()`` control the recording.
* ``Player.play()`` starts playing and returns;
  ``wait_for_playback_to_finish()`` waits for the end, and ``stop()`` stops.
  ``pause()``, ``resume()``, ``play_next()``, ``burst(n)`` and ``seek(t)``
  control the playback.

Set ``disable_keyboard_controls`` in the options when the program does not
read the keyboard.

The ``record()`` and ``play()`` forms that take the options as arguments, and
the constructors without options, are deprecated.

Other operations
----------------

``bag_rewrite(input_options, input_config_file, output_config_file)``
   Converts bags, like ``ros2 bag convert``: merge, split by topic, change the
   storage or the compression, or cut a time range.
   Give the input bags either as a list of ``StorageOptions`` or as a YAML
   file (pass ``''`` for the other one); the output bags are always described
   in a YAML file.
   The format of the YAML files is described in the
   `rosbag2 README <https://github.com/ros2/rosbag2#converting-bags>`_.

``Reindexer().reindex(storage_options)``
   Rebuilds ``metadata.yaml`` from the storage files, for example when a
   recording was interrupted.

``Info().read_metadata(uri, storage_id)``
   Reads the ``BagMetadata`` of a bag without opening a reader.
   Pass ``''`` as ``storage_id`` to detect it.
   ``MetadataIo`` reads and writes ``metadata.yaml`` directly.

``get_registered_readers()``, ``get_registered_writers()`` and ``get_registered_compressors()``
   The storage and compression plugins that are installed, for example
   ``{'mcap', 'sqlite3'}`` and ``{'zstd'}``.
