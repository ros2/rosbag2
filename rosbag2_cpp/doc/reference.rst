Reference
=========

The full C++ API, generated from the headers, is in the API section of these docs.
This page summarizes the classes and options you use most.

Classes
-------

:cpp:class:`rosbag2_cpp::Writer`
   Creates a bag and writes messages to it.
   Uses ``writers::SequentialWriter`` unless another implementation is passed to the
   constructor, for example ``rosbag2_compression::SequentialCompressionWriter``.

:cpp:class:`rosbag2_cpp::Reader`
   Opens a bag and reads its messages.
   Uses ``readers::SequentialReader`` unless another implementation is passed to the constructor,
   for example ``rosbag2_compression::SequentialCompressionReader``.

:cpp:class:`rosbag2_cpp::Info`
   Reads the metadata of a bag, and counts the requests and responses of recorded services and
   actions (``read_service_and_action_info()``).

:cpp:class:`rosbag2_cpp::Reindexer`
   Writes ``metadata.yaml`` again from the files of a bag directory.

:cpp:struct:`rosbag2_cpp::ConverterOptions`
   ``input_serialization_format`` and ``output_serialization_format``, the second argument of
   ``open()``.

``rosbag2_cpp::bag_events``
   ``WriterEventCallbacks`` (``write_split_callback``, ``messages_lost_callback``) and
   ``ReaderEventCallbacks`` (``read_split_callback``), registered with ``add_event_callbacks()``.

The clocks (``PlayerClock``, ``TimeControllerClock``) and the message caches in ``cache/`` are
used by the player and the recorder of ``rosbag2_transport``.

Writer
------

``open(uri)`` / ``open(storage_options, converter_options)``
   Creates the bag. The bag directory must not exist.

``create_topic(topic_metadata)`` / ``create_topic(topic_metadata, message_definition)``
   Declares a topic, with its type, serialization format and QoS profiles.
   Writing a message on an unknown topic with the methods that take a type name creates it.
   Creating a topic again with the same type does nothing; with another type it throws
   ``std::invalid_argument``, because a topic in a bag has only one type.

``write(...)``
   - ``write(SerializedBagMessage)``: the topic must have been created.
   - ``write(SerializedBagMessage, topic, type, serialization_format = "cdr")``.
   - ``write(SerializedMessage, topic, type, time)`` and
     ``write(SerializedMessage, topic, type, recv_timestamp, send_timestamp)``.
   - ``write(message, topic, time)``: a typed message, serialized by the writer.

``split_bagfile()``
   Closes the current file and opens the next one.

``take_snapshot()``
   Writes the cache to the bag, when ``StorageOptions::snapshot_mode`` is enabled.

``close()``
   Writes ``metadata.yaml``. The destructor calls it too.

Reader
------

``open(uri)`` / ``open(storage_options, converter_options)``
   Opens an existing bag, a bag directory or a single storage file.

``has_next()``, ``read_next()``, ``read_next<MessageT>()``
   Iterate over the messages. ``read_next<MessageT>()`` deserializes into ``MessageT`` without
   checking the type of the topic.

``set_filter(storage_filter)``, ``reset_filter()``
   Read only some topics, services or actions.

``seek(timestamp)``
   Continue at the first message at or after ``timestamp``, in nanoseconds.

``set_read_order(read_order)``
   ``ReadOrder(ReadOrder::ReceivedTimestamp, true)`` reads in reverse order.

``get_metadata()``, ``get_all_topics_and_types()``, ``get_all_message_definitions()``
   Information about the bag.

Options from rosbag2_storage
----------------------------

These structures are defined in ``rosbag2_storage``.

``StorageOptions``
   ``uri``, ``storage_id`` (``mcap`` or ``sqlite3``; empty for the default),
   ``max_bagfile_size`` (bytes), ``max_bagfile_duration`` (seconds), ``max_bag_files``,
   ``max_cache_size``, ``max_cache_duration``, ``storage_preset_profile``,
   ``storage_config_uri``, ``snapshot_mode``, ``start_time_ns``, ``end_time_ns`` and
   ``custom_data``.

``StorageFilter``
   ``topics``, ``services_events``, ``actions_interfaces``, ``regex``, and the exclusions
   ``exclude_topics``, ``exclude_service_events``, ``exclude_actions_interfaces`` and
   ``regex_to_exclude``. Empty fields are ignored.

``TopicMetadata``
   ``name``, ``type``, ``serialization_format``, ``offered_qos_profiles`` and
   ``type_description_hash``.

``SerializedBagMessage``
   ``serialized_data``, ``recv_timestamp``, ``send_timestamp`` (nanoseconds), ``topic_name``,
   ``sequence_number`` and ``serialization_format``.

``BagMetadata``
   What ``metadata.yaml`` contains: ``storage_identifier``, ``files`` and
   ``relative_file_paths``, ``starting_time``, ``duration``, ``message_count``,
   ``topics_with_message_count``, the compression settings, ``custom_data`` and ``ros_distro``.

Bag files
---------

A bag is a directory with one or more storage files and ``metadata.yaml``.
The files are named ``<index>_<bag name>_<date>.<extension>``, for example
``0_my_bag_2026_12_17-12_15_30.mcap``.
The index starts at 0 and grows with each split.

Errors
------

The methods throw ``std::runtime_error``, or ``std::invalid_argument`` for the topic type error.
Some messages you may see:

``Bag is not open. Call open() before writing.``
   ``write()`` was called before ``open()``.

``Bag directory already exists (my_bag), can't overwrite existing bag``
   ``Writer::open()`` was given an existing directory.

``Topic '/x' already exists in the bag with type 'std_msgs/msg/Int32', it can't be written with type 'std_msgs/msg/String'``
   A message of another type was written on a topic that already exists, or the topic was created
   again with another type.

``Bag is at end. No next message.``
   ``read_next()`` was called when ``has_next()`` was false.

``No storage could be initialized for the input URI: does_not_exist``
   ``Reader::open()`` was given a path that doesn't exist, that no plugin can open, or a bag
   directory without ``metadata.yaml``.

``Could not find metadata in bag directory lost_bag``
   ``Info::read_metadata()`` (and ``ros2 bag info``) was given a bag directory without
   ``metadata.yaml``.

To open a bag directory that lost its ``metadata.yaml``, rebuild it with ``Reindexer`` or
``ros2 bag reindex``.
