Reference
=========

.. contents:: On this page
   :local:
   :depth: 1

Nodes and executables
---------------------

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Component
     - Executable
     - Default node name
   * - ``rosbag2::Recorder``
     - ``ros2 run rosbag2 recorder``
     - ``rosbag2_recorder``
   * - ``rosbag2::Player``
     - ``ros2 run rosbag2 player``
     - ``rosbag2_player``

Both are in the ``rosbag2`` package and are built on the ``rosbag2_transport::Recorder`` and
``rosbag2_transport::Player`` classes of this package.
The ``rosbag2_transport::Recorder`` and ``rosbag2_transport::Player`` components, and the
``recorder`` and ``player`` executables of this package, are deprecated.

The recorder starts recording when it is created, and the player starts playing.
Both read their configuration from the parameters below when they are created; changing a
parameter later has no effect.

Parameters with a duration or a time take two integer parameters, ``.sec`` and ``.nsec``, for
example ``play.start_offset.sec`` and ``play.start_offset.nsec``.

Storage parameters
------------------

Used by the recorder and the player.
They fill a ``rosbag2_storage::StorageOptions``.

``storage.uri`` (default: ``""``)
   Bag to write or read.

``storage.storage_id`` (default: ``""``)
   Storage plugin, for example ``mcap`` or ``sqlite3``. Empty: ``mcap`` for recording, and detected from the bag for playing.

``storage.storage_config_uri`` (default: ``""``)
   Configuration file of the storage plugin.

``storage.storage_preset_profile`` (default: ``""``)
   Preset of the storage plugin.

``storage.max_bagfile_size`` (default: ``0``)
   Split the bag when a file reaches this size, in bytes. 0: no limit.

``storage.max_bagfile_duration`` (default: ``0``)
   Split the bag when a file reaches this duration, in seconds. 0: no limit.

``storage.max_bag_files`` (default: ``0``)
   Keep only this many files when splitting, deleting the oldest. 0: keep all.

``storage.max_cache_size`` (default: ``104857600``)
   Size of the write cache, in bytes. 0: write each message right away.

``storage.max_cache_duration`` (default: ``0``)
   Duration of the write cache, in seconds. 0: limited by size only.

``storage.snapshot_mode`` (default: ``false``)
   Keep messages in the cache and write them only on ``~/snapshot``.

``storage.custom_data`` (default: ``[]``)
   ``key=value`` strings stored in the metadata of the bag.

``storage.start_time_ns`` (default: ``-1``)
   Do not write messages before this time, in nanoseconds. -1: no limit.

``storage.end_time_ns`` (default: ``-1``)
   Do not write messages after this time, in nanoseconds. -1: no limit.

Recorder parameters
-------------------

They fill a ``rosbag2_transport::RecordOptions``.
Lists of names are given as YAML lists, for example ``-p record.topics:="['/a', '/b']"``.

``record.all_topics`` (default: ``false``)
   Record all topics.

``record.all_services`` (default: ``false``)
   Record all services, through their introspection topics.

``record.all_actions`` (default: ``false``)
   Record all actions.

``record.topics`` (default: ``[]``)
   Topics to record.

``record.topic_types`` (default: ``[]``)
   Record the topics of these message types.

``record.services`` (default: ``[]``)
   Services to record.

``record.actions`` (default: ``[]``)
   Actions to record.

``record.regex`` (default: ``""``)
   Record the topics, services and actions that match this regular expression.

``record.exclude_topics`` (default: ``[]``)
   Topics not to record.

``record.exclude_topic_types`` (default: ``[]``)
   Message types not to record.

``record.exclude_services`` (default: ``[]``)
   Services not to record.

``record.exclude_actions`` (default: ``[]``)
   Actions not to record.

``record.exclude_regex`` (default: ``""``)
   Do not record what matches this regular expression.

``record.static_topics_uri`` (default: ``""``)
   YAML file with topics and their types, to record without discovering them.
   Same format as ``--static-topics-path`` of ``ros2 bag record``.

``record.include_hidden_topics`` (default: ``false``)
   Also record hidden topics (a part of the name starts with ``_``).

``record.include_unpublished_topics`` (default: ``false``)
   Also subscribe to topics that have no publisher.

``record.ignore_leaf_topics`` (default: ``false``)
   Do not record topics that have no subscriber.

``record.is_discovery_disabled`` (default: ``false``)
   Only subscribe to the topics found when recording starts.

``record.topic_polling_interval`` (default: 1 ms)
   How often to look for new topics.

``record.node_prefix`` (default: ``""``)
   Deprecated and not used. Setting it logs a warning.

``record.input_serialization_format`` (default: ``"cdr"``)
   Serialization format of the received messages.

``record.output_serialization_format`` (default: ``"cdr"``)
   Serialization format written to the bag.

``record.compression_mode`` (default: ``""``)
   ``file``, ``message`` or empty for no compression.

``record.compression_format`` (default: ``""``)
   Compression format, for example ``zstd``.

``record.compression_queue_size`` (default: ``1``)
   Number of files or messages waiting to be compressed.

``record.compression_threads`` (default: ``0``)
   Number of compression threads.

``record.compression_threads_priority`` (default: ``0``)
   Priority of the compression threads (the nice value on Linux).

``record.qos_profile_overrides_path`` (default: ``""``)
   YAML file with the QoS of some topics.

``record.start_paused`` (default: ``false``)
   Start paused. Resume with ``~/resume``.

``record.disable_keyboard_controls`` (default: ``false``)
   Do not read the keyboard.

``record.repeat_transient_local`` (default: ``[]``)
   ``topic`` or ``topic=depth`` entries: write the last transient local messages of these topics again at the start of each new file.

``record.repeat_all_transient_local`` (default: ``0``)
   Do the same for all transient local topics, keeping this many messages. 0: off.

``record.statistics_max_publishing_rate`` (default: ``1.0``)
   Maximum rate, in Hz, of ``events/rosbag2_messages_lost``. 0: do not publish it.

The standard ``use_sim_time`` parameter makes the recorder use the time of ``/clock``.

Player parameters
-----------------

They fill a ``rosbag2_transport::PlayOptions``.

``play.rate`` (default: ``1.0``)
   Playback rate.

``play.start_paused`` (default: ``false``)
   Start paused. Resume with ``~/resume``.

``play.loop`` (default: ``false``)
   Play the bag again when it ends.

``play.delay`` (default: 0)
   Wait this long before playing.

``play.start_offset`` (default: 0)
   Start this long after the start of the bag.

``play.playback_duration`` (default: -1 s)
   Stop after playing this long. Negative: no limit.

``play.playback_until_timestamp`` (default: -1 ns)
   Stop at this time of the bag. Negative: no limit.

``play.topics_to_filter`` (default: ``[]``)
   Only play these topics.

``play.services_to_filter`` (default: ``[]``)
   Only play these services.

``play.actions_to_filter`` (default: ``[]``)
   Only play these actions.

``play.regex_to_filter`` (default: ``""``)
   Only play what matches this regular expression.

``play.exclude_topics_to_filter`` (default: ``[]``)
   Do not play these topics.

``play.exclude_services_to_filter`` (default: ``[]``)
   Do not play these services.

``play.exclude_actions_to_filter`` (default: ``[]``)
   Do not play these actions.

``play.exclude_regex_to_filter`` (default: ``""``)
   Do not play what matches this regular expression.

``play.qos_profile_overrides_path`` (default: ``""``)
   YAML file with the QoS of some topics.

``play.clock_publish_frequency`` (default: ``0.0``)
   Publish ``/clock`` at this rate, in Hz. 0: do not publish it.

``play.clock_publish_on_topic_publish`` (default: ``false``)
   Publish ``/clock`` each time a message is published.

``play.clock_trigger_topics`` (default: ``[]``)
   Only these topics publish ``/clock``. Empty: all.

``play.read_ahead_queue_size`` (default: ``1000``)
   Number of messages read ahead from the bag.

``play.node_prefix`` (default: ``""``)
   Deprecated and not used. Setting it logs a warning.

``play.wait_acked_timeout`` (default: -1 ns)
   Wait this long for each message to be acknowledged. Negative: do not wait.

``play.disable_loan_message`` (default: ``false``)
   Do not publish loaned messages.

``play.publish_service_request`` (default: ``false``)
   Call the recorded services instead of publishing their events.

``play.service_requests_source`` (default: ``SERVICE_INTROSPECTION``)
   Recorded requests to call: ``SERVICE_INTROSPECTION`` or ``CLIENT_INTROSPECTION``.

``play.send_actions_as_client`` (default: ``false``)
   Send the recorded action goals instead of publishing their events.

``play.message_order`` (default: ``RECEIVED_TIMESTAMP``)
   Order messages by the time they were received or sent: ``RECEIVED_TIMESTAMP`` or ``SENT_TIMESTAMP``.

``play.disable_keyboard_controls`` (default: ``false``)
   Do not read the keyboard.

``play.progress_bar_update_rate`` (default: ``3``)
   Updates per second of the progress bar. 0: no progress bar. Negative: on every message.

``play.progress_bar_separation_lines`` (default: ``2``)
   Empty lines between the output and the progress bar.

``play.topic_remapping_options`` is ignored; use the standard ``--ros-args -r`` remapping instead.

Recorder services
-----------------

In the namespace of the node, ``/rosbag2_recorder/...`` for the default name.
All types are in ``rosbag2_interfaces/srv``.

``~/pause`` (``Pause``)
   Stop writing messages. Also valid while stopped, to start the next recording paused.

``~/resume`` (``Resume``)
   Write messages again. Can wait for ``resume_time``.

``~/is_paused`` (``IsPaused``)
   Whether the recorder is paused.

``~/split_bagfile`` (``SplitBagfile``)
   Close the current file and continue in a new one. Can wait for ``split_time``.

``~/snapshot`` (``Snapshot``)
   Write the cache to a new file. Only with ``storage.snapshot_mode``.

``~/stop`` (``Stop``)
   Stop recording and close the bag. The node keeps running.

``~/record`` (``Record``)
   Start a new recording, to ``uri`` if given. Can wait for ``start_time``.

``~/start_discovery`` (``StartDiscovery``)
   Look for new topics again.

``~/stop_discovery`` (``StopDiscovery``)
   Stop looking for new topics.

``~/is_discovery_running`` (``IsDiscoveryRunning``)
   Whether the recorder is looking for new topics.

``~/get_subscribed_topics`` (``GetSubscribedTopics``)
   Topics the recorder is subscribed to.

The times in ``Resume``, ``SplitBagfile`` and ``Record`` are optional: zero means "now".
``resume_mode`` and ``split_mode`` say which clock the time is compared with: the time of the
node (``0``, the default), or the publish (``1``) or receive (``2``) time of the messages on
``tracking_topic_name``.

Player services
---------------

In the namespace of the node, ``/rosbag2_player/...`` for the default name.
All types are in ``rosbag2_interfaces/srv``.

``~/pause`` (``Pause``)
   Pause the playback.

``~/resume`` (``Resume``)
   Resume the playback.

``~/toggle_paused`` (``TogglePaused``)
   Pause or resume.

``~/is_paused`` (``IsPaused``)
   Whether the playback is paused.

``~/play_next`` (``PlayNext``)
   Publish the next message. Only while paused.

``~/burst`` (``Burst``)
   Publish the next ``num_messages`` messages at once, 0 for the rest of the bag. Only while paused.

``~/seek`` (``Seek``)
   Continue from ``time``, a time of the bag.

``~/get_rate`` (``GetRate``)
   Current playback rate.

``~/set_rate`` (``SetRate``)
   Change the playback rate. Must be greater than 0.

``~/stop`` (``Stop``)
   Stop the playback. The node keeps running.

``~/play`` (``Play``)
   Play again after the playback ended or was stopped, until ``playback_duration`` or ``playback_until_timestamp``.

Topics
------

The topics are relative to the namespace of the node.

``events/write_split`` (``rosbag2_interfaces/msg/WriteSplitEvent``)
   Recorder, when it closes a file.

``events/rosbag2_messages_lost`` (``rosbag2_interfaces/msg/MessagesLostEvent``)
   Recorder, when messages are lost.

``events/read_split`` (``rosbag2_interfaces/msg/ReadSplitEvent``)
   Player, when it moves to the next file.

``/clock`` (``rosgraph_msgs/msg/Clock``)
   Player, with ``play.clock_publish_frequency`` or ``play.clock_publish_on_topic_publish``.

C++ API
-------

The main classes and structures are:

* :cpp:class:`rosbag2_transport::Recorder`: records topics, services and actions to a
  ``rosbag2_cpp::Writer``.
* :cpp:class:`rosbag2_transport::Player`: plays a bag from one or more ``rosbag2_cpp::Reader``.
* :cpp:struct:`rosbag2_transport::RecordOptions` and :cpp:struct:`rosbag2_transport::PlayOptions`:
  the settings, with the same names as the parameters.
* :cpp:class:`rosbag2_transport::ReaderWriterFactory`: creates the reader or writer for the options.
* :cpp:func:`rosbag2_transport::bag_rewrite`: reads bags and writes new ones with other settings,
  as ``ros2 bag convert`` does.

See the generated C++ API pages for all members.
