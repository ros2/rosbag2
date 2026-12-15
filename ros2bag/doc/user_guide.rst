Using ros2 bag
==============

``ros2bag`` provides the ``ros2 bag`` command, to record the messages of a
running system into a *bag* and to play them back later.

.. image:: images/record_play.png
   :width: 230px
   :alt: ros2 bag record subscribes to topics, services and actions, keeps the
         messages in a cache and writes them to a bag directory.
         ros2 bag play reads one or more bags and publishes the messages again.

A bag is a directory with:

* ``metadata.yaml``, with the topics, message counts and times;
* one or more storage files, ``.mcap`` (the default) or ``.db3``.

.. contents:: Verbs
   :local:
   :depth: 1

record
------

Record messages into a new bag:

.. code-block:: console

   $ ros2 bag record --topics /chatter /rosout
   $ ros2 bag record -a

At least one selection option is required.
Press ``Ctrl+C`` to stop.

``-o, --output``
   Directory of the new bag.
   By default ``rosbag2_<date>-<time>`` in the current directory.
   The directory must not exist.

``-s, --storage``
   Storage format, ``mcap`` (default) or ``sqlite3``.
   ``ros2 bag list storage`` shows the installed ones.

Selecting what to record
^^^^^^^^^^^^^^^^^^^^^^^^

``--topics``, ``--services``, ``--actions``
   Lists of names to record, separated by spaces.
``--topic-types``
   Record every topic with one of these message types.
``-a, --all``
   Record all topics, services and actions.
``--all-topics``, ``--all-services``, ``--all-actions``
   Record all of one kind.
``-e, --regex``
   Record the topics, services and actions whose name matches a regular
   expression.
``--exclude-regex``, ``--exclude-topics``, ``--exclude-topic-types``, ``--exclude-services``, ``--exclude-actions``
   Remove names from a selection made with ``--all*``, ``--regex`` or
   ``--topic-types``.
``--static-topics-path``
   A YAML file with topic names and types to subscribe to, even when they
   have no publisher yet:

   .. code-block:: yaml

      static_topics_and_types_list:
       - [/chatter, std_msgs/msg/String]

``--include-hidden-topics``
   Also record hidden topics, whose name has a part starting with ``_``.
``--include-unpublished-topics``
   Also record topics that have subscribers but no publisher.
``--ignore-leaf-topics``
   Do not record topics that have no subscriber.

Services and actions are recorded through their introspection topics, so
service introspection must be enabled in the nodes (see
`About service introspection <https://docs.ros.org/en/rolling/Concepts/Basic/About-Service-Introspection.html>`_).

Discovery
^^^^^^^^^

By default the recorder looks for new topics every 100 ms (``-p,
--polling-interval``), so topics that appear later are also recorded.
``--no-discovery`` records only the topics present at the start.

Splitting
^^^^^^^^^

``-b, --max-bag-size``
   Start a new file when the current one reaches this size, in bytes.
   The minimum depends on the storage: 1024 bytes for MCAP, 86016 for SQLite.
``-d, --max-bag-duration``
   Start a new file after this many seconds.
``--max-bag-files``
   Keep only the last N files, deleting the oldest ones (circular logging).
   Requires one of the two options above.

When both size and duration are set, the file is split at the first limit
reached.

``--repeat-transient-local TOPIC[=DEPTH]`` and ``--repeat-all-transient-local [DEPTH]``
   Write the last messages of transient local topics (for example ``/map``
   or ``/tf_static``) again at the start of each new file and of each
   snapshot, so that every file can be used on its own.

Compression
^^^^^^^^^^^

``--compression-mode``
   ``none`` (default), ``file`` (compress each file when it is closed) or
   ``message`` (compress each message).
``--compression-format``
   The compressor, ``zstd``.
   ``ros2 bag list compressor`` shows the installed ones.
``--compression-queue-size``
   With ``message``, the number of messages waiting to be compressed before
   the oldest is dropped, 1 by default.
   With ``0`` no message is dropped and the recorder waits for the compression.
``--compression-threads``, ``--compression-threads-priority``
   Tune the compression threads.

Give both mode and format, for example
``--compression-mode file --compression-format zstd``; a mode without a
format is an error.
With ``file`` the storage files get the ``.zstd`` extension.

The MCAP storage can also compress its chunks, which keeps the file indexed.
Use a storage preset profile or a storage configuration file for that (see
below).

Storage configuration
^^^^^^^^^^^^^^^^^^^^^

``--storage-preset-profile``
   A preset of the storage plugin.
   The available presets are listed by ``ros2 bag record -h``, and depend on
   ``--storage``.
``--storage-config-file``
   A YAML file with options of the storage plugin.
   See the documentation of
   `rosbag2_storage_mcap <https://docs.ros.org/en/rolling/p/rosbag2_storage_mcap/>`_ and
   `rosbag2_storage_sqlite3 <https://docs.ros.org/en/rolling/p/rosbag2_storage_sqlite3/>`_.

Cache and snapshot mode
^^^^^^^^^^^^^^^^^^^^^^^

Messages are kept in a cache and written to disk in batches.

``--max-cache-size``
   Size of the cache, in bytes, 100 MiB by default.
   The cache has two buffers, so up to twice this memory can be used.
   ``0`` writes every message directly.
``--max-cache-duration``
   Also limit the cache to this many seconds of messages.
``--snapshot-mode``
   Keep only the most recent messages in the cache and write them to the bag
   when the ``~/snapshot`` service is called.
   At least one of the two limits above must not be 0.

Other options
^^^^^^^^^^^^^

``--qos-profile-overrides-path``
   A YAML file with the QoS to use for some topics.
   See `Overriding QoS`_.
``--use-sim-time``
   Use the time of the ``/clock`` topic for the messages.
   Nothing is written until the first ``/clock`` message arrives.
``--start-paused``
   Start paused. Resume with the space bar or the ``~/resume`` service.
``--disable-keyboard-controls``
   Do not read the keyboard.
``--node-name``
   Name of the recorder node, ``rosbag2_recorder`` by default.
``--custom-data KEY=VALUE``
   Store key/value pairs in ``metadata.yaml``.
``-f, --serialization-format``
   Store the messages in another serialization format, through a converter
   plugin (``ros2 bag list converter``).
   By default they are stored as the middleware sends them, in ``cdr``.
``--stats_max_publishing_rate``
   Maximum rate, in Hz, of the statistics about lost messages published on
   ``events/rosbag2_messages_lost``; ``0`` disables them.
``--log-level``
   ``debug``, ``info`` (default), ``warn``, ``error`` or ``fatal``.

Keyboard and services
^^^^^^^^^^^^^^^^^^^^^

While recording, the space bar pauses and resumes the recording.

The recorder node provides services to control it from other nodes or from
``ros2 service call``, all of them in the namespace of the node
(``/rosbag2_recorder`` by default):

.. list-table::
   :header-rows: 1

   * - Service
     - Description
   * - ``pause``, ``resume``, ``is_paused``
     - Pause and resume the recording.
       ``resume`` can also wait for a given time.
   * - ``split_bagfile``
     - Start a new file now or at a given time.
   * - ``snapshot``
     - Write the cache to the bag, in snapshot mode.
   * - ``stop``, ``record``
     - Close the bag, and start a new one, optionally in another directory.
   * - ``start_discovery``, ``stop_discovery``, ``is_discovery_running``
     - Control the discovery of new topics.
   * - ``get_subscribed_topics``
     - List the topics being recorded.

The types are in the ``rosbag2_interfaces`` package.

play
----

Play the messages of a bag, with the same timing as when they were recorded:

.. code-block:: console

   $ ros2 bag play my_bag

The bag can be a bag directory or a single ``.mcap`` or ``.db3`` file.
A progress bar shows the time played.

``-i, --input URI [STORAGE]``
   Play several bags together, in the order of their timestamps.
   Repeat the option for each bag.

The storage format is detected from the files.

Selecting what to play
^^^^^^^^^^^^^^^^^^^^^^

``--topics``, ``--services``, ``--actions``, ``-e, --regex``
   Play only these.
``-x, --exclude-regex``, ``--exclude-topics``, ``--exclude-services``, ``--exclude-actions``
   Do not play these.
``-m, --remap OLD:=NEW``
   Publish a topic with another name.

Timing
^^^^^^

``-r, --rate``
   Speed factor; ``2.0`` plays twice as fast.
``-l, --loop``
   Start again from the beginning when the end is reached.
``-d, --delay``
   Wait this many seconds before playing.
``--start-offset``
   Start this many seconds into the bag.
``--playback-duration``
   Stop after this many seconds of the bag.
``--playback-until-sec``, ``--playback-until-nsec``
   Stop at this time of the bag, in seconds or nanoseconds since the epoch.
``-p, --start-paused``
   Start paused.
``--message-order``
   Order the messages by the time they were received (default) or sent.

Simulation time
^^^^^^^^^^^^^^^

``--clock [HZ]``
   Publish the time of the bag on ``/clock``, 40 times per second by
   default, so that other nodes can use it with ``use_sim_time``.
   A ``/clock`` topic stored in the bag is then not played.
``--clock-topics TOPIC ...``
   Publish ``/clock`` just before each message of these topics.
``--clock-topics-all``
   Publish ``/clock`` just before every message.

Services and actions
^^^^^^^^^^^^^^^^^^^^

By default recorded services and actions are played back as their
introspection messages.

``--publish-service-requests``
   Call the services again with the recorded requests.
``--send-actions-as-client``
   Send the recorded goals, cancel and result requests to the action servers.
``--service-requests-source``
   Use the requests seen by the service (default) or by the client.

Other options
^^^^^^^^^^^^^

``--qos-profile-overrides-path``
   See `Overriding QoS`_.
``--storage-config-file``
   Options of the storage plugin.
``--read-ahead-queue-size``
   Number of messages read in advance, 1000 by default.
``--wait-for-all-acked TIMEOUT``
   Before exiting, wait until reliable subscribers have received all
   messages, up to this many milliseconds (``0`` waits forever).
``--disable-loan-message``
   Do not use loaned messages.
``--progress-bar-update-rate``, ``--progress-bar-separation-lines``
   Configure the progress bar; a rate of ``0`` hides it.
``--disable-keyboard-controls``, ``--log-level``
   As in ``record``.

Keyboard and services
^^^^^^^^^^^^^^^^^^^^^

.. list-table::
   :header-rows: 1

   * - Key
     - Action
   * - Space
     - Pause or resume.
   * - Right arrow
     - Play the next message, while paused.
   * - Up and down arrows
     - Increase or decrease the rate by 0.1.

The player node (``/rosbag2_player``) provides these services:

.. list-table::
   :header-rows: 1

   * - Service
     - Description
   * - ``pause``, ``resume``, ``toggle_paused``, ``is_paused``
     - Pause and resume.
   * - ``play_next``
     - Play one message, while paused.
   * - ``burst``
     - Play a number of messages as fast as possible, while paused.
   * - ``seek``
     - Jump to a time of the bag.
   * - ``get_rate``, ``set_rate``
     - Read and change the rate.
   * - ``play``, ``stop``
     - Start a new playback (optionally with a start time, an end time or a
       duration) and stop it.

burst
-----

Start a player paused and publish a number of messages as fast as possible:

.. code-block:: console

   $ ros2 bag burst my_bag -n 10

``-n, --num-messages`` is the number of messages; ``0`` (default) publishes
them all.
The player stays paused afterwards and can be controlled with the keyboard
and the services, like ``play``.
It accepts the selection, remapping, QoS and ``--start-offset`` options of
``play``.

info
----

Show the contents of a bag:

.. code-block:: console

   $ ros2 bag info my_bag

For a compressed bag, a ``Compression:`` line shows the format and the mode.

``-t, --topic-name``
   Print only the topic names.
``-v, --verbose``
   Also print the size of each topic, and the services and actions.
``--sort``
   Sort by ``name`` (default), ``type`` or ``count``.

convert
-------

Write one or more bags into new bags with other settings: merge bags, split a
bag by topic, cut a time range, change the storage, compress or decompress.

.. image:: images/convert.png
   :alt: Two input bags converted into three output bags: one with all the
         topics, one with only /chatter and one compressed.

.. code-block:: console

   $ ros2 bag convert -i bag_a -i bag_b -o output.yaml

``-i, --input URI [STORAGE]``
   An input bag. Repeat it for several bags.
``--input-options FILE``
   A YAML file with the input bags, instead of ``-i``.
   It can also select a time range with ``start_time_ns`` and
   ``end_time_ns``.
``-o, --output-options FILE``
   A YAML file with the output bags.
``--output-uri DIR``
   Override the directory of the output bag, when there is only one.

The output file has a list ``output_bags``.
Each entry takes the storage and record options of ``ros2 bag record``,
with the same names as in ``metadata.yaml`` (``uri``, ``storage_id``,
``max_bagfile_size``, ``topics``, ``all_topics``, ``exclude_topics``,
``compression_mode``, ...).
An entry without a topic selection writes an empty bag.

.. code-block:: yaml

   output_bags:
   - uri: chatter_only
     topics: [/chatter]

See :doc:`tutorials` for complete examples.

reindex
-------

Rebuild ``metadata.yaml`` from the storage files, for example after the
recorder was killed and did not write it:

.. code-block:: console

   $ ros2 bag reindex my_bag

``-s, --storage`` selects the storage format if it cannot be detected.

``reindex`` can only recover what is already in the storage files.
SQLite writes each message to the file as soon as it leaves the cache, but
MCAP keeps the messages in memory until a chunk (4 MiB by default) is
complete, so a short MCAP recording that was killed can be empty.

list
----

List the installed plugins of a kind: ``storage``, ``converter``,
``compressor`` or ``decompressor``.

.. code-block:: console

   $ ros2 bag list storage

``-v, --verbose`` also prints their description and type.

Overriding QoS
--------------

``record`` and ``play`` take a YAML file with the QoS to use for some topics,
with ``--qos-profile-overrides-path``.
For example, to record ``/map`` with the QoS of a latched topic:

.. code-block:: yaml

   /map:
     history: keep_last
     depth: 1
     reliability: reliable
     durability: transient_local

The keys are ``history``, ``depth``, ``reliability``, ``durability``,
``deadline``, ``lifespan``, ``liveliness``, ``liveliness_lease_duration``
(the durations with ``sec`` and ``nsec``) and
``avoid_ros_namespace_conventions``.
