Tutorials
=========

These tutorials use the ``rosbag2::Recorder`` and ``rosbag2::Player`` nodes, started with
``ros2 run rosbag2 recorder`` and ``ros2 run rosbag2 player`` and configured with ``-p``.
The same parameters work in a YAML file or a launch file, as in :doc:`getting_started`.
Start each command in its own terminal, with ROS 2 sourced, in the same directory.

The commands turn off the keyboard controls (``record.disable_keyboard_controls`` and
``play.disable_keyboard_controls``) and the progress bar of the player
(``play.progress_bar_update_rate``), so that the output only shows the messages that matter here.
The keyboard controls are described in the
`ros2bag documentation <https://docs.ros.org/en/rolling/p/ros2bag/user_docs/user_guide.html>`_.

In the outputs of ``ros2 service call``, ``...`` replaces the lines that repeat the request.

.. contents:: On this page
   :local:
   :depth: 1

Choose what to record
---------------------

The ``record.*`` parameters select the topics, services and actions to record.
To see which topics a recorder picked, call its ``~/get_subscribed_topics`` service.

Start some publishers, each in its own terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

.. code-block:: console

   $ ros2 topic pub -r 1 /robot1/status std_msgs/msg/String "{data: ok}"

.. code-block:: console

   $ ros2 topic pub -r 1 /robot2/status std_msgs/msg/String "{data: ok}"

.. code-block:: console

   $ ros2 topic pub -r 1 /debug/level std_msgs/msg/Int32 "{data: 3}"

Record everything with ``record.all_topics``:

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.all_topics:=true -p storage.uri:=bag_all

In another terminal, ask the recorder what it subscribed to:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/get_subscribed_topics rosbag2_interfaces/srv/GetSubscribedTopics
   waiting for service to become available...
   requester: making request: rosbag2_interfaces.srv.GetSubscribedTopics_Request()

   response:
   rosbag2_interfaces.srv.GetSubscribedTopics_Response(topics=['/chatter', '/debug/level', '/events/rosbag2_messages_lost', '/events/write_split', '/parameter_events', '/robot1/status', '/robot2/status', '/rosout'])

Besides the publishers, ``record.all_topics`` records ``/rosout``, ``/parameter_events`` and the
recorder's own events (``/events/write_split`` and ``/events/rosbag2_messages_lost``, see
:ref:`below <recorder-events>`).

Stop the recorder with :kbd:`Ctrl+C` and try other selections.
Each line below is one run of the recorder, followed by the response of
``~/get_subscribed_topics``:

* Topics whose name matches a regular expression, with ``record.regex``:

  .. code-block:: console

     $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.regex:="/robot[0-9]+/.*" -p storage.uri:=bag_regex

  .. code-block:: text

     rosbag2_interfaces.srv.GetSubscribedTopics_Response(topics=['/robot1/status', '/robot2/status'])

* Everything except some topics, with ``record.exclude_regex`` and ``record.exclude_topics``:

  .. code-block:: console

     $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.all_topics:=true -p record.exclude_regex:="/debug/.*" -p record.exclude_topics:="['/rosout', '/parameter_events']" -p storage.uri:=bag_exclude

  .. code-block:: text

     rosbag2_interfaces.srv.GetSubscribedTopics_Response(topics=['/chatter', '/events/rosbag2_messages_lost', '/events/write_split', '/robot1/status', '/robot2/status'])

* Topics of a message type, with ``record.topic_types``.
  ``/chatter`` is an ``example_interfaces/msg/String``, so it is not included:

  .. code-block:: console

     $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.topic_types:="['std_msgs/msg/String']" -p storage.uri:=bag_types

  .. code-block:: text

     rosbag2_interfaces.srv.GetSubscribedTopics_Response(topics=['/robot1/status', '/robot2/status'])

Topics can also be given with their types in a file, with ``record.static_topics_uri``.
The recorder subscribes to them right away, without waiting to discover them.
``static_topics.yaml``:

.. code-block:: yaml

   static_topics_and_types_list:
     - [/chatter, example_interfaces/msg/String]

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.static_topics_uri:=static_topics.yaml -p storage.uri:=static_bag
   [INFO] [1797509313.421801457] [rosbag2_recorder]: Event publisher thread: Started
   [INFO] [1797509313.421803501] [rosbag2_recorder]: Reading static topics from static_topics.yaml
   [INFO] [1797509313.422021336] [rosbag2_recorder]: Read 1 static topics
   [INFO] [1797509313.423971282] [rosbag2_recorder]: Starting recording to 'static_bag'
   [INFO] [1797509313.426366990] [rosbag2_recorder]: Subscribed to topic '/chatter'
   [INFO] [1797509313.426382891] [rosbag2_recorder]: Recording...

Services and actions are selected the same way, with ``record.services``,
``record.all_services``, ``record.actions`` and ``record.all_actions``.
They are recorded through their introspection topics, so the nodes must have service
introspection enabled; see
`About service introspection <https://docs.ros.org/en/rolling/Concepts/Basic/About-Service-Introspection.html>`_.

Override the QoS of a topic
---------------------------

The recorder subscribes to each topic with a QoS that matches its publishers.
To use a different one, give ``record.qos_profile_overrides_path`` a YAML file with the QoS of
each topic.
The player has the same parameter, ``play.qos_profile_overrides_path``, for the publishers it
creates.

Every topic in the file needs the full profile. ``qos_overrides.yaml``:

.. code-block:: yaml

   /chatter:
     history: keep_last
     depth: 10
     reliability: best_effort
     durability: volatile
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

With a talker running, record ``/chatter`` with this file:

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.topics:="['/chatter']" -p record.qos_profile_overrides_path:=qos_overrides.yaml -p storage.uri:=bag_qos

The recorder logs ``Overriding subscription profile for /chatter``, and ``ros2 topic info``
shows its subscription as best effort (excerpt):

.. code-block:: console

   $ ros2 topic info -v /chatter
   ...
   Subscription count: 1

   Node name: rosbag2_recorder
   Node namespace: /
   Topic type: example_interfaces/msg/String
   Topic type hash: RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b
   Endpoint type: SUBSCRIPTION
   GID: 01.0f.dc.2a.fc.5b.31.99.00.00.00.00.00.00.29.04
   QoS profile:
     Reliability: BEST_EFFORT
     History (Depth): KEEP_LAST (10)
     Durability: VOLATILE
     Lifespan: Infinite
     Deadline: Infinite
     Liveliness: AUTOMATIC
     Liveliness lease duration: Infinite

Control a recording with services
---------------------------------

The recorder has services to pause, resume, split and stop the recording, and to start a new one.
They are in the namespace of the node, so for the default name they are
``/rosbag2_recorder/pause``, ``/rosbag2_recorder/resume`` and so on.

.. image:: images/recorder_states.png
   :alt: The recorder starts recording, or paused with start_paused. pause and resume switch
         between the two. stop closes the bag, and record starts a new one.

With a talker running, start a recorder that waits paused with ``record.start_paused``:

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.topics:="['/chatter']" -p record.start_paused:=true -p storage.uri:=controlled_bag

The bag is created, but nothing is written yet:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/is_paused rosbag2_interfaces/srv/IsPaused
   ...
   rosbag2_interfaces.srv.IsPaused_Response(paused=True)

Resume the recording, and a few seconds later, split the bag.
The recorder closes the current file and continues in a new one:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/resume rosbag2_interfaces/srv/Resume
   ...
   rosbag2_interfaces.srv.Resume_Response(return_code=0, error_string='')
   $ ros2 service call /rosbag2_recorder/split_bagfile rosbag2_interfaces/srv/SplitBagfile
   ...
   rosbag2_interfaces.srv.SplitBagfile_Response(return_code=0, error_string='')

Then pause and stop it.
``~/stop`` closes the bag, but the node keeps running:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/pause rosbag2_interfaces/srv/Pause
   ...
   rosbag2_interfaces.srv.Pause_Response()
   $ ros2 service call /rosbag2_recorder/stop rosbag2_interfaces/srv/Stop
   ...
   rosbag2_interfaces.srv.Stop_Response(return_code=0, error_string='')

``~/record`` starts a new bag, here ``second_bag``.
The recorder keeps the paused state of the previous recording, so it starts paused and needs a
``~/resume``:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/record rosbag2_interfaces/srv/Record "{uri: second_bag}"
   ...
   rosbag2_interfaces.srv.Record_Response(return_code=0, error_string='')
   $ ros2 service call /rosbag2_recorder/is_paused rosbag2_interfaces/srv/IsPaused
   ...
   rosbag2_interfaces.srv.IsPaused_Response(paused=True)
   $ ros2 service call /rosbag2_recorder/resume rosbag2_interfaces/srv/Resume
   ...
   rosbag2_interfaces.srv.Resume_Response(return_code=0, error_string='')
   $ ros2 service call /rosbag2_recorder/stop rosbag2_interfaces/srv/Stop
   ...
   rosbag2_interfaces.srv.Stop_Response(return_code=0, error_string='')

The first bag has two files, one before and one after the split, and the second bag has the
messages recorded after the last ``~/resume``:

.. code-block:: console

   $ ros2 bag info controlled_bag | grep -E "Files|^ +1_|Messages"
   Files:             0_controlled_bag_2026_12_17-12_29_33.mcap
                      1_controlled_bag_2026_12_17-12_29_40.mcap
   Messages:          7
   $ ros2 bag info second_bag | grep -E "Files|Messages"
   Files:             0_second_bag_2026_12_17-12_29_45.mcap
   Messages:          4

``~/split_bagfile`` and ``~/resume`` can also wait for a time instead of acting right away, and
``~/record`` can wait for a start time; see the :doc:`reference`.

.. _recorder-events:

Each time the recorder closes a file, it publishes a ``rosbag2_interfaces/msg/WriteSplitEvent`` on
``events/write_split``, relative to the namespace of the node, so ``/events/write_split`` here.
For the split and the first stop above:

.. code-block:: console

   $ ros2 topic echo /events/write_split rosbag2_interfaces/msg/WriteSplitEvent
   closed_file: controlled_bag/0_controlled_bag_2026_12_17-12_29_33.mcap
   opened_file: controlled_bag/1_controlled_bag_2026_12_17-12_29_40.mcap
   node_name: /rosbag2_recorder
   ---
   closed_file: controlled_bag/1_controlled_bag_2026_12_17-12_29_40.mcap
   opened_file: ''
   node_name: /rosbag2_recorder
   ---

Keep only the last seconds: snapshot mode
-----------------------------------------

In snapshot mode, the recorder keeps the messages in memory and writes nothing until the
``~/snapshot`` service is called.
Each snapshot writes the messages in the cache to a new file of the bag.
Set the size of the cache with ``storage.max_cache_size`` (bytes) or
``storage.max_cache_duration`` (seconds).

With a talker running, keep the last 3 seconds:

.. code-block:: console

   $ ros2 run rosbag2 recorder --ros-args -p record.disable_keyboard_controls:=true -p record.topics:="['/chatter']" -p storage.snapshot_mode:=true -p storage.max_cache_duration:=3 -p storage.uri:=snapshot_bag

Take a snapshot, and another one a few seconds later:

.. code-block:: console

   $ ros2 service call /rosbag2_recorder/snapshot rosbag2_interfaces/srv/Snapshot
   ...
   rosbag2_interfaces.srv.Snapshot_Response(success=True)

After stopping the recorder with :kbd:`Ctrl+C`, each snapshot is a file with about 3 seconds of
messages, the talker publishing one per second:

.. code-block:: console

   $ ros2 bag info snapshot_bag/0_snapshot_bag_2026_12_17-12_14_27.mcap | grep -E "Start|End|Messages"
   Start:             Dec 17 2026 12:14:32.874265004 (1797506072.874265004)
   End:               Dec 17 2026 12:14:35.873927008 (1797506075.873927008)
   Messages:          4
   $ ros2 bag info snapshot_bag/1_snapshot_bag_2026_12_17-12_14_36.mcap | grep -E "Start|End|Messages"
   Start:             Dec 17 2026 12:14:37.874001445 (1797506077.874001445)
   End:               Dec 17 2026 12:14:39.874018627 (1797506079.874018627)
   Messages:          3

The ``~/snapshot`` service only exists when ``storage.snapshot_mode`` is true.

Control playback with services
------------------------------

The player has services to pause and resume, step through the messages, change the rate, jump to
a time and stop.
They are in the namespace of the node, ``/rosbag2_player/...`` for the default name.

.. image:: images/player_states.png
   :alt: The player starts playing, or paused with start_paused. pause, resume and toggle_paused
         switch between the two. play_next, burst, seek and set_rate work while paused. stop or
         the end of the bag stop the playback, and play starts it again.

This example uses ``long_bag``, 17 messages of the talker recorded one per second
(``Hello World: 0`` to ``Hello World: 16``), and a listener in another terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Start the player paused:

.. code-block:: console

   $ ros2 run rosbag2 player --ros-args -p play.disable_keyboard_controls:=true -p play.progress_bar_update_rate:=0 -p play.start_paused:=true -p storage.uri:=long_bag

Step through the first two messages with ``~/play_next``, then play the rest twice as fast:

.. code-block:: console

   $ ros2 service call /rosbag2_player/is_paused rosbag2_interfaces/srv/IsPaused
   ...
   rosbag2_interfaces.srv.IsPaused_Response(paused=True)
   $ ros2 service call /rosbag2_player/play_next rosbag2_interfaces/srv/PlayNext
   ...
   rosbag2_interfaces.srv.PlayNext_Response(success=True)
   $ ros2 service call /rosbag2_player/play_next rosbag2_interfaces/srv/PlayNext
   ...
   rosbag2_interfaces.srv.PlayNext_Response(success=True)
   $ ros2 service call /rosbag2_player/get_rate rosbag2_interfaces/srv/GetRate
   ...
   rosbag2_interfaces.srv.GetRate_Response(rate=1.0)
   $ ros2 service call /rosbag2_player/set_rate rosbag2_interfaces/srv/SetRate "{rate: 2.0}"
   ...
   rosbag2_interfaces.srv.SetRate_Response(success=True)
   $ ros2 service call /rosbag2_player/resume rosbag2_interfaces/srv/Resume
   ...
   rosbag2_interfaces.srv.Resume_Response(return_code=0, error_string='')

Two seconds later, pause again and jump to 10 seconds after the start of the bag.
``~/seek`` takes the time of the bag, so add 10 to the ``Start`` that ``ros2 bag info long_bag``
shows, here ``1797506111``.
``~/burst`` then publishes the next three messages at once, and ``~/toggle_paused`` resumes:

.. code-block:: console

   $ ros2 service call /rosbag2_player/pause rosbag2_interfaces/srv/Pause
   ...
   rosbag2_interfaces.srv.Pause_Response()
   $ ros2 service call /rosbag2_player/seek rosbag2_interfaces/srv/Seek "{time: {sec: 1797506121, nanosec: 0}}"
   ...
   rosbag2_interfaces.srv.Seek_Response(success=True)
   $ ros2 service call /rosbag2_player/burst rosbag2_interfaces/srv/Burst "{num_messages: 3}"
   ...
   rosbag2_interfaces.srv.Burst_Response(actually_burst=3)
   $ ros2 service call /rosbag2_player/toggle_paused rosbag2_interfaces/srv/TogglePaused
   ...
   rosbag2_interfaces.srv.TogglePaused_Response()

The listener shows each step: messages 0 and 1 one by one, 2 to 6 every half second, 10 to 12
at the same time, and the rest every half second:

.. code-block:: text

   [INFO] [1797506138.377180386] [listener]: I heard: [Hello World: 0]
   [INFO] [1797506138.944993715] [listener]: I heard: [Hello World: 1]
   [INFO] [1797506141.141001090] [listener]: I heard: [Hello World: 2]
   [INFO] [1797506141.640892818] [listener]: I heard: [Hello World: 3]
   [INFO] [1797506142.140900881] [listener]: I heard: [Hello World: 4]
   [INFO] [1797506142.640985103] [listener]: I heard: [Hello World: 5]
   [INFO] [1797506143.141172344] [listener]: I heard: [Hello World: 6]
   [INFO] [1797506144.209803271] [listener]: I heard: [Hello World: 10]
   [INFO] [1797506144.210050489] [listener]: I heard: [Hello World: 11]
   [INFO] [1797506144.210225923] [listener]: I heard: [Hello World: 12]
   [INFO] [1797506145.260865342] [listener]: I heard: [Hello World: 13]
   [INFO] [1797506145.764714653] [listener]: I heard: [Hello World: 14]
   [INFO] [1797506146.260658288] [listener]: I heard: [Hello World: 15]

``~/stop`` ends the playback; the node keeps running:

.. code-block:: console

   $ ros2 service call /rosbag2_player/stop rosbag2_interfaces/srv/Stop
   ...
   rosbag2_interfaces.srv.Stop_Response(return_code=0, error_string='')

Play part of a bag again
------------------------

The playback range is set with parameters: ``play.start_offset`` skips the beginning of the bag,
and ``play.playback_duration`` or ``play.playback_until_timestamp`` end it early.
Durations and times are given in seconds and nanoseconds, with ``.sec`` and ``.nsec``.

With a listener running, play 3 seconds of ``long_bag``, starting 10 seconds after its start:

.. code-block:: console

   $ ros2 run rosbag2 player --ros-args -p play.disable_keyboard_controls:=true -p play.progress_bar_update_rate:=0 -p storage.uri:=long_bag -p play.start_offset.sec:=10 -p play.playback_duration.sec:=3

.. code-block:: text

   [INFO] [1797506160.886559911] [listener]: I heard: [Hello World: 11]
   [INFO] [1797506161.882844368] [listener]: I heard: [Hello World: 12]
   [INFO] [1797506162.882857852] [listener]: I heard: [Hello World: 13]

Message 10 was recorded a few milliseconds before the 10 seconds mark, so it is skipped.

When the playback ends, the node keeps running, and ``~/play`` plays again from the same start
position.
``playback_duration`` and ``playback_until_timestamp`` in the request set where the new playback
ends; at least one of them must be set, or nothing is played.
Start a player 13 seconds into the bag, which plays messages 14 to 16, and then replay 2 seconds:

.. code-block:: console

   $ ros2 run rosbag2 player --ros-args -p play.disable_keyboard_controls:=true -p play.progress_bar_update_rate:=0 -p storage.uri:=long_bag -p play.start_offset.sec:=13

.. code-block:: console

   $ ros2 service call /rosbag2_player/play rosbag2_interfaces/srv/Play "{playback_duration: {sec: 2}}"
   ...
   rosbag2_interfaces.srv.Play_Response(success=True)

.. code-block:: text

   [INFO] [1797506472.232585897] [listener]: I heard: [Hello World: 14]
   [INFO] [1797506473.224433545] [listener]: I heard: [Hello World: 15]
   [INFO] [1797506474.224426337] [listener]: I heard: [Hello World: 16]
   [INFO] [1797506478.499936948] [listener]: I heard: [Hello World: 14]
   [INFO] [1797506479.496163601] [listener]: I heard: [Hello World: 15]

Publish the time of the bag on /clock
-------------------------------------

Nodes that use simulated time (``use_sim_time``) need a ``/clock`` that follows the bag.
``play.clock_publish_frequency`` makes the player publish it at a fixed rate, in the time of the
bag and at the playback rate.
Play ``long_bag`` at half speed with a 10 Hz clock:

.. code-block:: console

   $ ros2 run rosbag2 player --ros-args -p play.disable_keyboard_controls:=true -p play.progress_bar_update_rate:=0 -p storage.uri:=long_bag -p play.clock_publish_frequency:=10.0 -p play.rate:=0.5

.. code-block:: console

   $ ros2 topic hz /clock
   average rate: 9.999
   	min: 0.100s max: 0.100s std dev: 0.00007s window: 9
   average rate: 10.000
   	min: 0.100s max: 0.100s std dev: 0.00015s window: 19

.. code-block:: console

   $ ros2 topic echo /clock --once
   clock:
     sec: 1797506114
     nanosec: 854351417
   ---

The clock shows the time of the bag (it started at ``1797506111``), not the time of the computer.
To publish the clock only when messages are published, use
``play.clock_publish_on_topic_publish`` and, to limit it to some topics,
``play.clock_trigger_topics``.
