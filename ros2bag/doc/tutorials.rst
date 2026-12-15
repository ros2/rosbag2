Tutorials
=========

The tutorials use the ``talker`` and ``listener`` of ``demo_nodes_cpp``.
Each tutorial uses several terminals: source your ROS 2 installation in each
new terminal, and run all the commands in the same directory.

.. contents::
   :local:

Recording and playing back
--------------------------

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

2. In a second terminal, record ``/chatter`` into ``my_bag``:

   .. code-block:: console

      $ ros2 bag record --topics /chatter -o my_bag
      [INFO] [rosbag2_recorder]: Press SPACE for pausing/resuming
      [INFO] [rosbag2_recorder]: Starting recording to 'my_bag'
      ...
      [INFO] [rosbag2_recorder]: Subscribed to topic '/chatter'
      [INFO] [rosbag2_recorder]: All requested topics are subscribed. Stopping discovery...

   After a few seconds, stop the recording with ``Ctrl+C``, and stop the
   talker too.

3. The bag is a directory with an MCAP file and ``metadata.yaml``.
   Look at its contents:

   .. code-block:: console

      $ ros2 bag info my_bag

      Files:             0_my_bag_2026_12_15-16_23_57.mcap
      Bag size:          5.7 KiB
      Storage id:        mcap
      ROS Distro:        rolling
      Duration:          5.999782751s
      Start:             Dec 15 2026 16:23:58.591524342 (1797348238.591524342)
      End:               Dec 15 2026 16:24:04.591307093 (1797348244.591307093)
      Messages:          7
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 7 | Serialization Format: cdr
      ...

4. In the first terminal, start a listener:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp listener

5. In the second terminal, play the bag:

   .. code-block:: console

      $ ros2 bag play my_bag

   The listener prints the recorded messages, one per second, as when they
   were recorded:

   .. code-block:: console

      [INFO] [listener]: I heard: [Hello World: 3]
      [INFO] [listener]: I heard: [Hello World: 4]
      [INFO] [listener]: I heard: [Hello World: 5]
      ...

   ``ros2 bag play`` exits at the end of the bag.
   Stop the listener with ``Ctrl+C``.

Splitting a recording and converting it
---------------------------------------

This tutorial records two topics into several files, and then writes a new
bag with only one of them.

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

2. In a second terminal, publish a counter at 10 Hz:

   .. code-block:: console

      $ ros2 topic pub -r 10 /count std_msgs/msg/Int32 "{data: 1}"

3. In a third terminal, record both topics and start a new file every 4
   seconds:

   .. code-block:: console

      $ ros2 bag record --topics /chatter /count -d 4 -o split_bag

   Stop it with ``Ctrl+C`` after about 12 seconds, and stop the talker and
   the publisher.

4. The bag has one file per 4 seconds:

   .. code-block:: console

      $ ros2 bag info split_bag

      Files:             0_split_bag_2026_12_15-16_24_42.mcap
                         1_split_bag_2026_12_15-16_24_47.mcap
                         2_split_bag_2026_12_15-16_24_51.mcap
      ...
      Messages:          134
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 12 | Serialization Format: cdr
                         Topic: /count | Type: std_msgs/msg/Int32 | Count: 122 | Serialization Format: cdr

5. Save this file as ``only_chatter.yaml``:

   .. code-block:: yaml

      output_bags:
      - uri: chatter_only
        topics: [/chatter]

6. Write a new bag with only ``/chatter``, in a single file:

   .. code-block:: console

      $ ros2 bag convert -i split_bag -o only_chatter.yaml
      $ ros2 bag info chatter_only

      Files:             0_chatter_only_2026_12_15-16_24_56.mcap
      ...
      Messages:          12
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 12 | Serialization Format: cdr

   To merge several bags instead, give ``-i`` once per bag and use
   ``all_topics: true`` in the output entry.

Recording only when something happens
-------------------------------------

In snapshot mode the recorder keeps the most recent messages in memory, and
writes them to the bag only when asked, for example when a problem is
detected.

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

2. In a second terminal, start the recorder in snapshot mode, keeping the last
   5 seconds:

   .. code-block:: console

      $ ros2 bag record --topics /chatter --snapshot-mode --max-cache-size 0 --max-cache-duration 5 -o snap_bag

3. After some seconds, in a third terminal, take a snapshot:

   .. code-block:: console

      $ ros2 service call /rosbag2_recorder/snapshot rosbag2_interfaces/srv/Snapshot
      response:
      rosbag2_interfaces.srv.Snapshot_Response(success=True)

   The recorder writes the cache to the current file and starts a new one.

4. Stop the recorder and the talker with ``Ctrl+C``, and look at the bag:

   .. code-block:: console

      $ ros2 bag info snap_bag
      ...
      Duration:          3.999555855s
      Start:             Dec 15 2026 17:04:07.838584186 (1797350647.838584186)
      End:               Dec 15 2026 17:04:11.838140041 (1797350651.838140041)
      Messages:          5
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 5 | Serialization Format: cdr

   Only the 5 messages of the last 5 seconds before the snapshot were
   written, and the start, end and duration are those of these messages.
   Call the service again to write more snapshots to the same bag.

Controlling the playback
------------------------

This tutorial uses ``split_bag`` from the second tutorial.

1. In the first terminal, start a listener:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp listener

2. In a second terminal, play ``/chatter`` paused:

   .. code-block:: console

      $ ros2 bag play split_bag --topics /chatter -p

3. In a third terminal, check that the player is paused, and play two
   messages:

   .. code-block:: console

      $ ros2 service call /rosbag2_player/is_paused rosbag2_interfaces/srv/IsPaused
      ...
      rosbag2_interfaces.srv.IsPaused_Response(paused=True)

      $ ros2 service call /rosbag2_player/play_next rosbag2_interfaces/srv/PlayNext
      $ ros2 service call /rosbag2_player/play_next rosbag2_interfaces/srv/PlayNext

   The listener prints one message after each call.

4. Play the rest twice as fast:

   .. code-block:: console

      $ ros2 service call /rosbag2_player/set_rate rosbag2_interfaces/srv/SetRate "{rate: 2.0}"
      $ ros2 service call /rosbag2_player/resume rosbag2_interfaces/srv/Resume

   The listener prints the remaining messages, two per second, and the player
   exits at the end of the bag.

The same can be done from the terminal of the player: the space bar pauses
and resumes, the right arrow plays the next message and the up and down
arrows change the rate.

Recovering a bag after a crash
------------------------------

When the recorder is killed, it cannot write ``metadata.yaml``.
``ros2 bag reindex`` rebuilds it from the storage files.
This tutorial uses SQLite, which writes each message to the file at once
(see :doc:`user_guide`).

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

2. In a second terminal, record with SQLite:

   .. code-block:: console

      $ ros2 bag record --topics /chatter -s sqlite3 -o crashed

3. After a few seconds, press ``Ctrl+\`` in the terminal of the recorder.
   It sends ``SIGQUIT``, which stops the recorder at once, without closing
   the bag, as a crash would.

4. The bag has no ``metadata.yaml``, so it cannot be read:

   .. code-block:: console

      $ ros2 bag info crashed
      Could not find metadata in bag directory crashed

5. Rebuild the metadata:

   .. code-block:: console

      $ ros2 bag reindex crashed
      [INFO] [rosbag2_cpp]: Beginning reindexing bag in directory: "crashed"
      ...
      [INFO] [rosbag2_cpp]: Reindexing complete.

      $ ros2 bag info crashed
      ...
      Messages:          5
      Topic information: Topic: /chatter | Type: example_interfaces/msg/String | Count: 5 | Serialization Format: cdr

6. Stop the talker with ``Ctrl+C``.
