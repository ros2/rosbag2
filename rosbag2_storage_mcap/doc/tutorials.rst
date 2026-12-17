Tutorials
=========

The tutorials record the synthetic camera of the ``image_tools`` demos, whose
images compress very well.
Run each command in its own terminal and source your ROS 2 installation in
each one.
The sizes in the outputs depend on how long you record.

.. contents::
   :local:

Comparing the size of the presets
---------------------------------

1. In the first terminal, publish images on ``/image``:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p frequency:=10.0

2. In a second terminal, record a few seconds with the default settings and
   stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers --topics /image

3. Record again with the ``zstd_small`` preset and stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers_small --topics /image --storage-preset-profile zstd_small

4. Compare the two bags:

   .. code-block:: console

      $ ros2 bag info burgers
      Files:             0_burgers_2026_12_15-16_33_26.mcap
      Bag size:          12.3 MiB
      Storage id:        mcap
      ROS Distro:        rolling
      Duration:          5.502586236s
      Start:             Dec 15 2026 16:33:26.520888364 (1797348806.520888364)
      End:               Dec 15 2026 16:33:32.023474600 (1797348812.023474600)
      Messages:          56
      Topic information: Topic: /image | Type: sensor_msgs/msg/Image | Count: 56 | Serialization Format: cdr
      Services:          0
      Service information:
      Actions:           0
      Action information:
      $ ros2 bag info burgers_small
      ...
      Bag size:          60.6 KiB
      ...
      Messages:          53

   The same images take 12.3 MiB without compression and 60.6 KiB with
   ``zstd_small``.

Choosing the writer options in a file
-------------------------------------

1. Keep ``cam2image`` running in the first terminal.

2. Save these options as ``mcap_options.yaml``: LZ4 compression, chunks of
   2 MiB and a CRC for each chunk.

   .. code-block:: yaml
      :caption: mcap_options.yaml

      compression: "Lz4"
      compressionLevel: "Fast"
      chunkSize: 2097152
      noChunkCRC: false

3. In the second terminal, record with these options and stop with
   ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers_lz4 --topics /image --storage-config-file mcap_options.yaml

4. Check the size:

   .. code-block:: console

      $ ros2 bag info burgers_lz4
      ...
      Bag size:          501.1 KiB
      ...
      Messages:          56

   LZ4 compresses less than Zstd, but it is faster.

Recording fast and compressing later
------------------------------------

On a robot with little CPU, record with ``fastwrite`` and compress the bag
later, for example on another computer.

1. Keep ``cam2image`` running in the first terminal.

2. In the second terminal, record with ``fastwrite`` and stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers_fast --topics /image --storage-preset-profile fastwrite
      $ ros2 bag info burgers_fast
      ...
      Bag size:          12.5 MiB
      ...
      Messages:          57

3. Stop ``cam2image`` with ``Ctrl+C``.

4. Save the options of the new bag as ``compress.yaml``.
   ``all_topics: true`` is needed: without a topic selection, the new bag is
   empty.

   .. code-block:: yaml
      :caption: compress.yaml

      output_bags:
        - uri: burgers_compressed
          storage_id: mcap
          storage_preset_profile: zstd_small
          all_topics: true

5. Convert the bag:

   .. code-block:: console

      $ ros2 bag convert -i burgers_fast -o compress.yaml
      [WARN] [1797348837.597528691] [rosbag2_storage_mcap]: attempted to read in receive timestamp order with no message index

   The warning is expected: ``fastwrite`` bags have no message index.

6. Check the new bag:

   .. code-block:: console

      $ ros2 bag info burgers_compressed
      Files:             0_burgers_compressed_2026_12_15-16_33_57.mcap
      Bag size:          77.5 KiB
      ...
      Messages:          57

   The new bag has all the messages, compressed and with a message index.

Rebuilding a lost metadata.yaml
-------------------------------

The bag directory has a ``metadata.yaml`` file next to the ``.mcap`` file.
If it is lost, for example after copying only the ``.mcap`` file,
``ros2 bag info`` cannot open the directory.
The MCAP file contains everything needed to rebuild it.

1. Remove the file from the first bag of these tutorials:

   .. code-block:: console

      $ rm burgers/metadata.yaml
      $ ros2 bag info burgers
      Could not find metadata in bag directory burgers

2. Rebuild it:

   .. code-block:: console

      $ ros2 bag reindex burgers
      [INFO] [1797348843.417089625] [rosbag2_cpp]: Beginning reindexing bag in directory: "burgers"
      [INFO] [1797348843.420437890] [rosbag2_cpp]: Reindexing complete.

3. ``ros2 bag info burgers`` works again and shows the same 56 messages.
