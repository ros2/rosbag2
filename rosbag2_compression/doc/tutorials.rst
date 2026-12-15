Tutorials
=========

The tutorials record the synthetic camera of ``image_tools``, which publishes
images of moving burgers on ``/image``.
Each tutorial uses several terminals; source your ROS 2 installation in each
one, and run all the commands in the same folder.

.. contents::
   :local:

Recording compressed bags
-------------------------

1. In the first terminal, start the camera:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true

2. In a second terminal, record a few seconds without compression, and stop
   with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers --topics /image

3. Record again with file compression, and stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers_file --topics /image --compression-mode file --compression-format zstd

   When it stops, the recorder compresses the file:

   .. code-block:: console

      [INFO] [1765800000.000000000] [rosbag2_compression]: Compressing file: burgers_file/0_burgers_file_2026_12_15-16_30_05.mcap

4. Record again with message compression, and stop with ``Ctrl+C``:

   .. code-block:: console

      $ ros2 bag record -o burgers_message --topics /image --compression-mode message --compression-format zstd

5. Compare the three bags:

   .. code-block:: console

      $ du -sh burgers*
      43M   burgers
      84K   burgers_file
      828K  burgers_message
      $ ls burgers_file
      0_burgers_file_2026_12_15-16_30_05.mcap.zstd  metadata.yaml

   The sizes change from one recording to another, because the burgers move
   at random, but file compression is usually the smallest.
   The compression is written in ``metadata.yaml``:

   .. code-block:: console

      $ grep compression burgers_file/metadata.yaml
        compression_format: zstd
        compression_mode: FILE

6. Stop the camera with ``Ctrl+C``.

Playing a compressed bag
------------------------

This tutorial uses the bags of the previous one.

1. In the first terminal, print the width of the images that arrive:

   .. code-block:: console

      $ ros2 topic echo /image sensor_msgs/msg/Image --field width

2. In the second terminal, play the bag with file compression:

   .. code-block:: console

      $ ros2 bag play burgers_file
      [INFO] [1765800000.000000000] [rosbag2_compression]: Decompressing burgers_file/0_burgers_file_2026_12_15-16_30_05.mcap.zstd

   The first terminal prints ``320`` for every image.

3. To play it, rosbag2 decompressed the file next to the compressed one, and
   deleted it when the playback ended:

   .. code-block:: console

      $ ls burgers_file
      0_burgers_file_2026_12_15-16_30_05.mcap.zstd  metadata.yaml

4. Play the bag with message compression.
   Here nothing is written to disk:

   .. code-block:: console

      $ ros2 bag play burgers_message

5. Stop the first terminal with ``Ctrl+C``.

Converting a bag
----------------

``ros2 bag convert`` writes a new bag with the options of a YAML file.
This tutorial uses the bags of the first one.

1. To remove the compression, write an output without a compression mode in
   ``decompress.yaml``:

   .. code-block:: yaml
      :caption: decompress.yaml

      output_bags:
      - uri: burgers_decompressed
        storage_id: mcap
        all_topics: true

2. Convert the bag with file compression:

   .. code-block:: console

      $ ros2 bag convert -i burgers_file -o decompress.yaml
      $ grep compression burgers_decompressed/metadata.yaml
        compression_format: ""
        compression_mode: ""

3. To compress a bag recorded without compression, add the mode and the
   format in ``compress.yaml``:

   .. code-block:: yaml
      :caption: compress.yaml

      output_bags:
      - uri: burgers_compressed
        storage_id: mcap
        all_topics: true
        compression_mode: file
        compression_format: zstd

4. Convert the bag without compression:

   .. code-block:: console

      $ ros2 bag convert -i burgers -o compress.yaml
      $ du -sh burgers_compressed
      68K   burgers_compressed

Reading a compressed bag in Python
----------------------------------

A compressed bag needs a compression reader, while a bag without compression
needs the normal one.
This script reads ``compression_mode`` from the metadata and picks the reader.

1. Save it as ``count_images.py``:

   .. code-block:: python
      :caption: count_images.py

      import sys

      import rosbag2_py

      uri = sys.argv[1]
      metadata = rosbag2_py.Info().read_metadata(uri, '')
      if metadata.compression_mode:
          reader = rosbag2_py.SequentialCompressionReader()
      else:
          reader = rosbag2_py.SequentialReader()
      reader.open(
          rosbag2_py.StorageOptions(uri=uri, storage_id=metadata.storage_identifier),
          rosbag2_py.ConverterOptions('', ''))

      count = 0
      size = 0
      while reader.has_next():
          topic, data, timestamp = reader.read_next()
          count += 1
          size = len(data)
      print(f'{uri}: {count} messages, the last one has {size} bytes')

2. Run it on the three bags of the first tutorial:

   .. code-block:: console

      $ python3 count_images.py burgers
      burgers: 191 messages, the last one has 230460 bytes
      $ python3 count_images.py burgers_file
      burgers_file: 191 messages, the last one has 230460 bytes
      $ python3 count_images.py burgers_message
      burgers_message: 201 messages, the last one has 230460 bytes

   The messages have their real size, so they are decompressed.
   The number of messages depends on how long each bag was recorded.
