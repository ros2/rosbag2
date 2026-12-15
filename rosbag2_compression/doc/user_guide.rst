Using compression
=================

``rosbag2_compression`` compresses the bags that ``ros2 bag record`` writes, and
decompresses them when they are played or converted.
The compression formats are plugins; ``rosbag2_compression_zstd`` provides
the default one, ``zstd`` (`Zstandard <https://facebook.github.io/zstd/>`_).

.. image:: images/compression_pipeline.png
   :width: 320px
   :alt: The recorder writes messages through the compression writer. In
         message mode each message is compressed before it is stored. In file
         mode each closed file is compressed and the original is removed. The
         reader decompresses each message, or each file to disk, before
         playing.

Compression modes
-----------------

``file``
   Each file of the bag is compressed when it is closed: at the end of the
   recording, or when the bag is split.
   The compressed file gets the format as extension, for example
   ``0_burgers_0.mcap.zstd``, and the original file is removed.
   This gives the smallest bags, but the file can only be read after
   decompressing it.

``message``
   The data of each message is compressed before it is written.
   The file itself is a normal bag, so a tool that does not know about the
   compression still sees the topics and the timestamps, but not the content
   of the messages.

The mode and the format are saved in ``metadata.yaml``, as
``compression_mode`` and ``compression_format``.
``ros2 bag info`` does not show them.

Recording options
-----------------

``--compression-mode {none,file,message}``
   The mode. The default is ``none``.

``--compression-format FORMAT``
   The format, for example ``zstd``.
   The list of choices shows the formats installed.
   A format without a mode is an error; a mode without a format records
   without compression.

``--compression-queue-size N``
   In ``message`` mode, how many messages can wait to be compressed.
   When the queue is full, the oldest waiting message is dropped with a
   warning and counted as lost.
   ``0`` means that no message is dropped: the recorder waits for the
   compression threads instead.
   The default is ``1``.
   In ``file`` mode it has no effect: closed files always wait their turn.

``--compression-threads N``
   How many threads compress in parallel.
   The default, ``0``, uses one thread per CPU core.

``--compression-threads-priority N``
   The priority of the compression threads.
   On Linux and other POSIX systems it is the *nice* value, from ``-20``
   (highest) to ``19`` (lowest); negative values need privileges, otherwise
   each thread prints a warning and keeps the default.
   On Windows the valid values are ``-2``, ``-1`` and ``0``.

For example:

.. code-block:: console

   $ ros2 bag record -o my_bag --topics /image --compression-mode file --compression-format zstd

Reading compressed bags
-----------------------

``ros2 bag play`` and ``ros2 bag convert`` detect the compression from
``metadata.yaml`` and decompress the data, so there is nothing to configure.

In code, the plain ``SequentialReader`` does not decompress: on a bag with
``message`` compression it returns the compressed data.
Use a compression reader for compressed bags:
``rosbag2_compression::SequentialCompressionReader`` in C++, or
``rosbag2_py.SequentialCompressionReader`` in Python.
It refuses bags without compression, so read ``compression_mode`` from the
metadata first and pick the reader.
In C++, ``rosbag2_transport::ReaderWriterFactory::make_reader`` does that.

* In ``message`` mode each message is decompressed when it is read.
* In ``file`` mode each file is first decompressed to disk, next to the
  compressed one, with the original name.
  The decompressed files are deleted when the bag is closed.
  If the folder of the bag is not writable, the file is decompressed in a
  temporary directory instead.
  Either way, there must be space for the uncompressed file.

To get a bag without compression, convert it with an output that has no
compression mode; see :doc:`tutorials`.
``ros2 bag convert`` can also compress an existing bag.

Compression and MCAP
--------------------

The MCAP storage, the default, can also compress its own data in chunks.
It is chosen with ``--storage-preset-profile`` (``zstd_fast`` or
``zstd_small``) instead of ``--compression-mode``.
MCAP chunk compression is part of the file, so the bag can be read directly,
also by MCAP tools, and needs no decompression to disk.

Sizes of the same 6 s of camera images (``image_tools`` burgers, about 200
images of 320 × 240), recorded on one computer:

.. list-table::
   :header-rows: 1

   * - Options
     - Bag size
   * - none
     - 43.1 MiB
   * - ``--compression-mode message --compression-format zstd``
     - 1.2 MiB
   * - ``--storage-preset-profile zstd_fast``
     - 871.5 KiB
   * - ``--compression-mode file --compression-format zstd``
     - 490.4 KiB
   * - ``--storage-preset-profile zstd_small``
     - 284.1 KiB

These images compress very well; real images compress much less.
Use one kind of compression, not both: compressing already compressed data
only costs time.

New formats
-----------

A format is a pair of plugins, a compressor and a decompressor.
See :doc:`writing_a_plugin`.
