Using the MCAP storage plugin
=============================

``rosbag2_storage_mcap`` lets ``ros2 bag`` read and write bags in the
`MCAP <https://mcap.dev>`_ file format.
MCAP is the default storage format of ``ros2 bag``, so there is nothing to
configure: ``ros2 bag record`` writes ``.mcap`` files unless you choose another
storage with ``-s``.

.. code-block:: console

   $ ros2 bag record -o my_bag --topics /chatter
   $ ros2 bag info my_bag
   $ ros2 bag play my_bag

``ros2 bag info`` and ``ros2 bag play`` accept the bag directory or a single
``.mcap`` file, and detect the storage by themselves.
To give it explicitly, use ``ros2 bag info -s mcap`` or ``ros2 bag play -i <path> mcap``.

.. contents::
   :local:

What is in an MCAP file
-----------------------

.. image:: images/mcap_layout.png
   :alt: An MCAP file: header, rosbag2 metadata, a data section with chunks
         and message indexes, and a summary section with the schemas,
         channels, statistics and indexes, followed by the footer.

* Messages are grouped in **chunks**, which can be compressed.
  After each chunk there is a **message index**, so a reader can find the
  messages of one topic or one time range without reading everything.
* The **summary** at the end of the file lists the topics, the message counts
  and where each chunk is.
  ``ros2 bag info`` reads only this part.
* Each topic type is stored as a **schema** with the full message definition
  (encoding ``ros2msg``).
  Tools such as `Foxglove <https://foxglove.dev>`_ can decode the messages
  without having the message packages installed.
* The ``metadata.yaml`` of the bag is also stored in the file, in a metadata
  record named ``rosbag2``.
  This is why ``ros2 bag reindex`` can rebuild it.

Writer options
--------------

The plugin writes files with these settings unless you change them:

* chunks of 768 KiB, not compressed;
* no CRC for the chunks, CRC for the summary;
* message indexes and summary.

There are two ways to change them, and they can be combined:

1. A **preset profile**, with ``--storage-preset-profile``.
2. A **storage configuration file**, with ``--storage-config-file``.

The plugin applies its defaults first, then the preset, and then the
configuration file, so the file can change any setting of the preset.

Preset profiles
^^^^^^^^^^^^^^^

``none``
   The defaults above.
   For normal recording.

``fastwrite``
   ``noChunking: true``, ``noSummaryCRC: true``.

   For robots with little CPU.
   Messages are written one by one, without chunks, message indexes or
   compression, so the files are as big as the raw data and readers have to
   go through the whole file (see :ref:`fastwrite-reading`).

``zstd_fast``
   ``compression: Zstd``, ``compressionLevel: Fastest``, ``noChunkCRC: true``.

   For saving disk space while recording, with little CPU.

``zstd_small``
   ``compression: Zstd``, ``compressionLevel: Slowest``,
   ``chunkSize: 4194304`` (4 MiB).

   For the smallest files.
   It needs more CPU, so it is best used with ``ros2 bag convert`` after
   recording.

For example, a few seconds of 320×240 images from ``cam2image`` take
12.3 MiB without compression and 60.6 KiB with ``zstd_small``
(see :doc:`tutorials`).

.. _fastwrite-reading:

Reading files written with ``fastwrite``
""""""""""""""""""""""""""""""""""""""""

Files written with ``fastwrite`` have no message index.
``ros2 bag play`` still works, also with ``--topics`` and ``--start-offset``,
but it reads the messages in the order they were written and prints:

.. code-block:: text

   [WARN] [rosbag2_storage_mcap]: attempted to read in receive timestamp order with no message index

To get an indexed and compressed copy, convert the bag after recording, as
shown in :doc:`tutorials`.

Storage configuration file
^^^^^^^^^^^^^^^^^^^^^^^^^^

The file is a YAML map with any of these keys; the booleans are ``true`` or
``false``.
Keys that are not listed are ignored with a warning, for example a misspelled
key.
A value that is not valid stops the recording with an error that lists the
valid values.

``chunkSize``: bytes, default ``786432``
   Target uncompressed size of a chunk.
   A chunk is written when it reaches this size.

``compression``: ``"None"``, ``"Lz4"`` or ``"Zstd"``, default ``"None"``
   Compression of the chunks.
   The values are case sensitive.

``compressionLevel``: ``"Fastest"``, ``"Fast"``, ``"Default"``, ``"Slow"`` or ``"Slowest"``, default ``"Default"``
   Slower levels give smaller files.

``forceCompression``: default ``false``
   Compress chunks even when compression does not make them smaller.

``noChunking``: default ``false``
   Write messages directly, without chunks.
   Disables compression and message indexes.

``noChunkCRC``: default ``true``
   Do not calculate a CRC for each chunk.
   Set it to ``false`` so that readers can detect corrupted chunks.

``noSummaryCRC``: default ``false``
   Do not calculate a CRC for the summary.

``enableDataCRC``: default ``false``
   Calculate a CRC for the whole data section.

``noAttachmentCRC``: default ``false``
   Do not calculate CRCs for attachments.

``noMessageIndex``: default ``false``
   Do not write message indexes.

``noSummary``: default ``false``
   Do not write the summary.
   Writing is a bit faster, but readers have to scan the whole file.

``noChunkIndex``, ``noStatistics``, ``noSummaryOffsets``, ``noRepeatedSchemas``, ``noRepeatedChannels``, ``noAttachmentIndex``, ``noMetadataIndex``: default ``false``
   Leave out parts of the summary.
   Only for special cases.

The keys are the fields of ``mcap::McapWriterOptions`` in the
`MCAP C++ library <https://github.com/foxglove/mcap/blob/main/cpp/mcap/include/mcap/writer.hpp>`_.

Example:

.. code-block:: yaml

   compression: "Lz4"
   compressionLevel: "Fast"
   chunkSize: 2097152
   noChunkCRC: false

.. code-block:: console

   $ ros2 bag record -o my_bag --topics /image --storage-config-file mcap_options.yaml

A value that is not valid stops the recording, for example with
``compression: "zstd"``:

.. code-block:: text

   Error: yaml-cpp: error at line 1, column 14: Failed to convert field 'compression': yaml-cpp: error at line 1, column 14: invalid value 'zstd', valid values are: None, Lz4, Zstd

A key that is not an option, for example ``compresion: "Zstd"``, is ignored
with a warning:

.. code-block:: text

   [WARN] [...] [rosbag2_storage_mcap]: Ignoring unknown key 'compresion' in the MCAP storage config file

Chunk compression and rosbag2 compression
-----------------------------------------

``ros2 bag record`` has its own compression options
(``--compression-mode`` and ``--compression-format``).
With MCAP, prefer the chunk compression of the plugin:

Chunk compression (``zstd_fast``, ``zstd_small`` or ``compression`` in the configuration file)
   A normal ``.mcap`` file.
   Readers decompress only the chunks they need, and other MCAP tools can
   open it.

``--compression-mode file``
   A ``.mcap.zstd`` file.
   It has to be decompressed completely before reading, and other MCAP tools
   cannot open it.

``--compression-mode message``
   A ``.mcap`` file where each message is compressed on its own.
   ``ros2 bag`` can read it, but other MCAP tools cannot decode the messages,
   and small messages compress badly.

Other tools
-----------

MCAP files can be opened with tools that are not part of ROS, for example the
`mcap command line tool <https://mcap.dev/guides/cli>`_ or
`Foxglove <https://foxglove.dev>`_.
They are not needed to use the plugin.
