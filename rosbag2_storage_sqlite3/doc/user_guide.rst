Using the SQLite storage plugin
===============================

``rosbag2_storage_sqlite3`` lets ``ros2 bag`` read and write bags as
`SQLite <https://www.sqlite.org>`_ database files with the ``.db3``
extension.
The default storage of ``ros2 bag`` is MCAP (see
`rosbag2_storage_mcap <https://docs.ros.org/en/rolling/p/rosbag2_storage_mcap/>`_),
so choose SQLite with ``-s sqlite3`` when recording:

.. code-block:: console

   $ ros2 bag record -s sqlite3 -o my_bag --topics /chatter
   $ ros2 bag info my_bag
   $ ros2 bag play my_bag

``ros2 bag info`` and ``ros2 bag play`` accept the bag directory or a single
``.db3`` file, and detect the storage by themselves.
To give it explicitly, use ``ros2 bag info -s sqlite3`` or
``ros2 bag play -i <path> sqlite3``.
The `ros2bag documentation <https://docs.ros.org/en/rolling/p/ros2bag/>`_
describes all the commands.

.. contents::
   :local:

What is in a .db3 file
----------------------

.. image:: images/sqlite_layout.png
   :alt: A bag directory with metadata.yaml and one .db3 file per split.
         Each .db3 file has the tables messages, topics,
         message_definitions, metadata and schema.

Each ``.db3`` file is a complete SQLite database with these tables:

``messages``
   One row per message: the ``id`` of its topic in ``topics``, the time
   when the recorder received it in nanoseconds (``timestamp``), and the
   serialized message (``data``).
   The table has an index on ``timestamp``, which is the order used for
   playback.

``topics``
   One row per topic: name, type, serialization format (``cdr``), the QoS
   profiles of the publishers as YAML, and the hash of the type description.

``message_definitions``
   The full definition of each message type, with encoding ``ros2msg``.
   Tools can decode the messages without having the message packages
   installed.

``metadata``
   The bag metadata, the same as in ``metadata.yaml``.
   The recorder adds a row when it opens the file and another one when it
   closes it; readers use the last one.
   This is why ``ros2 bag reindex`` can rebuild a lost ``metadata.yaml``.

``schema``
   The version of this layout (``4``) and the ROS distribution that
   recorded the bag.

The plugin also reads files with older layouts: version 3 has no message
definitions, version 2 has no ``schema`` and ``metadata`` tables, and
version 1 has no QoS profiles either.

Because the file is a normal SQLite database, any SQLite tool can open it,
for example the ``sqlite3`` command or the ``sqlite3`` module of Python, as
shown in :doc:`tutorials`.

Writer settings
---------------

SQLite is configured with `pragmas <https://www.sqlite.org/pragma.html>`_.
When recording, the plugin uses these unless you change them:

* ``journal_mode = MEMORY``: the rollback journal is kept in memory.
* ``synchronous = OFF``: SQLite does not wait for the data to reach the
  disk.

This is the fastest way to write, but if the computer loses power or the
recorder crashes in the middle of a write, the file can be damaged.
Only the file being written is at risk: when the bag is split, the files that
are already closed are complete.

There are two ways to change the settings, and they can be combined:

1. A **preset profile**, with ``--storage-preset-profile``.
2. A **storage configuration file**, with ``--storage-config-file``.

A pragma in the configuration file wins over the same pragma in the preset.

Preset profiles
^^^^^^^^^^^^^^^

``ros2 bag record -s sqlite3 --help`` lists them:

``none``
   The defaults above.
   For normal recording.

``resilient``
   ``journal_mode = WAL``, ``synchronous = NORMAL``.

   SQLite writes the changes to a write-ahead log first, so a crash does not
   leave the database half written.
   Writing is slower; see `Write speed`_.

The presets only change how bags are written.

Storage configuration file
^^^^^^^^^^^^^^^^^^^^^^^^^^

The file is a YAML map with a ``read`` and a ``write`` section, each one with a
list of pragmas:

.. code-block:: yaml

   read:
     pragmas: []
   write:
     pragmas: ["journal_mode = WAL", "synchronous = FULL"]

* ``ros2 bag record`` uses ``write``, and reading (``ros2 bag play``,
  ``ros2 bag convert``) uses ``read``.
  The section for what the command does has to be in the file, even if its
  list is empty; otherwise the command stops with
  ``Exception on parsing sqlite3 config file: bad conversion``.
* Each entry is the text that follows ``PRAGMA``, for example
  ``"cache_size = 1000"``.
  Write the pragma name alone: the ``schema.`` prefix of the SQLite
  documentation is a placeholder for a database name.
* The characters ``'``, ``;`` and ``"`` are not allowed inside an entry.
* A pragma name that SQLite does not know stops the command, for example:

  .. code-block:: text

     Failed to setup storage. Error: Statement returned empty value while result was expected: 'PRAGMA journal_mod;'

Write speed
^^^^^^^^^^^

How much the settings cost depends on the disk and on how the messages are
written.
These numbers are from one run of the ``write_speed.py`` script of
:doc:`tutorials`, writing messages of 1 KB on the computer used to write this
page:

.. list-table::
   :header-rows: 1

   * - Settings
     - Default cache
     - No cache
   * - ``none``
     - 554097 messages/s
     - 89076 messages/s
   * - ``resilient``
     - 252792 messages/s
     - 8887 messages/s
   * - ``journal_mode = WAL``, ``synchronous = FULL``
     - 244590 messages/s
     - 1667 messages/s

* With the default cache of ``ros2 bag record`` (``--max-cache-size`` of
  100 MiB), messages are written in batches, one transaction per batch.
  ``resilient`` is about half as fast as ``none``.
* With ``--max-cache-size 0``, each message is its own transaction and waits
  for the disk when ``synchronous`` is ``NORMAL`` or ``FULL``.
  ``synchronous = FULL`` is then tens of times slower.

The numbers change from run to run, but the order stays the same.

WAL mode
^^^^^^^^

With ``resilient``, or with ``journal_mode = WAL`` in the configuration file:

* While recording, there are two more files next to each ``.db3`` file:
  ``.db3-wal`` and ``.db3-shm``.
  After a crash, the recorded messages can be only in the ``.db3-wal`` file,
  so keep it together with the ``.db3`` file.
* When a file is closed, at the end of the recording or when the bag is split,
  its messages are moved into the ``.db3`` file and the file is switched back
  to the default journal mode.
  The ``.db3-wal`` and ``.db3-shm`` files go away, and the bag can be played
  from a read-only directory.

A file that was not closed, after a crash, or recorded with an older version
of this plugin stays in WAL mode.
Readers then need write access to the bag directory, also to play the bag;
from a read-only directory ``ros2 bag play`` stops with
``attempt to write a readonly database``.
To copy or archive such a bag, switch the file back to the normal journal
mode first.
This also moves the messages from the ``.db3-wal`` file into the ``.db3``
file:

.. code-block:: console

   $ sqlite3 my_bag/0_my_bag_<date>.db3 "PRAGMA journal_mode=DELETE;"
   delete

Splitting
---------

With ``--max-bag-size`` (``-b``), the recorder closes the current ``.db3``
file and opens a new one when it reaches the size.
An empty SQLite database already needs some space, so the smallest size
accepted is 86016 bytes (84 KiB):

.. code-block:: text

   Invalid bag splitting size given. Please provide a value greater than 86016. Specified value of 50000

The files end up a little bigger than the limit, because the size is checked
after each batch of messages is written.

Limits
------

* A message can have up to 1000000000 bytes, the default maximum size of a
  value in SQLite.
  Bigger messages are not written: the recorder logs a warning with the
  topic and the size, and goes on.
* Only the receive time of each message is stored, not the time when it was
  sent.

Choosing between SQLite and MCAP
--------------------------------

Both storages work with all ``ros2 bag`` commands, and
``ros2 bag convert`` turns one into the other (see :doc:`tutorials`).
SQLite is handy when you want to look at a bag with SQL or with tools that
read SQLite databases.
MCAP files are smaller, can be compressed by chunks, and can be opened by
tools outside ROS, which is why MCAP is the default.
