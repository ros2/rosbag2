Reference
=========

.. contents::
   :local:
   :depth: 1

The launch file
---------------

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=<benchmark.yaml> producers:=<producers.yaml>

Both arguments are required. Relative paths are relative to the current directory.
They are declared launch arguments, so the launch file can also be run by path
(``ros2 launch <path>/benchmark_launch.py ...``) and ``--show-args`` lists them:

.. code-block:: console

   $ ros2 launch --show-args rosbag2_performance_benchmarking benchmark_launch.py
   Arguments (pass arguments as '<name>:=<value>'):

       'benchmark':
           Path to the benchmark description file (yaml)

       'producers':
           Path to the producers description file (yaml)

A missing argument or file stops the launch before anything runs:

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=writer_only.yaml
   [ERROR] [launch]: Caught exception in launch (see debug for traceback): Included launch description missing required argument 'producers' (description: 'Path to the producers description file (yaml)'), given: [benchmark]

The launch file runs every combination of the ``parameters`` lists of the benchmark file,
``repeat_each`` times, one after the other.
The number of runs is ``repeat_each`` times the product of the lengths of the lists.
It stops the whole benchmark if a run fails (the producer, the recorder or the results writer exits
with an error).

The benchmark file
------------------

All keys are under ``rosbag2_performance_benchmarking.benchmark_node.ros__parameters.benchmark``.

``summary_result_file``
   Name of the results file, created in the benchmark directory. The shipped files use
   ``results.csv``, which is also the name ``report_gen.py`` reads.

``bag_root_folder``
   Directory where the benchmark directory is created.

``repeat_each``
   How many times to run each combination.

``no_transport``
   ``True`` for the writer-only benchmark (``writer_benchmark``), ``False`` for the end-to-end one
   (``benchmark_publishers`` and ``ros2 bag record``).

``preserve_bags``
   ``False`` deletes the bag files after each run and writes their sizes to ``bagfiles_info.yaml``.
   ``True`` keeps them. Large loads write gigabytes per run.

``producers_cpu_affinity``, ``recorder_cpu_affinity``
   Optional lists of CPU indices. The first one applies to the publishers and to the launch process,
   the second one to the recorder, or to ``writer_benchmark`` in the writer-only benchmark.
   Empty or missing: no pinning.

``parameters``
   Lists of values to combine. Each list needs at least one element.

   ``storage_id``
      Storage plugins, for example ``mcap`` and ``sqlite3``. Only these two are supported by the
      launch file.
   ``max_cache_size``
      Cache sizes in bytes (``--max-cache-size``).
   ``max_bag_size``
      Bag file split sizes in bytes (``-b``); ``0`` means no splitting.
   ``compression``
      Compression formats, such as ``zstd``; ``""`` means no compression. Compression uses the
      ``message`` mode.
   ``compression_queue_size``
      ``--compression-queue-size`` values.
   ``compression_threads``
      ``--compression-threads`` values; ``0`` lets rosbag2 choose.
   ``storage_config_file``
      Names of files in the ``config/storage`` directory of the installed package, or ``""`` for no
      file.

The producers file
------------------

All keys are under ``rosbag2_performance_benchmarking_node.ros__parameters.publishers``.

``publisher_groups``
   Names of the groups. Every name needs a block with the same name.

``wait_for_subscriptions`` (default ``True``)
   End-to-end only. Wait until every topic has a subscriber before publishing; give up with an
   error after 5 seconds.

``number_of_threads`` (default ``0``)
   End-to-end only. Size of the thread pool that runs the publishers; ``0`` means one thread per
   topic. ``writer_benchmark`` ignores it with a warning.

``<group>.publishers_count``
   Number of topics in the group.

``<group>.topic_root``
   Topic names are ``<topic_root>_1`` to ``<topic_root>_<publishers_count>``, prefixed with
   ``/rosbag2_performance_benchmarking_node/`` in the end-to-end benchmark.

``<group>.msg_count_each``
   Messages per topic.

``<group>.rate_hz``
   Messages per second on each topic. ``0`` is rejected. ``writer_benchmark`` waits a whole number
   of milliseconds between messages (``1000 / rate_hz``), so rates above 100 Hz are only
   approximate there; ``benchmark_publishers`` keeps the rate.

``<group>.msg_size_bytes``
   Message size. Required for ``ByteArray`` messages; only ``ByteArray``, ``Image`` and
   ``PointCloud2`` can be resized.

``<group>.msg_type`` (default ``rosbag2_performance_benchmarking_msgs::msg::ByteArray``)
   End-to-end only. One of ``ByteArray`` or the ``sensor_msgs`` types ``BatteryState``,
   ``CameraInfo``, ``ChannelFloat32``, ``CompressedImage``, ``FluidPressure``, ``Illuminance``,
   ``Image``, ``Imu``, ``JointState``, ``Joy``, ``JoyFeedbackArray``, ``LaserEcho``, ``LaserScan``,
   ``MagneticField``, ``MultiDOFJointState``, ``MultiEchoLaserScan``, ``NavSatFix``, ``PointCloud``,
   ``PointCloud2``, ``PointField``, ``Range``, ``RelativeHumidity``, ``Temperature`` and
   ``TimeReference``, written as ``sensor_msgs::msg::Image``.

``<group>.qos.qos_depth`` (default ``10``), ``<group>.qos.qos_reliability`` (default ``reliable``), ``<group>.qos.qos_durability`` (default ``volatile``)
   End-to-end only. Reliability is ``reliable`` or ``best_effort``; durability is ``volatile`` or
   ``transient_local``. Other values are ignored and the default is kept.

The executables
---------------

The launch file starts them with the node name ``rosbag2_performance_benchmarking_node``, the
producers file and these parameters. They can also be run on their own with
``ros2 run rosbag2_performance_benchmarking <name> --ros-args --params-file <producers.yaml> -p ...``.

``writer_benchmark``
   Writer-only benchmark. Bag parameters: ``storage_id`` (default: the rosbag2 default plugin),
   ``max_cache_size`` (default ``10000000``), ``max_bag_size`` (default ``0``), ``bag_folder``
   (default ``/tmp/rosbag2_test``), ``storage_config_file``, ``compression_format``,
   ``compression_queue_size`` (default ``1``) and ``compression_threads`` (default ``0``).

``benchmark_publishers``
   Publishes the load of the producers file and exits when all messages are sent. It prints
   ``Producer threads finished``, which the launch file uses to measure its CPU load.

``results_writer``
   Reads ``<bag_folder>/metadata.yaml`` and appends the results to ``results_file``
   (default ``<bag_folder>/results.csv``). The launch file also passes ``producer_cpu_usage``,
   ``recorder_cpu_usage`` and ``cpu_usage_per_core``.

In the end-to-end benchmark the recorder is
``ros2 bag record -e '\/.*_benchmarking_node\/.*'`` with the options of the run, so it records only
the benchmark topics.

Output files
------------

``<bag_root_folder>/<benchmark>_<producers>_<transport|no_transport>_<date>_<time>/``
   One directory per benchmark, named after the two configuration files.

``benchmark.yaml``, ``producers.yaml``
   Copies of the input files, written when the benchmark finishes.

``run_<i>_<storage>_<cache>_<compression>_<queue>_<threads>_<storage config>_<max bag size>/``
   One directory per run, with the bag's ``metadata.yaml``. ``<i>`` is the repetition;
   ``default_compression`` and ``default_config`` mean no compression and no storage configuration
   file.

``bagfiles_info.yaml``
   Size of each bag file and the total, when ``preserve_bags`` is ``False``.

``results.csv``
   One line per publisher group and run, separated by spaces, with a header line. The columns are:

   ``storage_id``, ``instances`` (``publishers_count``), ``frequency`` (``rate_hz``),
   ``message_size``, ``total_messages_sent`` (``msg_count_each``, per topic), ``cache_size``,
   ``max_bagfile_size``, ``storage_config`` (full path, empty for none), ``compression`` (empty
   for none), ``compression_queue``, ``compression_threads``, ``total_produced`` (messages of the
   group), ``total_recorded_count`` (messages of the group found in the bag),
   ``producer_cpu_usage`` and ``recorder_cpu_usage`` (percent, one core = 100), and ``core_0`` to
   ``core_<N>`` (load of each core, in percent).

   In the writer-only benchmark the writer is a single process: its load is in
   ``recorder_cpu_usage`` and ``producer_cpu_usage`` is ``0.00``.

The report script
-----------------

``scripts/report_gen.py -i <benchmark directory>`` is in the sources, not installed. It reads
``results.csv``, ``benchmark.yaml`` and ``producers.yaml`` and prints, for each combination of
compression, compression queue, compression threads and bag size, the minimum, average and maximum
share of recorded messages per storage configuration file and cache size.
It doesn't split the results by ``storage_id``.

Shipped configurations
----------------------

The package installs these files in ``share/rosbag2_performance_benchmarking/config``.

Benchmarks (``config/benchmarks``):

``default_no_transport.yaml``, ``default_benchmark_producers.yaml``
   Writer-only and end-to-end. MCAP and SQLite, 100 MB and 500 MB caches, no splitting and 1 GB
   files: 8 runs. Writes to ``/tmp/rosbag2_performance_default``.

``dispatch_latency.yaml``
   End-to-end, MCAP, one run, keeps the bags, pins the producers to cores 0-2 and the recorder to
   cores 3-7 (for an 8-core machine). Writes to ``/tmp/rosbag2_dispatch_latency``.

``test/test_no_transport.yaml``, ``test/test_benchmark_producers.yaml``
   Used by the built-in test: MCAP and SQLite, 100 MB cache. Write to
   ``/tmpfs/rosbag2_performance_test``.

Producers (``config/producers``):

``100MBs_raw.yaml``, ``200MBs_raw.yaml``, ``300MBs_raw.yaml``
   20 topics at 25 Hz with 200, 400 or 600 KB messages: 100, 200 or 300 MB/s for 40 seconds,
   transient local.

``automotive.yaml``
   30 topics in 7 groups: lidars (``PointCloud2``), six 3.75 MB cameras (``Image``) at 24 Hz,
   radars, GPS, IMU and ultrasonic sensors. About 570 MB/s for 10 seconds.

``mixed_110Mbs.yaml``
   500 topics with 100-byte messages at 200 Hz, plus one 5 MB topic at 10 Hz (best effort): about
   60 MB/s for 10 seconds.

``mixed_110Mbs_low_pubs_count.yaml``
   100 topics with 500-byte messages at 200 Hz, plus one 10 MB topic at 10 Hz (best effort): about
   110 MB/s for 10 seconds.

``many_small_200hz.yaml`` to ``many_small_1000hz.yaml``
   200 topics with 128-byte messages at 200, 400, 600, 800 or 1000 Hz, for 5 seconds: from 40,000
   to 200,000 messages per second.

Storage configurations (``config/storage``), for SQLite:

``storage_optimized.yaml``
   ``journal_mode = MEMORY`` and ``synchronous = OFF``, which are the SQLite plugin defaults.

``storage_resilient.yaml``
   ``journal_mode = WAL`` and ``synchronous = NORMAL``.
