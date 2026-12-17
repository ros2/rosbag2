Tutorials
=========

These tutorials use small loads so that each benchmark takes a minute or two and writes a few
megabytes.
The example files are in ``doc/examples`` of this package; run the commands from the directory
that holds them.
Start with :doc:`getting_started` if you haven't run a benchmark yet.

.. contents::
   :local:
   :depth: 1

Check the disk first
--------------------

rosbag2 can't write faster than the disk for long: the cache only absorbs short peaks.
Before benchmarking rosbag2, measure the disk where the bags will be written.
``dd`` gives a rough figure; run it in that directory:

.. code-block:: console

   $ dd if=/dev/zero of=output conv=fdatasync bs=384k count=1k; rm -f output
   1024+0 records in
   1024+0 records out
   402653184 bytes (403 MB, 384 MiB) copied, 0.224719 s, 1.8 GB/s

This writes 384 MiB of zeros and waits until they are on the disk.
The result depends on what else the machine is doing, so run it several times.
Tools such as ``fio``, ``iotop`` or ``ioping`` give more detailed figures.

To see which system calls the recorder spends its time in, run it under ``strace -c``.
``-f`` follows the recorder's threads, and the summary is printed when you stop it with Ctrl+C:

.. code-block:: console

   $ strace -f -c -o strace.txt ros2 bag record -o strace_bag /rosout
   $ head -6 strace.txt
   % time     seconds  usecs/call     calls    errors syscall
   ------ ----------- ----------- --------- --------- ------------------
    90,82    0,643429        7846        82         1 futex
     5,89    0,041701         622        67         1 recvmsg
     0,96    0,006786           1      5930           read
     0,60    0,004257           0      4765           lseek

The end-to-end benchmark
------------------------

With ``no_transport: False`` the messages go through ROS 2: ``benchmark_publishers`` publishes them
and ``ros2 bag record`` records them.
``end_to_end.yaml`` is the benchmark of :doc:`getting_started` with only that line changed:

.. literalinclude:: examples/end_to_end.yaml
   :language: yaml
   :emphasize-lines: 8

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=end_to_end.yaml producers:=small_producers.yaml
   [INFO] [launch.user]: Launching benchmark!
   [INFO] [ros2-1]: process started with pid [N]
   [ros2-1] [INFO] [rosbag2_recorder]: Starting recording to '/tmp/rosbag2_benchmark/end_to_end_small_producers_transport_2026-12-17_15-43-12/run_0_mcap_100000_default_compression_1_0_default_config_0'
   [ros2-1] [INFO] [rosbag2_recorder]: Listening for topics...
   [ros2-1] [INFO] [rosbag2_recorder]: Recording...
   [INFO] [benchmark_publishers-2]: process started with pid [N]
   [INFO] [launch.user]: -----------1/8-----------
   [ros2-1] [INFO] [rosbag2_recorder]: Subscribed to topic '/rosbag2_performance_benchmarking_node/small_1'
   [ros2-1] [INFO] [rosbag2_recorder]: Subscribed to topic '/rosbag2_performance_benchmarking_node/large_1'
   ...
   [benchmark_publishers-2] [INFO] [rosbag2_performance_benchmarking_node]: Producer threads finished
   [benchmark_publishers-2] [INFO] [rosbag2_performance_benchmarking_node]: Benchmark terminated
   [INFO] [benchmark_publishers-2]: process has finished cleanly [pid N]
   [ros2-1] [WARN] [rosbag2_cpp]: Cache buffers lost messages per topic:
   [ros2-1] 	/rosbag2_performance_benchmarking_node/small_3: 1
   [ros2-1] 	/rosbag2_performance_benchmarking_node/small_4: 1
   [ros2-1] 	/rosbag2_performance_benchmarking_node/small_2: 1
   [ros2-1] Total lost: 3
   [ros2-1] [INFO] [rosbag2_recorder]: Recording stopped
   [ros2-1] [WARN] [rosbag2_recorder]: Number of messages lost in the recorder: 3
   [INFO] [ros2-1]: process has finished cleanly [pid N]
   [INFO] [results_writer-3]: process started with pid [N]
   ...
   [INFO] [launch.user]: Benchmark finished!

The order is the one in the diagram of :doc:`getting_started`: the recorder starts, the publishers
start once it prints ``Listening for topics...``, and the recorder is stopped when the publishers
are done.
The publishers wait until the recorder has subscribed to every topic before they start
(``wait_for_subscriptions``), so the first messages are not missed.
Each run takes about 14 seconds here, so the 8 runs took two minutes.

The recorder reports two kinds of loss:

- ``lost in the recorder``: messages that arrived but didn't fit in the cache;
- ``lost on the transport layer``: messages that the middleware dropped before they reached the
  recorder, which only the end-to-end benchmark can show.

``results.csv`` has the same columns as for the writer-only benchmark.
``producer_cpu_usage`` and ``recorder_cpu_usage`` are now the CPU load of the
``benchmark_publishers`` and ``ros2 bag record`` processes:

.. code-block:: text

   storage_id instances frequency message_size total_messages_sent cache_size max_bagfile_size storage_config compression compression_queue compression_threads total_produced total_recorded_count producer_cpu_usage recorder_cpu_usage
   mcap 10 100 1000 200 100000 0   1 0 2000 1997 2.70 1.70
   mcap 1 10 1000000 20 100000 0   1 0 20 20 2.70 1.70
   sqlite3 10 100 1000 200 100000 0   1 0 2000 1996 2.30 2.00
   sqlite3 1 10 1000000 20 100000 0   1 0 20 20 2.30 2.00
   ...

Compare storage plugins and cache sizes
---------------------------------------

Every value in the ``parameters`` section of the benchmark file is a list, and the benchmark runs
every combination of them.
``end_to_end.yaml`` already compares two storage plugins and two cache sizes:

.. code-block:: yaml

   storage_id: ["mcap", "sqlite3"]
   max_cache_size: [100000, 10000000]

``report_gen.py`` shows each storage plugin, storage configuration and cache size separately:

.. code-block:: console

   $ ros2 run rosbag2_performance_benchmarking report_gen.py -i /tmp/rosbag2_benchmark/end_to_end_small_producers_transport_2026-12-17_18-28-19
   ...
   Results:
   	Repetitions: 2
   	Max bagfile size: 0
   	Compression: <default>
   	Compression threads: 0
   	Compression queue size: 1
   	Recorded messages for different caches, storage plugins and storage config:
   		storage: mcap, storage config: default:
   			cache 100,000 - min: 99.75%, average: 99.89%, max: 100.00%
   			cache 10,000,000 - min: 100.00%, average: 100.00%, max: 100.00%
   		storage: sqlite3, storage config: default:
   			cache 100,000 - min: 95.00%, average: 98.52%, max: 100.00%
   			cache 10,000,000 - min: 99.65%, average: 99.86%, max: 100.00%
   ======================== end of report ========================

Use ``repeat_each`` to run each combination several times: single runs vary, as the two
repetitions in ``results.csv`` show.

Compression and storage configuration files
--------------------------------------------

``compression`` takes compression formats (an empty string means no compression), and
``storage_config_file`` takes the names of files in the ``config/storage`` directory of this
package.
``compare_storage_options.yaml`` tries zstd and the ``storage_resilient.yaml`` SQLite pragmas,
with the writer-only benchmark:

.. literalinclude:: examples/compare_storage_options.yaml
   :language: yaml
   :emphasize-lines: 16,19

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=compare_storage_options.yaml producers:=small_producers.yaml
   ...
   [INFO] [launch.user]: -----------4/4-----------
   [INFO] [launch.user]: ---------------------------
   [INFO] [launch.user]: Benchmark finished!

``report_gen.py`` prints one block per compression setting, split by storage plugin and storage configuration:

.. code-block:: text

   Results:
   	Repetitions: 1
   	Max bagfile size: 0
   	Compression: <default>
   	Compression threads: 0
   	Compression queue size: 1
   	Recorded messages for different caches, storage plugins and storage config:
   		storage: sqlite3, storage config: default:
   			cache 10,000,000 - min: 100.00%, average: 100.00%, max: 100.00%
   		storage: sqlite3, storage config: storage_resilient.yaml:
   			cache 10,000,000 - min: 100.00%, average: 100.00%, max: 100.00%
   ======================== end of report ========================
   Results:
   	Repetitions: 1
   	Max bagfile size: 0
   	Compression: zstd
   	Compression threads: 0
   	Compression queue size: 1
   	Recorded messages for different caches, storage plugins and storage config:
   		storage: sqlite3, storage config: default:
   			cache 10,000,000 - min: 63.00%, average: 76.50%, max: 90.00%
   		storage: sqlite3, storage config: storage_resilient.yaml:
   			cache 10,000,000 - min: 65.10%, average: 80.05%, max: 95.00%
   ======================== end of report ========================

With zstd, about a fifth of the messages were lost: compressing every message with one thread and a
queue of one message is slower than the load.
Try larger ``compression_queue_size`` and ``compression_threads`` values to see how much they help.
Keep in mind that the generated messages are random bytes, which compress poorly, so the results
say little about how compression behaves with real sensor data.

With compression, the benchmark uses the ``message`` compression mode.
``storage_config_file`` names are looked up in ``config/storage`` of the installed package; the
two shipped files are described in :doc:`reference`.

Compare QoS settings
--------------------

The QoS of the publishers is part of the producers file, so comparing QoS settings means running
the same benchmark with two producers files.
``qos_reliable.yaml`` and ``qos_best_effort.yaml`` differ only in ``qos_reliability``:

.. literalinclude:: examples/qos_best_effort.yaml
   :language: yaml
   :emphasize-lines: 12-15

``mcap_end_to_end.yaml`` is an end-to-end benchmark with one storage plugin and one cache size:

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=mcap_end_to_end.yaml producers:=qos_reliable.yaml
   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=mcap_end_to_end.yaml producers:=qos_best_effort.yaml

Each run creates its own benchmark directory, named after the producers file:

.. code-block:: console

   $ cut -d' ' -f1-5,12-15 /tmp/rosbag2_benchmark/mcap_end_to_end_qos_reliable_transport_*/results.csv
   storage_id instances frequency message_size total_messages_sent total_produced total_recorded_count producer_cpu_usage recorder_cpu_usage
   mcap 20 500 10000 1000 20000 20000 9.90 7.70
   mcap 20 500 10000 1000 20000 20000 9.30 7.40
   $ cut -d' ' -f1-5,12-15 /tmp/rosbag2_benchmark/mcap_end_to_end_qos_best_effort_transport_*/results.csv
   storage_id instances frequency message_size total_messages_sent total_produced total_recorded_count producer_cpu_usage recorder_cpu_usage
   mcap 20 500 10000 1000 20000 20000 7.00 6.70
   mcap 20 500 10000 1000 20000 20000 8.30 7.40

At 100 MB/s both settings recorded every message on this machine; best effort used a bit less CPU.
Raise ``rate_hz``, ``msg_size_bytes`` or ``publishers_count`` until the two settings differ.
The recorder adapts its subscriptions to the QoS of the publishers, so it doesn't need to be
configured.

Describe your own load
----------------------

A producers file has a list of publisher groups, and one block of parameters per group.
Each group creates ``publishers_count`` topics named ``<topic_root>_1``, ``<topic_root>_2``, ...
under the ``rosbag2_performance_benchmarking_node`` namespace, and each topic gets
``msg_count_each`` messages at ``rate_hz``:

.. code-block:: yaml

   rosbag2_performance_benchmarking_node:
     ros__parameters:
       publishers:
         publisher_groups: ["cameras", "imu"]   # every group listed here needs a block below
         wait_for_subscriptions: True
         cameras:
           publishers_count: 2
           topic_root: "camera"
           msg_type: "sensor_msgs::msg::Image"
           msg_size_bytes: 3750000
           msg_count_each: 240
           rate_hz: 24
         imu:
           publishers_count: 1
           topic_root: "imu"
           msg_size_bytes: 400
           msg_count_each: 1000
           rate_hz: 100
           qos:
             qos_reliability: "best_effort"

``msg_type`` selects the message type in the end-to-end benchmark.
The default, ``rosbag2_performance_benchmarking_msgs::msg::ByteArray``, is a byte array filled with
random data.
``sensor_msgs`` types can be used too, but only ``ByteArray``, ``Image`` and ``PointCloud2`` can be
given a ``msg_size_bytes``; leave it out for the others.
The writer-only benchmark always writes ``ByteArray`` messages.

How long a run takes is ``msg_count_each / rate_hz`` of the slowest group.
The shipped configurations in ``config/producers`` are good starting points; :doc:`reference`
lists their load.

CPU affinity and threads
------------------------

To keep the publishers from stealing CPU time from the recorder, pin them to different cores in the
benchmark file:

.. code-block:: yaml

   producers_cpu_affinity: [0, 1]   # benchmark_publishers (and the launch process itself)
   recorder_cpu_affinity: [2, 3]    # ros2 bag record, or writer_benchmark

The values are CPU indices, as in ``taskset``.
In the writer-only benchmark there is only one process, which gets ``recorder_cpu_affinity``;
``producers_cpu_affinity`` is ignored and the launch file prints a warning.
Leave both lists empty, or remove them, to let the operating system decide.

``benchmark_publishers`` runs the publishers in a pool of threads, one per topic by default.
Set ``number_of_threads`` in the producers file (next to ``publisher_groups``) to use fewer:

.. code-block:: yaml

   publishers:
     publisher_groups: ["10Mbs_many_frequent_small", "100Mbs_large"]
     number_of_threads: 16

The CPU load columns of ``results.csv`` show the effect: ``core_0`` to ``core_N`` are the load of
each core during the run.

The built-in benchmark tests
----------------------------

The package has a launch test that runs the writer-only and the end-to-end benchmarks with the
``100MBs_raw`` and ``automotive`` loads, and fails if less than 95% of the messages are recorded.
It is not built by default; enable it with ``ENABLE_ROSBAG2_BENCHMARK_TESTS``:

.. code-block:: console

   $ colcon build --packages-select rosbag2_performance_benchmarking --cmake-args -DENABLE_ROSBAG2_BENCHMARK_TESTS=ON
   $ colcon test --packages-select rosbag2_performance_benchmarking

The test configurations in ``config/benchmarks/test`` write to ``/tmpfs/rosbag2_performance_test``,
so the machine needs a RAM disk mounted at ``/tmpfs``, and enough memory for the 100 MB/s and
570 MB/s loads.
The same option also enables the linters of the package.
