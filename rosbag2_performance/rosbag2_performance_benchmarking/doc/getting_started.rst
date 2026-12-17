Getting started
===============

``rosbag2_performance_benchmarking`` measures how many messages rosbag2 manages to write to a bag
under a load that you describe in YAML files.
It answers questions like "does the recorder keep up with 20 cameras at 24 Hz?" or
"how much does a bigger cache, MCAP or compression change the share of recorded messages?".

What it measures
----------------

A benchmark is a set of *runs*.
Each run writes the same load to a bag with one combination of rosbag2 settings
(storage plugin, cache size, compression, ...) and then counts how many of the produced messages
ended up in the bag.
There are two kinds of benchmark:

Writer only (``no_transport: True``)
   The ``writer_benchmark`` program creates the messages in threads, puts them in queues and writes
   them with the rosbag2 C++ writer, as if they had been received.
   No publishers, no DDS, no ``ros2 bag record``: it measures the storage side of rosbag2 alone.

End to end (``no_transport: False``)
   The launch file starts ``ros2 bag record`` first.
   When the recorder prints ``Listening for topics...``, it starts ``benchmark_publishers``, which
   publishes the load on real topics.
   When the publishers are done, the recorder is stopped with SIGINT.
   This measures the whole recording pipeline, transport included.

After each run, ``results_writer`` reads the bag's ``metadata.yaml`` and appends one line per
publisher group to a results file.

.. image:: images/pipeline.png
   :alt: The benchmark launch file starts writer_benchmark, or ros2 bag record and then
         benchmark_publishers, once per combination of parameters; results_writer counts the
         recorded messages and appends them to results.csv.

Two YAML files describe a benchmark:

- the **benchmark** file: which rosbag2 settings to try, how many times, and where to write;
- the **producers** file: the load, as groups of publishers with a message size, a rate and a
  number of messages.

The package is part of rosbag2, so it is installed with it:

.. code-block:: console

   $ ros2 pkg executables rosbag2_performance_benchmarking
   rosbag2_performance_benchmarking benchmark_publishers
   rosbag2_performance_benchmarking results_writer
   rosbag2_performance_benchmarking writer_benchmark

A first benchmark
-----------------

The configurations shipped with the package (in ``config/``) are sized for a powerful machine and
can write gigabytes per run.
For a first try, create a directory with two small files.

``small_producers.yaml`` describes the load: ten topics with 1 KB messages at 100 Hz, and one topic
with 1 MB messages at 10 Hz, for 2 seconds:

.. literalinclude:: examples/small_producers.yaml
   :language: yaml

``writer_only.yaml`` tries MCAP and SQLite with a 100 KB and a 10 MB cache, twice each, so the
benchmark has 2 x 2 x 2 = 8 runs:

.. literalinclude:: examples/writer_only.yaml
   :language: yaml

Run it from that directory.
The launch file needs exactly the two arguments ``benchmark:=`` and ``producers:=``:

.. code-block:: console

   $ ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=writer_only.yaml producers:=small_producers.yaml
   [INFO] [launch]: Default logging verbosity is set to INFO
   Warning! With no_transport = True, producer_cpu_affinity will be ignored
   [INFO] [launch.user]: Launching benchmark!
   [INFO] [writer_benchmark-1]: process started with pid [N]
   [INFO] [launch.user]: -----------1/8-----------
   [writer_benchmark-1] [INFO] [rosbag2_performance_benchmarking_node]: WriterBenchmark parsing configurations
   ...
   [writer_benchmark-1] WriterBenchmark: creating 10 message producers with frequency 100 and message size in bytes 1000 for topic root of small. Each will send 200 messages before terminating
   ...
   [writer_benchmark-1] WriterBenchmark: creating 1 message producers with frequency 10 and message size in bytes 1000000 for topic root of large. Each will send 20 messages before terminating
   [writer_benchmark-1] [INFO] [rosbag2_performance_benchmarking_node]: Starting the WriterBenchmark
   [writer_benchmark-1] [INFO] [rosbag2_performance_benchmarking_node]: Producer threads finished
   [writer_benchmark-1] [INFO] [rosbag2_cpp]: Writing remaining messages from cache to the bag. It may take a while
   [writer_benchmark-1] [WARN] [rosbag2_cpp]: Cache buffers lost messages per topic:
   [writer_benchmark-1] 	large_1: 2
   [writer_benchmark-1] Total lost: 2
   [writer_benchmark-1] [INFO] [rosbag2_performance_benchmarking_node]: Benchmark terminated
   [INFO] [writer_benchmark-1]: process has finished cleanly [pid N]
   [INFO] [results_writer-2]: process started with pid [N]
   [INFO] [results_writer-2]: process has finished cleanly [pid N]
   [INFO] [launch.user]: ---------------------------
   ...
   [INFO] [launch.user]: Benchmark finished!

The first run already lost two of the 1 MB messages: its cache (100 KB) is smaller than one message.
The whole benchmark took about 25 seconds.

The results
-----------

Everything goes to a new directory under ``bag_root_folder``, named after the two configuration
files, the kind of benchmark and the start time:

.. code-block:: console

   $ ls /tmp/rosbag2_benchmark/writer_only_small_producers_no_transport_2026-12-17_15-42-30
   benchmark.yaml
   producers.yaml
   results.csv
   run_0_mcap_10000000_default_compression_1_0_default_config_0
   run_0_mcap_100000_default_compression_1_0_default_config_0
   run_0_sqlite3_10000000_default_compression_1_0_default_config_0
   run_0_sqlite3_100000_default_compression_1_0_default_config_0
   run_1_mcap_10000000_default_compression_1_0_default_config_0
   ...

``benchmark.yaml`` and ``producers.yaml`` are copies of the two input files.
Each ``run_*`` directory has the bag's ``metadata.yaml`` and a ``bagfiles_info.yaml`` with the size
of the bag files, which are deleted after the run unless ``preserve_bags`` is ``True``:

.. code-block:: console

   $ cd /tmp/rosbag2_benchmark/writer_only_small_producers_no_transport_2026-12-17_15-42-30
   $ cat run_0_mcap_100000_default_compression_1_0_default_config_0/bagfiles_info.yaml
   "bagfiles":
   - "0_run_0_mcap_100000_default_compression_1_0_default_config_0_2026_12_17-15_42_30.mcap":
       "size": 20108855
   "total_size": 20108855

``results.csv`` has one line per publisher group and run, separated by spaces.
These are its first columns (the rest are the CPU load of each core):

.. code-block:: text

   storage_id instances frequency message_size total_messages_sent cache_size max_bagfile_size storage_config compression compression_queue compression_threads total_produced total_recorded_count producer_cpu_usage recorder_cpu_usage
   mcap 10 100 1000 200 100000 0   1 0 2000 2000 0.00 4.80
   mcap 1 10 1000000 20 100000 0   1 0 20 18 0.00 4.80
   sqlite3 10 100 1000 200 100000 0   1 0 2000 2000 0.00 5.80
   sqlite3 1 10 1000000 20 100000 0   1 0 20 19 0.00 5.80
   mcap 10 100 1000 200 10000000 0   1 0 2000 2000 0.00 3.90
   mcap 1 10 1000000 20 10000000 0   1 0 20 20 0.00 3.90
   ...

``total_produced`` and ``total_recorded_count`` are the numbers to compare.
The :doc:`reference` describes every column.

For a summary, run ``report_gen.py`` with the benchmark directory:

.. code-block:: console

   $ ros2 run rosbag2_performance_benchmarking report_gen.py -i /tmp/rosbag2_benchmark/writer_only_small_producers_no_transport_2026-12-17_18-30-48
   ...
   Results:
   	Repetitions: 2
   	Max bagfile size: 0
   	Compression: <default>
   	Compression threads: 0
   	Compression queue size: 1
   	Recorded messages for different caches, storage plugins and storage config:
   		storage: mcap, storage config: default:
   			cache 100,000 - min: 100.00%, average: 100.00%, max: 100.00%
   			cache 10,000,000 - min: 100.00%, average: 100.00%, max: 100.00%
   		storage: sqlite3, storage config: default:
   			cache 100,000 - min: 95.00%, average: 98.75%, max: 100.00%
   			cache 10,000,000 - min: 100.00%, average: 100.00%, max: 100.00%
   ======================== end of report ========================

It first prints the producers configuration (left out here), then the share of recorded messages
per storage plugin and cache size: with a 10 MB cache nothing was lost.

Where to go next
----------------

- :doc:`tutorials` runs the end-to-end benchmark, compares storage plugins, compression, storage
  configurations and QoS, and explains how to write your own load.
- :doc:`reference` lists every parameter, the shipped configurations and the output files.
- The `report on the rosbag2 performance improvements
  <https://github.com/ros2/rosbag2/blob/rolling/rosbag2_performance/rosbag2_performance_benchmarking/docs/rosbag2_performance_improvements.pdf>`__
  (2021) explains how this package was used to tune rosbag2.
- For recording itself, see the `ros2bag <https://docs.ros.org/en/rolling/p/ros2bag/>`__ and
  `rosbag2_transport <https://docs.ros.org/en/rolling/p/rosbag2_transport/>`__ documentation.
