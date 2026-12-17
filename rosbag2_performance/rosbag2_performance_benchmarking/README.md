# rosbag2_performance_benchmarking

Benchmarks for rosbag2: they measure how many messages rosbag2 records under a load described in
YAML files, for every combination of storage plugin, cache size, compression and other settings.

- **Writer only** (`no_transport: True`): `writer_benchmark` writes the messages straight to the
  rosbag2 writer, without publishers or DDS.
- **End to end** (`no_transport: False`): `benchmark_publishers` publishes the messages and
  `ros2 bag record` records them.

A benchmark needs two files, a benchmark description and a producers (load) description:

```bash
ros2 launch rosbag2_performance_benchmarking benchmark_launch.py benchmark:=<benchmark.yaml> producers:=<producers.yaml>
```

The results go to `<bag_root_folder>/<benchmark name>/results.csv`.
`ros2 run rosbag2_performance_benchmarking report_gen.py -i <benchmark directory>` prints a summary.

Examples are in the `config` directory of this package.
They are sized for powerful machines; the documentation starts with a small load that runs in a
few seconds.

## Documentation

See the [package documentation](https://docs.ros.org/en/rolling/p/rosbag2_performance_benchmarking/)
for a first benchmark, the end-to-end benchmark, how to compare storage plugins, compression,
storage configurations and QoS, and the reference of every parameter and output file.

The [report on the rosbag2 performance improvements](https://github.com/ros2/rosbag2/blob/rolling/rosbag2_performance/rosbag2_performance_benchmarking/docs/rosbag2_performance_improvements.pdf)
(2021) explains how this package was used to tune rosbag2.

## Built-in benchmark tests

The package has a launch test that runs the shipped benchmarks and checks that at least 95% of the
messages are recorded.
It is not built by default:

```bash
colcon build --packages-select rosbag2_performance_benchmarking --cmake-args -DENABLE_ROSBAG2_BENCHMARK_TESTS=ON
colcon test --packages-select rosbag2_performance_benchmarking
```

The test writes to `/tmpfs/rosbag2_performance_test`, so it needs a RAM disk mounted at `/tmpfs`.
