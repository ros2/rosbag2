# Rosbag2
![License](https://img.shields.io/github/license/ros2/rosbag2)
[![GitHub Action Status](https://github.com/ros2/rosbag2/workflows/Test%20rosbag2/badge.svg)](https://github.com/ros2/rosbag2/actions)

Rosbag2 — the tool for recording and playback of communications in ROS 2 systems.

This is the ROS 2 successor of https://wiki.ros.org/rosbag.

A "rosbag" is simply a file full of timestamped messages. The first goal of the tool is efficient recording, to support complex systems in real time. Its second goal is efficent playback, to allow for viewing and using recorded data.

For historical context, see the original [design article](https://github.com/ros2/design/blob/ros2bags/articles/rosbags.md) that kicked off the project.

This README has a lot of information. You may want to jump directly to:
- [Installation](#installation)
- [Usage](#usage)
- [Tips and Tricks](#tips-and-tricks)

## Installation

### Debian packages

Rosbag2 packages are available via debian packages, and will already be included with any `-ros-base` installation (which is included within `-desktop`)

```
$ export ROS_DISTRO=rolling
$ sudo apt-get install ros-$ROS_DISTRO-rosbag2
```

### Other binaries

You can follow the instructions at http://docs.ros.org/en/humble/Installation/Alternatives/Ubuntu-Install-Binary.html (or for your chosen distro), and Rosbag2 will be included in that installation.

### Build from source

To build from source, follow the instructions in [DEVELOPING.md](DEVELOPING.md)

## Using rosbag2 <a id="usage"></a>

Rosbag2 is part of the ROS 2 command line interface as `ros2 bag`.
These verbs are available for `ros2 bag`:

* `ros2 bag burst`
* [`ros2 bag convert`](#convert)
* [`ros2 bag info`](#info)
* `ros2 bag list`
* [`ros2 bag play`](#play)
* [`ros2 bag record`](#record)
* `ros2 bag reindex`

For up-to-date information on the available options for each, use `ros2 bag <verb> --help`.

Moreover, `rosbag2::Player` and `rosbag2::Recorder` components can be instantiated in `rclcpp` component containers, which makes possible to use intra-process communication for greater efficiency.
See [composition](#composition) section for details.


### Recording data <a id="record"></a>

In order to record all topics currently available in the system:

```
$ ros2 bag record -a
```

The command above will record all available topics and discovers new topics as they appear while recording.
This auto-discovery of new topics can be disabled by given the command line argument `--no-discovery`.

To record a set of predefined topics, one can specify them on the command line explicitly.

```
$ ros2 bag record --topics <topic1> <topic2> … <topicN>
```

Press `Ctrl+C` to stop the recording.

The specified topics don't necessarily have to be present at the start time.
The discovery function will automatically recognize if one of the specified topics appears.
In the same fashion, this auto-discovery can be disabled with `--no-discovery`.\
The topics can also be specified via a static topic list with the `--static-topics-path` option.
Recorder will expect yaml file in the following format:

```yaml
static_topics_and_types_list:
 - [/topic_name1, topic_type1]
 - [/topic_name2, topic_type2]
 - [/topic_name3, topic_type3]
```

For topics from the static topics list, subscriptions will be created even if they are not
discoverable via the ROS graph and even if publishers do not yet exist on those topics.

If not further specified, `ros2 bag record` will create a new folder named to the current time stamp and stores all data within this folder.
A user defined name can be given with `-o, --output`.

#### Simulation time

In ROS 2, "simulation time" refers to publishing a clock value on the `/clock` topic, instead of using the system clock to tell time.
By passing `--use-sim-time` argument to `ros2 bag record`, we turn on this option for the recording node.
Messages written to the bag will use the latest received value of `/clock` for the timestamp of the recorded message.

Note: Until the first `/clock` message is received, the recorder will not write any messages.
Before that message is received, the time is 0, which leads to a significant time jump once simulation time begins, making the bag essentially unplayable if messages are written first with time 0 and then time N from `/clock`.

#### Splitting files during recording

Rosbag2 offers the capability to split bag files when they reach a maximum size or after a specified duration. By default Rosbag2 will record all data into a single bag file, but this can be changed using the CLI options.

_Splitting by size_: `ros2 bag record -a -b 100000` will split the bag files when they become greater than 100 kilobytes. Note: the batch size's units are in bytes and must be greater than `86016`. This option defaults to `0`, which means data is written to a single file.

_Splitting by time_: `ros2 bag record -a -d 9000` will split the bag files after a duration of `9000` seconds. This option defaults to `0`, which means data is written to a single file.

If both splitting by size and duration are enabled, the bag will split at whichever threshold is reached first.

#### Repeating transient-local messages on split and snapshot

When a bag file is split or a snapshot is taken, consumers of the new file may need certain
transient-local (latched) messages — such as `/map` or `/tf_static` — to be present, even if
they were not published again during the new file's timespan.

The `--repeat-transient-local` option tells the recorder to retain the last N messages for
specified topics and prepend them when a new bag file starts (on split) or when a snapshot is
written.

Format: `--repeat-transient-local <topic>[=<depth>] [...]`

The depth controls how many of the most recent messages are retained per topic. If omitted, the
default depth is `1`.

Examples:

```bash
# Repeat last message of /map and /tf_static on each bag split
$ ros2 bag record -a --repeat-transient-local /map /tf_static

# Repeat last 5 messages of /tf_static, last 1 of /map
$ ros2 bag record -a --repeat-transient-local /tf_static=5 /map
```

This option also works via node parameters as `record.repeat_transient_local`, accepting a list
of strings in the same `<topic>` or `<topic>=<depth>` format.

Alternatively, `--repeat-all-transient-local [<depth>]` can be used to automatically detect and
repeat all topics whose publishers offer `TRANSIENT_LOCAL` durability. The depth defaults to `1`
when omitted and specifies how many of the most recent messages per topic are retained.
Per-topic entries from `--repeat-transient-local` take precedence over this default depth.

```bash
# Auto-detect and repeat all transient-local topics (depth 1)
$ ros2 bag record -a --repeat-all-transient-local

# Auto-detect with depth 5
$ ros2 bag record -a --repeat-all-transient-local 5

# Auto-detect all, but override /map to keep last 10 messages
$ ros2 bag record -a --repeat-all-transient-local --repeat-transient-local /map=10
```

**Note**: If a topic has both a QoS profile override (via `--qos-profile-overrides-path`) and is
listed in `--repeat-transient-local`, the QoS override takes precedence. Ensure the override
includes `transient_local` durability to receive latched messages.

#### Recording topics that use `rosidl::Buffer` backends (for example CUDA)

Messages with `rosidl::Buffer` fields can keep their payload in accelerator memory (for example on a
GPU) and send only a small descriptor to subscribers that accept the backend. By default the
recorder accepts only `cpu`, so every publisher converts its buffers to CPU memory inside its
`publish()` call. That conversion is paid by the publisher on every message.

The `--acceptable-buffer-backends` option lets the recorder accept backend buffers instead. The
recorder then copies the data to CPU memory and serializes it on its own thread, and the publisher no
longer pays for the conversion. The bag content and format are the same as with `cpu`.

Format: `--acceptable-buffer-backends <backend>[,<backend>...]`, or `any` for every installed backend.
An unknown backend name fails at startup and lists the installed backends.

```bash
# Accept CUDA buffers on every topic whose message type has a rosidl::Buffer field
$ ros2 bag record -a --acceptable-buffer-backends cuda

# Accept CUDA buffers only on /camera/image; all other topics keep the generic subscription
$ ros2 bag record -a --acceptable-buffer-backends cuda --buffer-aware-topics /camera/image
```

Topics whose message type has no `rosidl::Buffer` field always use the generic subscription. Without
`--buffer-aware-topics`, every other topic uses the buffer-aware subscription, which costs more per
message than the generic one, so list only the topics that actually publish through a backend.
`--buffer-aware-topics` requires a backend other than `cpu`.

Both options also work via node parameters as `record.acceptable_buffer_backends` (string) and
`record.buffer_aware_topics` (list of strings).

Limitations:

* The recorder cannot detect which backend a publisher uses, so the topic list is manual.
* The conversion runs on the recorder's executor thread. Under heavy load (for example several 4K
  streams at 30 Hz) the recorder can fall behind.
* Backends may recycle a buffer shortly after publishing it. A message whose backend buffer is
  already gone when the recorder receives it is dropped, counted as lost in the recorder and
  reported with a throttled warning, instead of writing an empty payload into the bag. A message
  that cannot be serialized is handled the same way. This relies on backends sending an empty
  buffer in CPU format, as the CUDA and QC backends do, so that an empty non-CPU buffer can only
  mean a failed import.
* If the buffer-aware subscription for a topic cannot be created, for example because the RMW
  rejects the requested backends, the topic is recorded with a generic subscription instead.

#### Recording with compression

By default Rosbag2 does not record with compression enabled. However, compression can be specified using the following CLI options.

For example, `ros2 bag record -a --compression-mode file --compression-format zstd` will record all topics and compress each file using the [zstd](https://github.com/facebook/zstd) compressor.

Currently, the only `compression-format` available is `zstd`. Both the mode and format options default to `none`. To use a compression format, a compression mode must be specified, where the currently supported modes are compress by `file` or compress by `message`.

It is recommended to use this feature with the splitting options.

**Note**: Some storage plugins may have their own compression methods, which are separate from the Rosbag2 compression specified by the CLI options `--compression-mode` and `--compression-format`. Notably, the MCAP file format offered by the `rosbag2_storage_mcap` storage plugin supports compression in a way that produces files that are still indexable (whereas using the Rosbag2 compression will not). To utilize storage plugin specific compression or other options, see [Recording with a storage configuration](#record-storage-config).

#### Recording with a storage configuration <a id="record-storage-config"></a>

Storage configuration can be specified in a YAML file passed through the `--storage-config-file` option.
This can be used to optimize performance for specific use cases.

See storage plugin documentation for more detail:
* [mcap](rosbag2_storage_mcap/README.md#writer-configuration)
* [sqlite3](rosbag2_storage_sqlite3/README.md#storage-configuration-file)

#### Controlling recordings via services

The Rosbag2 recorder provides the following services for remote control, which can be called via
`ros2 service` commandline, or from your nodes:

* `~/is_paused [rosbag2_interfaces/srv/IsPaused]`
  * Returns whether recording is currently paused.
* `~/pause [rosbag2_interfaces/srv/Pause]`
  * Pauses recording. All messages that have already arrived will be written, but all messages that
    arrive after pausing will be discarded. Has no effect if already paused. Takes no arguments.
* `~/resume [rosbag2_interfaces/srv/Resume]`
  * Resume recording immediately or schedule resume based on a requested time and mode.
  * The `publish_time` and `receive_time` resume modes are supported only by the recorder.
  * Resume modes:
    - **Node time**: uses the recorder node clock; resumes immediately if `resume_time` is unset
      or in the past, or is scheduled in the future via the task runner.
    - **Publish time**: pending resume evaluated against the message source/publication timestamp.
    - **Receive time**: pending resume evaluated against the recorder receive timestamp.
  * Topic tracking:
    - `tracking_topic_name` optionally scopes publish/receive-time evaluation to a single topic.
      If empty, the evaluation considers all recorded topics.
  * Pending resume policy:
    - If a pending timestamp-based resume exists and a new resume request arrives, the newer
      request overrides the existing pending one.
    - A timestamp-based resume is performed when a message with a timestamp >= requested
      `resume_time` is processed on the tracked scope.
  * Request fields:
    - `resume_time`: target time; unset or past times cause immediate resume.
    - `resume_mode`: one of `node_time`, `publish_time`, `receive_time`.
    - `tracking_topic_name`: optional topic for timestamp-based evaluation.
  * Response fields:
    - `return_code`: `success`, `invalid_resume_mode`, `invalid_tracking_topic`, or
      `resume_failed`.
    - `error_string`: empty on success, otherwise describes the failure.
* `~/split_bagfile [rosbag2_interfaces/srv/SplitBagfile]`
  * Triggers a split to a new file, either immediately or scheduled based on mode and time.
  * Split modes:
    - **Node time**: split by the recorder node clock; executes immediately if `split_time` is
      unset or in the past, or is scheduled in the future via the task runner.
    - **Publish time**: pending split evaluated against the message's source/publication timestamp.
    - **Receive time**: pending split evaluated against the recorder's receive timestamp.
  * Topic tracking:
    - `tracking_topic_name` optionally scopes publish/receive-time evaluation to a single topic;
      If empty, the evaluation considers all recorded topics.
  * Pending split policy:
    - If a pending timestamp-based split exists and a new split request arrives, the newer request
      overrides the existing pending one.
    - A timestamp-based split is performed when a message with a timestamp >= requested
      `split_time` is processed on the tracked scope.
  * Asynchronous execution:
    - For publish/receive-time modes, splits are executed asynchronously by the task runner and
      scheduled to be executed immediately after the next qualifying message arrives; therefore
      the split may not happen exactly at the requested timestamp. This is made to avoid blocking
      the recorder from processing incoming messages and potentially lost messages due to the long
      bag split operation.
    - Future node-time splits are scheduled and may also be executed slightly after the requested
      time due to task scheduling.
  * Request fields:
    - `split_time`: target time; unset or past times cause immediate split.
    - `split_mode`: one of `node_time`, `publish_time`, `receive_time`.
    - `tracking_topic_name`: optional topic for timestamp-based evaluation.
* `~/snapshot [rosbag2_interfaces/srv/Snapshot]`
  * enabled if `--snapshot-mode` is specified. Takes no arguments, triggers a snapshot.
* `~/record [rosbag2_interfaces/srv/Record]`
  * Start recording. Optionally takes a `uri` argument to specify the output location. If the recorder is already recording, the request will be rejected.
* `~/stop [rosbag2_interfaces/srv/Stop]`
  * Stop the recorder. This will finalize the current bag file and write metadata. Recording can be restarted with the `~/record` service.
* `~/is_discovery_running [rosbag2_interfaces/srv/IsDiscoveryRunning]`
  * Returns whether topic discovery is currently running.
* `~/start_discovery [rosbag2_interfaces/srv/StartDiscovery]`
  * Start topic discovery to automatically find and subscribe to new topics. Has no effect if discovery is already running or if the recorder is not in recording state.
* `~/stop_discovery [rosbag2_interfaces/srv/StopDiscovery]`
  * Stop topic discovery. Existing subscriptions will be maintained, but new topics will not be discovered automatically.
* `~/get_subscribed_topics [rosbag2_interfaces/srv/GetSubscribedTopics]`
  * Returns the list of fully qualified names of topics currently subscribed by the recorder.

These services enable full remote control of the recording process, allowing you to start and stop recording sessions, manage topic discovery, and control the recording state without restarting the recorder node.

#### Snapshot mode

The Recorder provides a "snapshot mode", enabled via `--snapshot-mode` or
`StorageOptions.snapshot_mode`. It does not write messages to disk as they arrive, but keeps an
in-memory circular buffer bounded by `--max-cache-size` (bytes) and optionally
`--max-cache-duration` (seconds). The entire buffer can be dumped to disk on request, saving data
only in specified circumstances (e.g., a detected error condition or point of interest). This
captures the "last N bytes" or "last T seconds" of incoming data, allowing you to trigger a
snapshot after the event.

The snapshot is taken by calling the `~/snapshot` service on the recorder, described previously.\
Triggering a snapshot via CLI:

```bash
$ ros2 service call /rosbag2_recorder/snapshot rosbag2_interfaces/srv/Snapshot
```

#### Time-based snapshot and time-limited buffering with --max-cache-duration

Rosbag2 supports generic time-limited buffering for both regular recording and snapshot mode:

- `--max-cache-duration <seconds>`: Maximum cache duration window, in seconds.
  - Default: `0` — buffer is limited only by `--max-cache-size`.
  - If `> 0`: buffer is limited by both time and size:
    - Time bound: retains only the most recent messages within the duration window.
    - Size bound: respects `--max-cache-size` (bytes).

Configuring bounds options:
- Time-only buffer: set `--max-cache-size` to `0` and `--max-cache-duration` to a positive value.
- Size-only buffer: set `--max-cache-duration` to `0` and `--max-cache-size` to a positive value.
- Time-and-size bounded buffer: set both `--max-cache-size` and `--max-cache-duration` to a 
  positive values.
- In snapshot mode, at least one bound must be enabled.

Double-buffering notes:
- The cache uses double buffering. In pessimistic cases, memory usage can reach up to
`2 × --max-cache-size`.
- When time bounding is active:
  - Snapshot mode: the recorded timespan corresponds to the current buffer window at snapshot 
    trigger time. i.e., up to `--max-cache-duration` seconds.
  - Non-snapshot (regular) mode: due to producer/consumer buffer swap and write cadence, the
    effective observed timespan can be up to approximately `2 × --max-cache-duration` seconds.

Examples:
- Regular recording, time-only buffer (keep last 30 seconds in cache, regardless of size):
  ```
  $ ros2 bag record -a --max-cache-size 0 --max-cache-duration 30
  ```
- Snapshot mode, size-only buffer (keep last ~100 MB of recent messages):
  ```
  $ ros2 bag record -a --snapshot-mode --max-cache-size 100000000 --max-cache-duration 0
  ```
- Snapshot mode, time-and-size bounded (keep last 10 seconds, max 50 MB):
  ```
  $ ros2 bag record -a --snapshot-mode --max-cache-size 50000000 --max-cache-duration 10
  ```
- Snapshot mode, time-only buffer (keep last 7 seconds regardless of size):
  ```
  $ ros2 bag record -a --snapshot-mode --max-cache-size 0 --max-cache-duration 7
  ```

Operational behavior:
- In snapshot mode, the file's start/end timestamps reflect the buffered messages at cache 
  buffer swap time.

#### Statistics about lost messages

Rosbag2 provides the ability to monitor statistics about lost messages in the recorder and on the
transport layer during recording. The `--stats_max_publishing_rate` option allows to specify
the maximum rate in times per second (Hz) at which statistics about lost messages are published
on the predefined `events/rosbag2_messages_lost` topic. The message type is named as
`rosbag2_interfaces::msg::MessagesLostEvent` and defined in the `rosbag2_interfaces` package.
Note that the statistics are incremental, and message lost event doesn't include topics with zero
number of lost messages. i.e., the published statistics will only include topics that have lost
messages and inner counters reset to zero after each event has been published.

For example:

```
$ ros2 bag record -a --stats_max_publishing_rate 0.5
```

In this example, statistics about lost messages will be published at a maximum rate of 0.5 Hz,
i.e., once per 2 seconds. Setting the value to `0` disables the publishing of statistics. The value
must be greater than or equal to `0` and less than or equal to `1000`. The default maximum
publishing rate is 1 Hz. i.e., statistics will be published once per second.

This feature helps in real-time monitoring of message loss during recording.

### Replaying data <a id="play"></a>

When you have a recorded bag, you can use Rosbag2 to play it back:

```
$ ros2 bag play <bag>
```

The bag argument can be a directory containing `metadata.yaml` and one or more storage files, or
to a single storage file such as `.mcap` or `.db3`.
The Player will automatically detect which storage implementation to use for playing.
A progress bar to track the playback progress will be displayed in the terminal by default.

To play back multiple bags:

```
$ ros2 bag play -i <bag1> -i <bag2> -i <bag3>
```

Messages from all provided bags will be played in order, based on their original recording
reception timestamps.

Options:

* `--topics`:
  Space-delimited list of topics to play.
* `--services`:
  Space-delimited list of services to play.
* `--actions`:
  Space-delimited list of actions to play.
* `-e,--regex`:
  Play only topics and services matches with regular expression.
* `-x,--exclude-regex`:
  Regular expressions to exclude topics and services from replay.
* `--exclude-topics`:
  Space-delimited list of topics not to play.
* `--exclude-services`:
  Space-delimited list of services not to play.
* `--exclude-actions`:
  Space-delimited list of actions not to play.
* `--message-order {received,sent}`:
  The reference to use for bag message chronological ordering.
  Choices: reception timestamp (`received`), publication timestamp (`sent`).
  Default: reception timestamp.
* `--progress-bar-update-rate [Hz]`:
  Print a progress bar for the playback with a specified maximum update rate in times per second
  (Hz). Negative values mark an update for every published message, while a zero value disables
  the progress bar. Default is 3 Hz.
* `--progress-bar-separation-lines`:
  The number of lines to separate the progress bar from the rest of the playback player output.
  It prevents mixing external log messages with the progress bar string. Default to 2.

For more options, run with `--help`.

#### Publishing simulation time

When fixed-frequency `/clock` publication is enabled with `--clock` or the `play.clock_publish_frequency` node parameter, `/clock` is published only while a playback session is active. If the Player node remains alive after playback finishes or is stopped, clock publication stops. Starting another playback session restarts it. Pausing playback does not end the session; fixed-frequency updates continue with the paused time.

#### Playing against an external clock

By default the player decides when to publish a message from the system clock.
To play a bag against the time published on `/clock` instead, for example the time of a running simulation, use `--use-sim-time` (or the `play.use_sim_time` node parameter):

```bash
ros2 bag play my_bag --use-sim-time
```

A message is published once `/clock` reaches its timestamp in the bag.
The timestamps in the bag are used as they are, so the bag has to be recorded against the same time as the one on `/clock`, for example by recording in the simulation with `--use-sim-time`.
Until the first `/clock` message arrives, or whenever `/clock` stops, the player waits, and logs a warning once `/clock` has not moved for two seconds.
If `/clock` is already inside the bag when playback starts, for example when joining a simulation that has been running for a while, playback continues from the time of `/clock` and the earlier part of the bag is skipped.
This is decided once, when playback starts. If the first `/clock` message arrives later, the messages that are already due at that point are published immediately.
If `/clock` jumps backwards, for example when the simulation is reset, the player logs a warning and plays the bag again from the new time, or from the beginning if the new time is before the start.
A jump backwards after the last message has been published does not restart playback.
The `/clock` topic stored in the bag is not played.

This mode is independent of the `use_sim_time` parameter of the player node.

Because time belongs to `/clock`, some options do not apply:

* `--rate`, `--start-paused`, `--loop`, `--message-order sent`, `--clock`, `--clock-topics` and `--clock-topics-all` are rejected.
* Pause, resume, play next, seek and the rate controls are ignored.
* `--start-offset`, `--playback-duration` and `--playback-until-*` work as usual, in bag time.
  `--delay` is still a wait on the system clock.

#### Playback action messages as action client

If you want Rosbag2 to replay recorded action messages in the role of an action client, you need to specify the --send-actions-as-client parameter.
```
$ ros2 bag play --send-actions-as-client <bag>
```
Rosbag2 will send recorded goal request, cancel request and result request to action server.  
For more information, please refer to https://github.com/ros2/rosbag2/blob/rolling/docs/design/rosbag2_record_replay_action.md.

#### Controlling playback via services

The Rosbag2 player provides the following services for remote control, which can be called via `ros2 service` commandline or from your nodes,

* `~/burst [rosbag2_interfaces/srv/Burst]`
  * Can only be used while player is paused, publishes `num_messages` in order as fast as possible, moving forward the play head.
* `~/get_rate [rosbag2_interfaces/srv/GetRate]`
  * Return the current playback rate.
* `~/is_paused [rosbag2_interfaces/srv/IsPaused]`
  * Return whether playback is paused.
* `~/pause [rosbag2_interfaces/srv/Pause]`
  * Pause playback. Has no effect if already paused.
* `~/play [rosbag2_interfaces/srv/Play]`
  * Play from a starting offset timestamp, either until the end, an ending timestamp or for a set duration. Only works when stopped (not paused).
* `~/play_next [rosbag2_interfaces/srv/PlayNext]`
  * Play a single next message from the bag. Only works while paused.
* `~/resume [rosbag2_interfaces/srv/Resume]`
  * Resume playback if paused.
  * The newer `publish_time` and `receive_time` resume modes are recorder-only.
  * Player only supports `resume_mode = node_time`.
  * `resume_time` is not supported by player and must be zero for player resume requests.
  * `tracking_topic_name` is not supported by player and must be empty.
  * If `resume_mode` is `publish_time` or `receive_time`, player rejects the request with
    `return_code = invalid_resume_mode` and a descriptive `error_string`.
  * If `resume_mode` has any other invalid value, player also returns
    `return_code = invalid_resume_mode`.
  * If `tracking_topic_name` is set, player rejects the request with
    `return_code = invalid_tracking_topic` and a descriptive `error_string`.
  * Response fields:
    - `return_code`: `success`, `invalid_resume_mode`, or `invalid_tracking_topic`.
    - `error_string`: empty on success, otherwise describes the failure.
* `~/seek [rosbag2_interfaces/srv/Seek]`
  * Change the play head to the specified timestamp. Can be forward or backward in time, the next played message is the next immediately after the seeked timestamp.
* `~/set_rate [rosbag2_interfaces/srv/SetRate]`
  * Sets the rate of playback, for example 2.0 will play messages twice as fast.
* `~/stop [rosbag2_interfaces/srv/Stop]`
  * Stop the player, putting the play head in "undefined position" outside the bag. Must call `play` before other operations can be done.
* `~/toggle_paused [rosbag2_interfaces/srv/TogglePaused]`
  * Pause if playing, resume if paused.


### Analyzing data <a id="info"></a>

The recorded data can be analyzed by displaying some meta information about it:

```
$ ros2 bag info <bag_file>
```

You should see something along these lines:

```
Files:             demo_strings.db3
Bag size:          44.5 KiB
Storage id:        sqlite3
Duration:          8.501s
Start:             Nov 28 2018 18:02:18.600 (1543456938.600)
End                Nov 28 2018 18:02:27.102 (1543456947.102)
Messages:          27
Topic information: Topic: /chatter | Type: std_msgs/String | Count: 9 | Serialization Format: cdr
                   Topic: /my_chatter | Type: std_msgs/String | Count: 18 | Serialization Format: cdr
```

### Converting bags (merge, split, etc.) <a id="convert"></a>

Rosbag2 provides a tool `ros2 bag convert` (or, `rosbag2_transport::bag_rewrite` in the C++ API).
This allows the user to take one or more input bags, and write them out to one or more output
bags with new settings.
This flexible feature enables the following features:
* Merge (multiple input bags, one output bag)
* Split top-level bags (one input bag, multiple output bags)
* Split internal files (by time or size - one input bag with fewer internal files, one output bag
  with more, smaller, internal files)
* Compress/Decompress (output bag(s) with different compression settings than the input(s))
* Serialization format conversion
* ... and more!

Here is an example command:

```bash
ros2 bag convert --input /path/to/bag1 --input /path/to/bag2 storage_id \
  --output-options output_options.yaml
```

The `--input` argument may be specified any number of times, and takes 1 or 2 values.
The first value is the URI of the input bag.
If a second value is supplied, it specifies the storage implementation of the bag.
If no storage implementation is specified, Rosbag2 will try to determine it automatically from
the bag.

Alternatively, you can provide input bags via a YAML configuration file using `--input-options`:

```bash
ros2 bag convert --input-options input_options.yaml --output-options output_options.yaml
```

The input options file must contain a top-level key `input_bags`, which is a list of
StorageOptions objects. Each entry must specify at least `uri`, and the file or directory must
exist.

Example `input_options.yaml`:

```yaml
input_bags:
- uri: /path/to/bag_a
  storage_id: sqlite3
- uri: /path/to/bag_b
  storage_id: mcap
```

**Note:** Either `--input` or `--input-options` must be provided, but not both.

The `--output-options` argument must point to the URI of a YAML file specifying the full recording
configuration for each bag to output (`StorageOptions` + `RecordOptions`).
This file must contain a top-level key `output_bags`, which contains a list of these objects.

The only required value in the output bags is `uri` and `storage_id`. All other values are
optional (however, if no topic selection is specified, this output bag will be empty!).

For a single output bag, `--output-uri PATH` overrides the output `uri`, so the same YAML file
can be reused when converting multiple bags:

```bash
ros2 bag convert -i input_a -o output_options.yaml --output-uri input_a_filtered
ros2 bag convert -i input_b -o output_options.yaml --output-uri input_b_filtered
```

The output entry may omit `uri` when this option is used. `PATH` is the output bag directory;
the writer generates the storage filenames inside it. The override requires exactly one entry
in `output_bags`. Without it, all output destinations come from the YAML file as before.

This example notes all fields that can have an effect, with a comment on the required ones.

```yaml
output_bags:
- uri: /output/bag1  # required
  storage_id: ""  # will use the default storage plugin, if unspecified
  max_bagfile_size: 0
  max_bagfile_duration: 0
  storage_preset_profile: ""
  storage_config_uri: ""  
  all_topics: false
  topics: []
  topic_types: []
  all_services: false
  services: []
  all_actions: false
  actions: []
  input_serialization_format: ""   # defaults to using the format of the input topic
  output_serialization_format: ""  # defaults to using the format of the input topic
  regex: ""
  exclude_regex: ""
  exclude_topics: []
  exclude_topic_types: []
  exclude_services: []
  exclude_actions: []
  compression_mode: ""
  compression_format: ""
  compression_queue_size: 1
  compression_threads: 0
  include_hidden_topics: false
  include_unpublished_topics: false
```

Example merge:

```
$ ros2 bag convert -i bag1 -i bag2 -o out.yaml

# out.yaml
output_bags:
- uri: merged_bag
  all_topics: true
  all_services: true
```

Example split:

```
$ ros2 bag convert -i bag1 -o out.yaml

# out.yaml
output_bags:
- uri: split1
  topics: [/topic1, /topic2]
- uri: split2
  topics: [/topic3]
```

Example compress:

```
$ ros2 bag convert -i bag1 -o out.yaml

# out.yaml
output_bags:
- uri: compressed
  all_topics: true
  all_services: true
  compression_mode: file
  compression_format: zstd
```

Example cutting a time fragment from a bag:

```
$ ros2 bag convert --input-options input.yaml --output-options output.yaml

# input.yaml - extract only messages between specific timestamps
input_bags:
- uri: /path/to/input_bag
  storage_id: mcap
  start_time_ns: 1744227144744197147
  end_time_ns: 1744227145734665546

# output.yaml
output_bags:
- uri: /path/to/fragment_bag
  storage_id: mcap
  all_topics: true
  all_services: true
```

Note: The `start_time_ns` and `end_time_ns` filter messages based on their timestamps (nanoseconds
since epoch). Only messages with timestamp `t` where `start_time_ns <= t <= end_time_ns` will be
included. Note that these timestamps refer to the message's receive timestamps, and it will be more
efficient to use the `start_time_ns` and `end_time_ns` options on the input bag rather than on the
output bag.

### Overriding QoS Profiles

When starting a recording or playback, you can pass a YAML file that contains QoS profile settings for a specific topic.
The YAML schema for the profile overrides is a dictionary of topic names with key/value pairs for each QoS policy.
Below is an example profile set to the default ROS 2 QoS settings.

```yaml
/topic_name:
  history: keep_last
  depth: 10
  reliability: reliable
  durability: volatile
  deadline:
    # unspecified/infinity
    sec: 0
    nsec: 0
  lifespan:
    # unspecified/infinity
    sec: 0
    nsec: 0
  liveliness: system_default
  liveliness_lease_duration:
    # unspecified/infinity
    sec: 0
    nsec: 0
  avoid_ros_namespace_conventions: false
```

You can then use the override by specifying the `--qos-profile-overrides-path` argument in the CLI:

```sh
# Record
ros2 bag record --qos-profile-overrides-path override.yaml -a -o my_bag
# Playback
ros2 bag play --qos-profile-overrides-path override.yaml my_bag
```

See [the official QoS override tutorial][qos-override-tutorial] and ["About QoS Settings"][about-qos-settings] for more detail.

### Using in launch

We can invoke the command line tool from a ROS launch script as an *executable* (not a *node* action).
For example, to launch the command to record all topics you can use the following launch script:

```xml
<launch>
  <executable cmd="ros2 bag record -a" output="screen" />
</launch>
```

Here's the equivalent Python launch script:

```python
import launch


def generate_launch_description():
    return launch.LaunchDescription([
        launch.actions.ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-a'],
            output='screen'
        )
    ])
```

Use the `ros2 launch` command line tool to launch either of the above launch scripts.
For example, if we named the above XML launch script, `record_all.launch.xml`:

```sh
$ ros2 launch record_all.launch.xml
```

You can also invoke the `play` and `record` functionalities provided by the `rosbag2` package as nodes, using its `player` and `recorder` executables.
The advantage to use this invocation strategy is that the Python layer handling the `ros2 bag` CLI is completely skipped.

```python
import launch

def generate_launch_description():
    return launch.LaunchDescription([
        launch.actions.Node(
            package='rosbag2',
            executable='player',
            name='player',
            output="screen",
            parameters=["/path/to/params.yaml"],
        )
    ])
```

### Using recorder and player as composable nodes <a id="composition"></a>

Play and record are fundamental tasks of Rosbag2. However, playing or recording data at high rates may have limitations (e.g. spurious packet drops) due to one of the following:
- low network bandwidth
- high CPU load
- slow mass memory
- ROS 2 middleware serialization/deserialization delays & overhead

ROS 2 C++ nodes can benefit from intra-process communication to partially or completely bypass network transport of messages between two nodes.

Multiple _components_ can be _composed_, either [statically](https://docs.ros.org/en/rolling/Tutorials/Intermediate/Composition.html#compile-time-composition-with-hardcoded-nodes) or [dynamically](https://docs.ros.org/en/rolling/Tutorials/Intermediate/Composition.html#run-time-composition-using-ros-services-with-a-publisher-and-subscriber): all the composed component will share the same address space because they will be loaded in a single process.

A prerequirement is for each C++ node to be [_composable_](https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Composition.html?highlight=composition) and to follow the [guidelines](https://docs.ros.org/en/rolling/Tutorials/Demos/Intra-Process-Communication.html?highlight=intra) for efficient publishing & subscription.

With the above requirements met, the user can:
- compose multiple nodes together
- explicitly enable intra-process communication

Whenever a publisher and a subscriber on the same topic belong to the same _composed_ process, and intra-process is enabled for both, `rclcpp` completely bypasses RMW layer and below transport layer (i.e. DDS). Instead, messages are shared via process memory and *potentially* never copied. Some exception hold, so please have a look to the [IPC guidelines](https://docs.ros.org/en/rolling/Tutorials/Demos/Intra-Process-Communication.html?highlight=intra).

Here is an example of Python launchfile composition. Notice that composable container components do not expect YAML files to be directly passed to them: parameters have to be "dumped" out from the YAML file (if you have one). A suggestion of possible implementation is offered as a starting point.

```python
import launch
import launch_ros
import yaml

'''
Used to load parameters for composable nodes from a standard param file
'''
def dump_params(param_file_path, node_name):
    with open(param_file_path, 'r') as file:
        return [yaml.safe_load(file)[node_name]['ros__parameters']]

def generate_launch_description():
    return launch.LaunchDescription([
        launch.actions.ComposableNodeContainer(
            name='composable_container',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                launch_ros.descriptions.ComposableNode(
                    package='rosbag2',
                    plugin='rosbag2::Player',
                    name='player',
                    parameters=dump_params("/path/to/params.yaml", "player"),
                    extra_arguments=[{'use_intra_process_comms': True}]
                ),
                # your other components here
            ]
        )
    ])
```

Here's an example YAML configuration for both composable player and recorder:
```yaml
recorder:
  ros__parameters:
    use_sim_time: false
    record:
      all: true
      is_discovery_disabled: false
      topic_polling_interval:
        sec: 0
        nsec: 10000000
      include_hidden_topics: true
      ignore_leaf_topics: false
      start_paused: false

    storage:
      uri: "/path/to/destination/folder"
      storage_id: "sqlite3"
      max_cache_size: 20000000
```
and
```yaml
player:
  ros__parameters:
    play:
      read_ahead_queue_size: 1000
      node_prefix: ""
      rate: 1.0
      loop: false
      # Negative timestamps will make the playback to not stop.
      playback_duration:
        sec: -1
        nsec: 00000000
      start_paused: false

    storage:
      uri: "path/to/rosbag/file"
      storage_id: "mcap"
      storage_config_uri: ""
```

A component can also be loaded in an already running container from the command line:

```
$ ros2 component load /ComponentManager rosbag2 rosbag2::Player -p storage.uri:=/path/to/rosbag/file -p play.loop:=true
```

The `rosbag2_transport::Player` and `rosbag2_transport::Recorder` components, and the `player` and `recorder` executables of the `rosbag2_transport` package, are deprecated: use the ones from the `rosbag2` package instead.

For a full list of available parameters, you can refer to [`player`](rosbag2_transport/test/resources/player_node_params.yaml) and [`recorder`](rosbag2_transport/test/resources/recorder_node_params.yaml) configurations from the `test` folder of `rosbag2_transport`.

The recorder constructors taking only node options, or a node name and node options, start recording automatically.
C++ applications that need to finish initialization before recording can use the three-argument constructor:

```cpp
auto recorder = std::make_shared<rosbag2_transport::Recorder>(
  "my_recorder", node_options, false);
// Finish application setup, then choose the output URI and start recording.
recorder->record("/path/to/destination/folder");
```

Storage and recording options are still initialized from node parameters.
Recording can also be started later through the recorder's `~/record` service.

## Plugin implementation

### Storage format plugin architecture

Looking at the output of the `ros2 bag info` command, we can see a field `Storage id:`.
Rosbag2 was designed to support multiple storage formats to adapt to individual use cases.
This repository provides two storage plugins, `mcap` and `sqlite3`.
The default is `mcap`, which is provided to code by [`rosbag2_storage::get_default_storage_id()`](rosbag2_storage/include/rosbag2_storage/default_storage_id.hpp) and defined in [`default_storage_id.cpp`](rosbag2_storage/src/rosbag2_storage/default_storage_id.cpp#L21)

If not specified otherwise, Rosbag2 will write data using the default plugin.

In order to use a specified (non-default) storage format plugin, Rosbag2 has a command line argument `--storage`:

```
$ ros2 bag record --storage <storage_id>
```

Bag reading commands can detect the storage plugin automatically, but if for any reason you want to force a specific plugin to read a bag, you can use the `--storage` option on any `ros2 bag` verb.

To write your own Rosbag2 storage implementation, refer to [Storage Plugin Development](docs/storage_plugin_development.md)


### Serialization format plugin architecture

Looking further at the output of `ros2 bag info`, we can see another field attached to each topic called `Serialization Format`.
By design, ROS 2 is middleware agnostic and thus can leverage multiple communication frameworks.
The default middleware for ROS 2 is DDS which has `cdr` as its default binary serialization format.
However, other middleware implementation might have different formats.
If not specified, `ros2 bag record -a` will record all data in the middleware specific format.
This however also means that such a bag file can't easily be replayed with another middleware format.

Rosbag2 implements a serialization format plugin architecture which allows the user the specify a certain serialization format.
When specified, Rosbag2 looks for a suitable converter to transform the native middleware protocol to the target format.
This also allows to record data in a native format to optimize for speed, but to convert or transform the recorded data into a middleware agnostic serialization format.

By default, Rosbag2 can convert from and to CDR as it's the default serialization format for ROS 2.

[qos-override-tutorial]: https://docs.ros.org/en/rolling/Guides/Overriding-QoS-Policies-For-Recording-And-Playback.html
[about-qos-settings]: https://docs.ros.org/en/rolling/Concepts/About-Quality-of-Service-Settings.html

## Tips and Tricks

### Record bags to a custom base directory

If you want to send bagfiles to a different directory than the current working directory, like so

```plaintext
/my/bag/base_dir
├── rosbag2_2025_02_21-15_35_35
|   ├── metadata.yaml
│   └── rosbag2_2025_02_21-15_35_35_0.mcap
└── rosbag2_2025_02_21-15_37_17
    ├── metadata.yaml
    └── rosbag2_2025_02_21-15_37_17_0.mcap
```

This can be accomplished without features in Rosbag2 itself.

In shell:

```bash
pushd /my/bag/base_dir && ros2 bag record ...
```

In launch:

```python
import launch.actions

launch.actions.ExecuteProcess(
  cmd=['ros2', 'bag', 'record', ...],
  cwd='my_base_dir',
),
```

You can fully customize the output bag name, without any Rosbag2 special features.

For example, you want a timestamp on the bag directory name, but want a custom prefix instead of `rosbag2_`.

```bash
$ ros2 bag record -a -o mybag_"$(date +"%Y_%m_%d-%H_%M_%S")"
```
... creates e.g. mybag_2025_02_21-15_35_35
