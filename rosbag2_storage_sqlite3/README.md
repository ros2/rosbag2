# rosbag2_storage_sqlite3

Storage implementation plugin for rosbag2 providing SQLite3 `.db3` files as the bag storage backend.

## Usage

MCAP is the default storage of `ros2 bag`, so choose this plugin with `-s sqlite3` when recording.
`ros2 bag info` and `ros2 bag play` accept the bag directory or a single `.db3` file, and detect the storage by themselves:

```bash
$ ros2 bag record -s sqlite3 -o my_bag --topics /topic1 /topic2

$ ros2 bag info my_bag

$ ros2 bag play my_bag
```

See the [documentation](https://docs.ros.org/en/rolling/p/rosbag2_storage_sqlite3/) for a user guide and tutorials.


## Storage Configuration File

The `--storage-config-file` option for this plugin takes files in the following format:

```
read:
  pragmas: <list of SQLite pragma settings for read-only>
write:
  pragmas: <list of SQLite pragma settings for write modes>
```

The section for what the command does has to be in the file: `ros2 bag record` uses `write`, and `ros2 bag play` and `ros2 bag convert` use `read`.
Use an empty list (`pragmas: []`) for a section you don't need.

By default, SQLite settings are significantly optimized for performance (`journal_mode = MEMORY`, `synchronous = OFF`).
This might have consequences of bag data being corrupted after an application or system-level crash.
This consideration only applies to current bagfile in case bag splitting is on (through `--max-bag-*` parameters).
If increased crash-caused corruption resistance is necessary, use `resilient` option for `--storage-preset-profile` setting (`journal_mode = WAL`, `synchronous = NORMAL`).
Pragmas from the configuration file win over the same pragmas from the preset.

Settings are fully exposed to the user and should be applied with understanding.
Please refer to [documentation of pragmas](https://www.sqlite.org/pragma.html).
Write the pragma name without the `schema.` prefix used in the SQLite documentation, and don't use the characters `'`, `;` and `"`.

An example configuration file could look like this:

```
read:
  pragmas: []
write:
  pragmas: ["journal_mode = MEMORY", "synchronous = OFF", "cache_size = 1000", "page_size = 4096"]
```
