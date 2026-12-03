# Robot Bagcheck

> You come back from a test day with a few gigabytes of bags, and a week later find out the lidar dropped out for four seconds in the middle, the camera's clock was off, the last file was cut off when someone pulled the power, and `/tf_static` was never recorded. `ros2 bag info` said everything was fine. So I wrote the check I wanted to run before trusting a recording: one command, no ROS needed, and it tells you what is wrong and when.

**Check ROS 2 recordings (rosbag2 MCAP or sqlite3) for cut-off files, gaps, clock and stamp problems, and TF errors. No ROS installation needed.**

```text
$ robot-bagcheck field_test_0412/
field_test_0412  ·  7.9 min  ·  650.8 MB  ·  mcap  ·  3 files  ·  210,171 messages
▲ Usable, with warnings  ·  health 70/100

TOPIC                               TYPE                              MSGS     RATE      SIZE  |                timeline                |
/camera/color/image_raw/compressed  sensor_msgs/msg/CompressedImage 14,300    30 Hz  573.4 MB  |████████████████████████████████████████| ▲
/imu/data                           sensor_msgs/msg/Imu             95,334   200 Hz   29.8 MB  |████████████████████████████████████████|
/joint_states                       sensor_msgs/msg/JointState      47,667   100 Hz    9.5 MB  |████████████████████████████████████████|
/odom                               nav_msgs/msg/Odometry           23,834    50 Hz   16.1 MB  |████████████████████████████████████████|
/scan                               sensor_msgs/msg/LaserScan        4,725    10 Hz   13.2 MB  |████████████████▁███████████████████████| ▲
/tf                                 tf2_msgs/msg/TFMessage          23,834    50 Hz    2.3 MB  |████████████████████████████████████████|
/tf_static                          tf2_msgs/msg/TFMessage               0        -       0 B  |                                        | ▲

FINDINGS
▲ field_test_0412_2.mcap is cut off (still recording, or the recorder was killed)
    The file has no end marker: the recorder was stopped abruptly, the machine lost power, or it is
    still being written. 57,319 complete messages were read; anything after 7:57 was not saved.
    fix: Stop recordings with Ctrl-C (SIGINT) and let the recorder exit. To repair the file for other
    tools: `mcap recover in.mcap -o out.mcap` (MCAP) or `ros2 bag reindex <bag dir>`.
▲ /scan has 1 gap (longest 4.3 s at 3:17)
    It normally arrives every 100 ms (10 Hz); about 42 messages are missing.
▲ /camera/color/image_raw/compressed is stamped in the future (up to 1.4 s ahead)
    Messages were recorded before the time in their header: the clock of the machine that
    publishes them is ahead of the recording machine.
    fix: Sync clocks with chrony or NTP on every machine (chronyc tracking shows the offset).
▲ No static transforms were recorded
    /tf is in the recording but /tf_static is empty. Sensor frames from URDF and
    static_transform_publisher will be missing on playback.
```

## Try it in 30 seconds

No ROS needed, no dependencies, no configuration. Python 3.8+ on Linux, macOS or Windows:

```bash
git clone https://github.com/PhysicalFleet/robot_bagcheck.git
cd robot_bagcheck
python3 -m robot_bagcheck ~/bags/my_recording
```

Or run it without cloning:

```bash
uvx --from git+https://github.com/PhysicalFleet/robot_bagcheck robot-bagcheck ~/bags/my_recording
```

Point it at a bag directory, a single `.mcap` or `.db3` file, or a folder full of recordings. It works on the robot, on your laptop, or on a machine that has never seen ROS. Recordings compressed with zstd or lz4 need one extra package (`pip install zstandard` or `lz4`); it tells you when.

## What it finds

| Problem | What you see |
|---|---|
| **Recorder killed or power lost** | `run_7.mcap is cut off`: every complete message is still read, and you learn where the data stops |
| **Disk full** | `Recording stopped at 66:09:13: run_396.mcap is cut off and the 2 file(s) after it are empty` |
| **Incomplete copies** | Split files missing from the directory or from `metadata.yaml`, fewer messages on disk than the metadata says, empty files, no `metadata.yaml` |
| **Recorder stalls** | Stretches where no topic at all was written (slow SD card, CPU or memory pressure, suspend) |
| **Sensor dropouts** | `/scan has 1 gap (longest 4.3 s at 3:17)`, topics that ran at half rate, publishers that started late or died early, topics that never received a message |
| **Clock problems** | Messages stamped in the future (another machine's clock is ahead), large stamp delays, the system clock jumping back mid-recording (boards without an RTC syncing NTP), simulation time |
| **Bad stamps** | Header stamps that are frozen, go backwards, or are unset (0), and duplicated messages |
| **TF** | A frame with two parents, no `/tf_static`, gaps in a dynamic transform, a tree split in two |
| **Size** | Raw image or point cloud topics that make up most of the recording |

Each finding says what it means and what to do about it. Topics with a finding are marked in the table, and the timeline shows where a topic was quiet.

## HTML report

```bash
robot-bagcheck my_recording --html
```

Writes `my_recording.html`: one self-contained file with the findings, a timeline per topic with gaps highlighted, the TF tree and the files. Attach it to an issue or send it to whoever recorded the data. Nothing is loaded from the internet.

## Options

```bash
robot-bagcheck ~/bags                  # every recording in a folder, with a summary
robot-bagcheck my_bag -t '^/camera'    # only some topics (regex)
robot-bagcheck my_bag -v               # also show TF frames and minor notes
robot-bagcheck my_bag --markdown       # paste into an issue or chat
robot-bagcheck my_bag --json           # for scripts and data pipelines
robot-bagcheck my_bag --fail-on problem   # exit 1 on a problem (or: --fail-on warning)
```

`--fail-on` makes it a gate for data pipelines: check every recording before it goes into training data or a regression test. Installed with `pip` into a ROS 2 Python environment, it is also available as `ros2 bagcheck`.

## How it works

- **Its own readers.** A small streaming MCAP reader and Python's built-in sqlite3. It reads files front to back and never needs the index at the end of an MCAP file, so cut-off files are read up to their last complete message. Nothing is ever written to the recording.
- **One pass, little memory.** Each message's payload is looked at once and dropped; only its timestamp is kept. Multi-gigabyte recordings are fine (about 250,000 messages per second on a laptop).
- **No message definitions needed.** The `std_msgs/Header` at the start of most sensor messages, and the frame names in `/tf`, are read directly from the serialized bytes. Everything else uses only the time each message was recorded.
- **Rules, not guesses.** A topic counts as periodic when 80% of its intervals agree; a gap is five times its normal interval. Whole-recording silences are reported once, not once per topic.

## Contributing

Issues and pull requests are welcome, especially recordings that it gets wrong (a few seconds is enough). Run the tests with `python3 -m pytest`. The checker has no runtime dependencies; please keep it that way.

## License and maintainers

Apache-2.0. Developed and maintained by [PhysicalFleet](https://physicalfleet.io/).

PhysicalFleet builds infrastructure to deploy, monitor and update fleets of robots in production. Robot Bagcheck is our free, standalone tool for development: no account, nothing leaves your machine.

When you need more than one robot on your desk, [PhysicalFleet](https://physicalfleet.io/) is the complete platform for intelligent robots from development to production: teleoperation, fleet management, ROS and model monitoring, OTA updates and remote debugging. It has a free plan for prototyping on up to 3 devices.
