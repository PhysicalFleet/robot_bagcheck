# Changelog

## 0.1.0 (2026-12-03)

- First release.
- Reads rosbag2 recordings (MCAP and sqlite3, single files, split directories and folders of recordings) with no ROS installation. Cut-off and partly written files are read up to the last complete message.
- Findings with fixes: files cut off by a killed recorder or power loss, a full disk, empty and unreadable files, missing split files, missing metadata.yaml, recorder stalls, system clock jumps, per-topic gaps and slow stretches, publishers that started late or died, empty topics, header stamps that are frozen, out of order, unset, in the future (clock skew), late or in simulation time, duplicates, TF frames with two parents, missing /tf_static, TF gaps, and raw image topics that dominate the size.
- Terminal report with a timeline per topic, a self-contained HTML report (`--html`), Markdown and JSON; `--fail-on problem|warning` for CI and data pipelines; `ros2 bagcheck` when installed into a ROS 2 environment.
- No runtime dependencies (zstd and lz4 compressed recordings need `zstandard` / `lz4`); Python 3.8+ on Linux, macOS and Windows.
