#!/usr/bin/env bash
# Record real bags with rosbag2 and check them. Run with ROS 2 sourced.
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
record() {  # name signal seconds storage [camera]
  python3 tests/ros/publisher.py ${5:-} &
  pub=$!
  sleep 1
  timeout -s "$2" "$3" ros2 bag record -s "$4" -o "$out/$1" /imu /tf /tf_static /camera \
    > "$out/$1.log" 2>&1 || true
  kill $pub; wait $pub 2>/dev/null || true
}
record clean_mcap INT 14 mcap
record clean_sqlite3 INT 14 sqlite3
record killed KILL 8 mcap camera

python3 -m robot_bagcheck "$out" --json > "$out/result.json" || true
python3 - "$out/result.json" <<'PY'
import json, sys
rs = {r['bag']: r for r in json.load(open(sys.argv[1]))['recordings']}
assert set(rs) == {'clean_mcap', 'clean_sqlite3', 'killed'}, list(rs)
for name in ('clean_mcap', 'clean_sqlite3'):
    r = rs[name]
    titles = [f['title'] for f in r['findings']]
    imu = {t['topic']: t for t in r['topics']}['/imu']
    assert imu['count'] > 200 and abs(imu['nominal_hz'] - 50) < 3, imu
    assert any(t.startswith('/imu has 1 gap') for t in titles), titles
    assert r['has_metadata'] and all(f['ended'] in ('footer', 'complete') for f in r['files']), r['files']
    assert not any('cut off' in t for t in titles), titles
    print('ok %-14s %5d messages, findings: %s' % (name, r['messages'], titles))
k = rs['killed']
assert any('cut off' in f['title'] for f in k['findings']), k['findings']
assert k['messages'] > 0
print('ok %-14s %5d messages kept from a killed recorder' % ('killed', k['messages']))
PY
