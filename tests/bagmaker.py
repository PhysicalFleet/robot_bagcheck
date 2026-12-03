# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Write small rosbag2-style recordings (MCAP and sqlite3) for the tests."""

import os
import sqlite3
import struct

MAGIC = b'\x89MCAP0\r\n'
NS = 1_000_000_000
T0 = 1_780_000_000 * NS   # a wall-clock time in 2026

HEADER_DEF = b'std_msgs/Header header\nfloat64 x\n'


def cdr_header(stamp_ns, frame='base_link', payload=b'\0' * 8):
    sec, nsec = divmod(stamp_ns, NS)
    f = frame.encode() + b'\0'
    body = struct.pack('<iII', sec, nsec, len(f)) + f
    body += b'\0' * (-len(body) % 8) + payload
    return b'\x00\x01\x00\x00' + body


def cdr_string(s):
    b = s.encode() + b'\0'
    return b'\x00\x01\x00\x00' + struct.pack('<I', len(b)) + b


def cdr_tf(transforms):
    """transforms: [(parent, child, stamp_ns)]"""
    out = bytearray(struct.pack('<I', len(transforms)))

    def pad(a):
        out.extend(b'\0' * (-len(out) % a))
    for parent, child, st in transforms:
        pad(4)
        sec, nsec = divmod(st, NS)
        out += struct.pack('<iI', sec, nsec)
        for s in (parent, child):
            b = s.encode() + b'\0'
            pad(4)
            out += struct.pack('<I', len(b)) + b
        pad(8)
        out += struct.pack('<7d', 0, 0, 0, 0, 0, 0, 1)
    return b'\x00\x01\x00\x00' + bytes(out)


def _rec(op, body):
    return bytes([op]) + struct.pack('<Q', len(body)) + body


def _s(x):
    b = x.encode() if isinstance(x, str) else x
    return struct.pack('<I', len(b)) + b


def _map(d):
    body = b''.join(_s(k) + _s(v) for k, v in d.items())
    return struct.pack('<I', len(body)) + body


def write_mcap(path, topics, messages, end='footer', chunked=False, compression=''):
    """
    topics: {name: (type, definition_bytes)}
    messages: [(topic, log_time_ns, data)]
    end: 'footer' (clean), 'cut' (truncated in the middle of a record), 'none' (no footer)
    """
    ids = {}
    out = bytearray(MAGIC)
    out += _rec(1, _s('ros2') + _s('test'))
    body = bytearray()
    for i, (name, (typ, d)) in enumerate(topics.items(), 1):
        ids[name] = i
        body += _rec(3, struct.pack('<H', i) + _s(typ) + _s('ros2msg') + _s(d))
        body += _rec(4, struct.pack('<HH', i, i) + _s(name) + _s('cdr') +
                     _map({'offered_qos_profiles': ''}))
    for seq, (name, t, data) in enumerate(messages):
        body += _rec(5, struct.pack('<HIQQ', ids[name], seq, t, t) + data)
    if chunked:
        records = bytes(body)
        if compression == 'zstd':
            import zstandard
            comp = zstandard.ZstdCompressor().compress(records)
        else:
            comp = records
        t_min = min((m[1] for m in messages), default=0)
        t_max = max((m[1] for m in messages), default=0)
        out += _rec(6, struct.pack('<QQQI', t_min, t_max, len(records), 0) + _s(compression) +
                    struct.pack('<Q', len(comp)) + comp)
    else:
        out += body
    if end == 'cut':
        out = out[:len(out) - 5]
    elif end == 'footer':
        out += _rec(15, struct.pack('<I', 0))
        out += _rec(2, struct.pack('<QQI', 0, 0, 0))
        out += MAGIC
    with open(path, 'wb') as f:
        f.write(out)
    return path


def write_db3(path, topics, messages):
    db = sqlite3.connect(path)
    db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, '
               'serialization_format TEXT, offered_qos_profiles TEXT)')
    db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, '
               'timestamp INTEGER, data BLOB)')
    ids = {}
    for i, (name, (typ, _d)) in enumerate(topics.items(), 1):
        ids[name] = i
        db.execute('INSERT INTO topics VALUES (?,?,?,?,?)', (i, name, typ, 'cdr', ''))
    db.executemany('INSERT INTO messages(topic_id, timestamp, data) VALUES (?,?,?)',
                   [(ids[n], t, d) for n, t, d in messages])
    db.commit()
    db.close()
    return path


def write_metadata(bag_dir, files, counts):
    lines = ['rosbag2_bagfile_information:', '  version: 9', '  storage_identifier: mcap',
             '  relative_file_paths:'] + ['    - %s' % f for f in files] + [
             '  topics_with_message_count:']
    for name, n in counts.items():
        lines += ['    - topic_metadata:', '        name: %s' % name,
                  '        type: sensor_msgs/msg/Imu', '        serialization_format: cdr',
                  '        offered_qos_profiles:', '          - history: keep_last',
                  '            depth: 10', '            reliability: reliable',
                  '            durability: volatile', '      message_count: %d' % n]
    lines.append('  message_count: %d' % sum(counts.values()))
    with open(os.path.join(bag_dir, 'metadata.yaml'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


# ---------------------------------------------------------------- scenarios --

TOPICS = {
    '/imu': ('sensor_msgs/msg/Imu', HEADER_DEF),
    '/status': ('std_msgs/msg/String', b'string data\n'),
    '/tf': ('tf2_msgs/msg/TFMessage', b'geometry_msgs/TransformStamped[] transforms\n'),
    '/tf_static': ('tf2_msgs/msg/TFMessage', b'geometry_msgs/TransformStamped[] transforms\n'),
}


def healthy(seconds=30, hz=50, skip=None, stamp=None, tf_parents=('odom',), static=True):
    """
    A clean robot recording: /imu at `hz`, /tf at hz/2, /status at 1 Hz, /tf_static once.
    skip(t_s) -> True drops that /imu + /tf sample; stamp(t_ns) -> header stamp to use.
    """
    msgs = []
    if static:
        msgs.append(('/tf_static', T0, cdr_tf([('base_link', 'imu_link', T0)])))
    n = int(seconds * hz)
    for i in range(n):
        t = T0 + i * NS // hz + 1000
        ts = i / hz
        if i % hz == 0:
            msgs.append(('/status', t, cdr_string('ok %d' % i)))
        if skip and skip(ts):
            continue
        st = stamp(t) if stamp else t - 2_000_000
        msgs.append(('/imu', t, cdr_header(st, 'imu_link', struct.pack('<d', i))))
        if i % 2 == 0:
            for p in tf_parents:
                msgs.append(('/tf', t, cdr_tf([(p, 'base_link', t)])))
    msgs.sort(key=lambda m: m[1])
    return msgs
