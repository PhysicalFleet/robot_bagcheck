# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Read frame names from the raw CDR bytes of tf2_msgs/TFMessage (no ROS needed)."""

import struct

_CDR2_IDS = {0x0006, 0x0007, 0x000a, 0x000b, 0x0010, 0x0011}


def parse_tf_frames(raw):
    """
    Return [(parent, child, stamp_sec_float), ...] from a serialized TFMessage.

    Returns None if the bytes don't look like a TFMessage.
    """
    if len(raw) < 8:
        return None
    rep = (raw[0] << 8) | raw[1]
    le = raw[1] & 1
    e = '<' if le else '>'
    max_align = 4 if rep in _CDR2_IDS else 8
    data = memoryview(raw)[4:]
    n_bytes = len(data)
    pos = 0

    def align(p, a):
        a = min(a, max_align)
        return (p + a - 1) & ~(a - 1)

    def read_u32(p):
        p = align(p, 4)
        if p + 4 > n_bytes:
            raise ValueError
        return struct.unpack_from(e + 'I', data, p)[0], p + 4

    def read_str(p):
        ln, p = read_u32(p)
        if ln > 4096 or p + ln > n_bytes:
            raise ValueError
        s = bytes(data[p:p + ln]).rstrip(b'\0').decode('utf-8', 'replace')
        return s, p + ln

    out = []
    try:
        count, pos = read_u32(pos)
        if count > 100000:
            return None
        for _ in range(count):
            pos = align(pos, 4)
            if pos + 8 > n_bytes:
                return None
            sec, nsec = struct.unpack_from(e + 'iI', data, pos)
            pos += 8
            parent, pos = read_str(pos)
            child, pos = read_str(pos)
            pos = align(pos, 8) + 7 * 8   # translation (3 doubles) + rotation (4 doubles)
            if pos > n_bytes:
                return None
            out.append((parent.lstrip('/'), child.lstrip('/'), sec + nsec * 1e-9))
    except (ValueError, struct.error):
        return None
    return out
