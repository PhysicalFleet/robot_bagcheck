# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""
One streaming pass over a recording: per-topic timing, header stamps, sizes, TF.

Only the log time of each message is kept (8 bytes); payloads are looked at once
and dropped, so multi-gigabyte bags stay cheap.
"""

from array import array
import struct
import zlib

from .tf import parse_tf_frames

NS = 1e9
HEADER_FIRST_TYPES = ('Header',)


def _looks_like_header(data):
    """Does this CDR payload start with a std_msgs/Header (stamp + frame_id)?"""
    if len(data) < 17 or data[0] != 0 or data[1] not in (0, 1, 2, 3, 6, 7):
        return None
    e = '<' if data[1] & 1 else '>'
    sec, nsec, n = struct.unpack_from(e + 'iII', data, 4)
    if nsec >= 1000000000 or n == 0 or n > 256 or 16 + n > len(data):
        return None
    frame = bytes(data[16:16 + n])
    if frame[-1:] != b'\0' or not all(32 <= c < 127 for c in frame[:-1]):
        return None
    return sec + nsec * 1e-9


def _definition_starts_with_header(text):
    for line in text.decode('utf-8', 'replace').splitlines():
        line = line.split('#', 1)[0].strip()
        if not line or line.startswith('='):
            continue
        return line.split()[0] in ('std_msgs/Header', 'Header', 'std_msgs/msg/Header')
    return False


class TopicAcc:
    __slots__ = ('topic', 'type', 'times', 'bytes', 'stamps', 'lat', 'header', '_probe',
                 'dups', '_last', 'zero_stamps', 'qos')

    def __init__(self, topic, typ):
        self.topic, self.type = topic, typ
        self.times = array('q')
        self.bytes = 0
        self.stamps = array('d')
        self.lat = array('d')       # receive time minus header stamp, per message
        self.header = None          # True / False once decided
        self._probe = []
        self.dups = 0
        self._last = None
        self.zero_stamps = 0
        self.qos = ''


class Recording:
    """Accumulates everything about one bag while its files are read."""

    def __init__(self):
        self.topics = {}
        self.tf = {}                # child -> {'parents': {p: count}, 'times': array, 'static'}
        self.files = []             # per file: path, ended, first, last, count, problems
        self.backwards = []         # (elapsed_s, jump_s) where log time went back
        self.first_seen = None
        self.defs = {}

    def add_file(self, source, tick=None):
        first = last = None
        count = 0
        hi = None
        for topic, typ, t, data in source.messages():
            acc = self.topics.get(topic)
            if acc is None:
                acc = self.topics[topic] = TopicAcc(topic, typ)
                d = source.definitions().get(topic) if source.kind == 'mcap' else None
                if d is not None:
                    acc.header = _definition_starts_with_header(d)
            acc.times.append(t)
            if self.first_seen is None:
                self.first_seen = t
            acc.bytes += len(data)
            count += 1
            if first is None or t < first:
                first = t
            if last is None or t > last:
                last = t
            if hi is not None and t < hi - 1_000_000_000:
                # elapsed recording time before the jump, and how far back it went
                self.backwards.append(((hi - self.first_seen) / NS, (hi - t) / NS))
                hi = t
            elif hi is None or t > hi:
                hi = t
            self._payload(acc, typ, t, data)
            if tick and not count % 20000:
                tick(count)
        for topic, typ in source.types.items():
            if topic not in self.topics:
                self.topics[topic] = TopicAcc(topic, typ)
        for topic, q in source.qos.items():
            self.topics[topic].qos = q or ''
        self.files.append({'path': source.path, 'kind': source.kind, 'ended': source.ended,
                           'first': first, 'last': last, 'messages': count,
                           'problems': list(source.problems),
                           'compression': sorted(source.compression)})

    def _payload(self, acc, typ, t, data):
        if typ.endswith('TFMessage') and (acc.topic.endswith('/tf') or
                                          acc.topic.endswith('/tf_static')):
            self._tf(acc.topic.endswith('_static'), t, data)
        if acc.header is None:
            acc._probe.append((_looks_like_header(data), t, len(data), data[:256]))
            if len(acc._probe) >= 12:
                acc.header = sum(1 for x in acc._probe if x[0] is not None) >= 10
                self._replay(acc)
            return
        if acc.header:
            self._stamp(acc, _looks_like_header(data), t, len(data), data[:256])

    def _replay(self, acc):
        if acc.header:
            for st, t, size, head in acc._probe:
                self._stamp(acc, st, t, size, head)
        acc._probe = []

    @staticmethod
    def _stamp(acc, st, t, size, head):
        if st is None:
            return
        if st == 0:
            acc.zero_stamps += 1
        else:
            acc.lat.append(t / NS - st)
        acc.stamps.append(st)
        key = (st, size, zlib.crc32(bytes(head)))
        if key == acc._last and st != 0:
            acc.dups += 1
        acc._last = key

    def _tf(self, static, t, data):
        frames = parse_tf_frames(bytes(data))
        if not frames:
            return
        for parent, child, _stamp in frames:
            f = self.tf.get(child)
            if f is None:
                if len(self.tf) > 5000:
                    continue
                f = self.tf[child] = {'parents': {}, 'times': array('q'), 'static': False,
                                      'dynamic': False}
            f['parents'][parent] = f['parents'].get(parent, 0) + 1
            if static:
                f['static'] = True
            else:
                f['dynamic'] = True
                f['times'].append(t)

    def finish(self):
        for acc in self.topics.values():   # topics too short to decide on a header
            if acc.header is None and acc._probe:
                acc.header = sum(1 for x in acc._probe if x[0] is not None) >= max(
                    1, len(acc._probe) - 1)
                self._replay(acc)
        return self


# ------------------------------------------------------------- statistics --

def _median(sorted_vals):
    n = len(sorted_vals)
    if not n:
        return None
    return sorted_vals[n // 2] if n % 2 else 0.5 * (sorted_vals[n // 2 - 1] + sorted_vals[n // 2])


def _pct(sorted_vals, q):
    if not sorted_vals:
        return None
    return sorted_vals[min(len(sorted_vals) - 1, int(q * len(sorted_vals)))]


def topic_stats(acc, bag_start):
    times = sorted(acc.times)   # receive order may interleave between split files
    n = len(times)
    out = {'topic': acc.topic, 'type': acc.type, 'count': n, 'bytes': acc.bytes,
           'avg_size': acc.bytes / n if n else 0, 'header': bool(acc.header), 'qos': acc.qos,
           'gaps': [], 'drops': [], 'dups': acc.dups, 'periodic': False}
    if n:
        out['first_s'] = (times[0] - bag_start) / NS
        out['last_s'] = (times[-1] - bag_start) / NS
    if n < 3:
        return out
    ivals = [(b - a) / NS for a, b in zip(times, times[1:])]
    s = sorted(ivals)
    med = _median(s)
    out['period_s'] = med
    out['hz'] = (n - 1) / max((times[-1] - times[0]) / NS, 1e-9)
    near = sum(1 for x in ivals if med and 0.5 * med <= x <= 1.5 * med)
    out['periodic'] = bool(med and med > 0 and near >= 0.8 * len(ivals) and n >= 20)
    out['nominal_hz'] = (1.0 / med) if med else None
    out['max_gap_s'] = s[-1]
    if out['periodic']:
        limit = max(5 * med, med + 0.5)
        for a, b in zip(times, times[1:]):
            dt = (b - a) / NS
            if dt > limit:
                out['gaps'].append({'at_s': (a - bag_start) / NS, 'duration_s': dt,
                                    'missing': int(round(dt / med)) - 1})
        out['drops'] = _rate_drops(times, med, bag_start)
    if acc.header and len(acc.stamps) >= 3:
        out['stamps'] = _stamp_stats(acc, times)
    return out


def _rate_drops(times, period, bag_start, window=5.0):
    """Windows where a periodic topic ran below half its normal rate (outside full gaps)."""
    expected = window / period
    if expected < 4:
        return []
    start = times[0]
    end = times[-1]
    counts = {}
    for t in times:
        counts[int((t - start) / NS // window)] = counts.get(int((t - start) / NS // window), 0) + 1
    drops, run = [], None
    last_bin = int((end - start) / NS // window)
    for b in range(0, last_bin):          # the last bin is partial
        low = 0 < counts.get(b, 0) < 0.5 * expected
        if low:
            run = run or [b, b]
            run[1] = b
        elif run:
            drops.append(run)
            run = None
    if run:
        drops.append(run)
    return [{'at_s': (start - bag_start) / NS + a * window, 'duration_s': (b - a + 1) * window,
             'rate': sum(counts.get(x, 0) for x in range(a, b + 1)) / ((b - a + 1) * window)}
            for a, b in drops if b - a + 1 >= 1]


def _stamp_stats(acc, times):
    stamps = acc.stamps
    lat = sorted(acc.lat)
    out = {'zero': acc.zero_stamps}
    valid = [x for x in stamps if x > 0]
    if valid and max(valid) < 1e9 and times[0] / NS > 1e9:
        out['sim_time'] = True
        return out
    if lat:
        out['latency_med_s'] = _median(lat)
        out['latency_p99_s'] = _pct(lat, 0.99)
        out['latency_min_s'] = lat[0]
        out['future'] = sum(1 for x in lat if x < -0.05)
    back = frozen = run = 0
    for a, b in zip(stamps, stamps[1:]):
        if b < a - 1e-6:
            back += 1
        if b == a and b > 0:
            run += 1
            frozen = max(frozen, run)
        else:
            run = 0
    out['backwards'] = back
    out['frozen_run'] = frozen
    return out


def tf_summary(rec, start=0):
    frames = []
    for child, f in rec.tf.items():
        times = sorted(f['times'])
        period = None
        gaps = []
        if len(times) >= 10:
            iv = sorted((b - a) / NS for a, b in zip(times, times[1:]))
            period = _median(iv)
            limit = max(5 * period, period + 0.5)
            gaps = [{'at_s': (a - start) / NS, 'duration_s': (b - a) / NS}
                    for a, b in zip(times, times[1:]) if (b - a) / NS > limit]
        frames.append({'frame': child, 'parents': dict(f['parents']), 'static': f['static'],
                       'dynamic': f['dynamic'], 'count': len(times),
                       'hz': (len(times) - 1) / ((times[-1] - times[0]) / NS)
                       if len(times) > 1 and times[-1] > times[0] else None,
                       'gaps': gaps,
                       'longest_gap_s': max(g['duration_s'] for g in gaps) if gaps else None})
    frames.sort(key=lambda x: x['frame'])
    children = {f['frame'] for f in frames}
    roots = sorted({p for f in frames for p in f['parents'] if p not in children})
    return {'frames': frames, 'roots': roots}


def bag_silences(rec, start, min_s=2.0):
    """Stretches where no topic at all was written (recorder or system stalled)."""
    all_t = sorted(t for acc in rec.topics.values() for t in acc.times)
    out = []
    for a, b in zip(all_t, all_t[1:]):
        if (b - a) / NS >= min_s:
            out.append({'at_s': (a - start) / NS, 'duration_s': (b - a) / NS})
    return out
