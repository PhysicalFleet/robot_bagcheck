# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Find recordings on disk and read their messages, whatever the storage format."""

import os
import re
import sqlite3
from urllib.request import pathname2url

from .mcap import McapReader


class Source:
    """One file of a recording; iterate (topic, type, log_time_ns, data)."""

    def __init__(self, path):
        self.path = path
        self.kind = 'mcap' if path.endswith('.mcap') else 'sqlite3'
        self.ended = None
        self.problems = []
        self.types = {}        # topic -> type
        self.qos = {}          # topic -> offered qos text
        self.compression = set()
        self._reader = None
        self._done = 0

    def position(self):
        """Bytes read so far (MCAP), for progress."""
        return self._reader.position if self._reader else self._done

    def messages(self):
        if os.path.getsize(self.path) == 0:
            raise ValueError('empty file')
        if self.kind == 'mcap':
            yield from self._mcap()
        else:
            yield from self._sqlite()

    def _mcap(self):
        r = self._reader = McapReader(self.path)
        for ch, log_t, _pub, data in r.messages():
            c = r.channels.get(ch)
            if c is None:
                continue
            topic = c['topic']
            if topic not in self.types:
                s = r.schemas.get(c['schema_id'])
                self.types[topic] = s['name'] if s else '?'
                self.qos[topic] = c['metadata'].get('offered_qos_profiles', '')
                self._defs = getattr(self, '_defs', {})
                if s:
                    self._defs[topic] = s['data']
            yield topic, self.types[topic], log_t, data
        self.ended = r.ended
        self.problems = r.problems
        self.compression = r.compression
        self.statistics = r.statistics
        for c in r.channels.values():   # topics declared but never written
            if c['topic'] not in self.types:
                s = r.schemas.get(c['schema_id'])
                self.types[c['topic']] = s['name'] if s else '?'
                self.qos[c['topic']] = c['metadata'].get('offered_qos_profiles', '')

    def definitions(self):
        return getattr(self, '_defs', {})

    def _sqlite(self):
        uri = 'file:%s?mode=ro' % pathname2url(os.path.abspath(self.path))
        try:
            db = sqlite3.connect(uri, uri=True)
        except sqlite3.Error as e:
            self.ended = 'corrupt'
            self.problems.append(str(e))
            return
        try:
            cols = {r[1] for r in db.execute('PRAGMA table_info(topics)')}
            qcol = 'offered_qos_profiles' if 'offered_qos_profiles' in cols else "''"
            topics = {}
            for tid, name, typ, qos in db.execute(
                    'SELECT id, name, type, %s FROM topics' % qcol):
                topics[tid] = name
                self.types[name] = typ
                self.qos[name] = qos or ''
            cur = db.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY id')
            while True:
                rows = cur.fetchmany(2000)
                if not rows:
                    break
                for tid, ts, data in rows:
                    name = topics.get(tid)
                    if name is not None:
                        yield name, self.types[name], ts, data
            self.ended = 'complete'
        except sqlite3.DatabaseError as e:
            self.ended = 'corrupt'
            self.problems.append('sqlite: %s' % e)
        finally:
            db.close()


class Bag:
    """A recording: one file, or a rosbag2 directory with metadata.yaml and split files."""

    def __init__(self, path):
        self.path = path.rstrip('/\\') or path
        self.name = os.path.basename(self.path)
        self.metadata = None
        if os.path.isdir(self.path):
            meta = os.path.join(self.path, 'metadata.yaml')
            self.metadata = read_metadata(meta) if os.path.exists(meta) else None
            files = [os.path.join(self.path, f) for f in os.listdir(self.path)
                     if f.endswith(('.mcap', '.db3'))]
            self.files = sorted(files, key=_split_order)
        else:
            self.files = [self.path]
        self.sources = [Source(f) for f in self.files]

    def missing_files(self):
        """Split files listed in metadata.yaml that are not on disk."""
        if not self.metadata:
            return []
        have = {os.path.basename(f) for f in self.files}
        return [f for f in self.metadata.get('files', []) if os.path.basename(f) not in have]

    def split_gaps(self):
        """Numbered split files that are not on disk: [(after_file, before_file, first, last)]."""
        nums = []
        for f in self.files:
            m = re.search(r'_(\d+)\.(mcap|db3)$', f)
            if not m:
                return []
            nums.append((int(m.group(1)), f))
        out = []
        if nums and nums[0][0] > 0 and not self.metadata:
            out.append((None, nums[0][1], 0, nums[0][0] - 1))
        for (a, fa), (b, fb) in zip(nums, nums[1:]):
            if b > a + 1:
                out.append((fa, fb, a + 1, b - 1))
        return out

    def size(self):
        return sum(os.path.getsize(f) for f in self.files if os.path.exists(f))


def _split_order(path):
    m = re.search(r'_(\d+)\.(mcap|db3)$', path)
    return (int(m.group(1)) if m else -1, path)


def read_metadata(path):
    """The few fields of rosbag2's metadata.yaml we need, without a YAML dependency."""
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            text = f.read()
    except OSError:
        return None
    out = {'files': [], 'counts': {}}
    m = re.search(r'relative_file_paths:\s*\n((?:\s*-\s*.+\n)+)', text)
    if m:
        out['files'] = [ln.split('-', 1)[1].strip().strip('"\'')
                        for ln in m.group(1).splitlines() if ln.strip()]
    # one block per topic, however many QoS lines it has (Jazzy writes a lot of them)
    for block in re.split(r'\n\s*-\s*topic_metadata:', text)[1:]:
        name = re.search(r'^\s*name:\s*(\S+)', block, re.M)
        count = re.search(r'^\s*message_count:\s*(\d+)', block, re.M)
        if name and count:
            out['counts'].setdefault(name.group(1).strip('"\''), int(count.group(1)))
    m = re.search(r'^  message_count:\s*(\d+)', text, re.M)
    if m:
        out['message_count'] = int(m.group(1))
    m = re.search(r'storage_identifier:\s*(\S+)', text)
    if m:
        out['storage'] = m.group(1)
    return out


def _is_bag_dir(path, entries):
    """metadata.yaml, or recording files that are the numbered splits of one recording."""
    if 'metadata.yaml' in entries:
        return True
    files = [e for e in entries if e.endswith(('.mcap', '.db3'))]
    if not files:
        return False
    prefixes = {re.sub(r'_\d+\.(mcap|db3)$', '', f) for f in files}
    return len(prefixes) == 1 and all(re.search(r'_\d+\.(mcap|db3)$', f) for f in files)


def find_bags(path):
    """A file, a bag directory, or a directory holding several bags (one level deep)."""
    path = path.rstrip('/\\') or path
    if os.path.isfile(path):
        return [Bag(path)]
    if not os.path.isdir(path):
        return []
    entries = os.listdir(path)
    if _is_bag_dir(path, entries):
        return [Bag(path)]
    bags = []
    for e in sorted(entries):
        sub = os.path.join(path, e)
        if os.path.isdir(sub):
            try:
                inner = os.listdir(sub)
            except OSError:
                continue
            if _is_bag_dir(sub, inner) or any(x.endswith(('.mcap', '.db3')) for x in inner):
                bags.append(Bag(sub))
        elif e.endswith(('.mcap', '.db3')):
            bags.append(Bag(sub))
    return bags
