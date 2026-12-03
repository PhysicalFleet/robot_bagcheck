# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""
Streaming MCAP reader (standard library only, plus optional zstd / lz4).

Written to survive the files a checker is most often pointed at: recordings that
were killed or lost power. It reads records front to back and never needs the
summary section, so a truncated file still yields every complete message, and the
reader reports how the file ended.
"""

import struct

MAGIC = b'\x89MCAP0\r\n'

OP_HEADER, OP_FOOTER, OP_SCHEMA, OP_CHANNEL, OP_MESSAGE, OP_CHUNK = 1, 2, 3, 4, 5, 6
OP_MESSAGE_INDEX, OP_CHUNK_INDEX, OP_ATTACHMENT, OP_STATISTICS, OP_METADATA = 7, 8, 9, 11, 12
OP_DATA_END = 15


class McapError(Exception):
    pass


def _decompressor(name):
    if name in ('', None):
        return lambda data, size: data
    if name == 'zstd':
        try:
            import zstandard
        except ImportError:
            try:
                from compression import zstd   # Python 3.14+
                return lambda data, size: zstd.decompress(data)
            except ImportError:
                raise McapError('this bag is zstd-compressed: pip install zstandard') from None
        dctx = zstandard.ZstdDecompressor()
        return lambda data, size: dctx.decompress(data, max_output_size=size)
    if name == 'lz4':
        try:
            import lz4.frame
        except ImportError:
            raise McapError('this bag is lz4-compressed: pip install lz4') from None
        return lambda data, size: lz4.frame.decompress(data)
    raise McapError('unknown MCAP compression %r' % name)


def _str(buf, pos):
    (n,) = struct.unpack_from('<I', buf, pos)
    pos += 4
    return bytes(buf[pos:pos + n]).decode('utf-8', 'replace'), pos + n


def _map(buf, pos):
    (n,) = struct.unpack_from('<I', buf, pos)
    pos += 4
    end = pos + n
    out = {}
    while pos < end:
        k, pos = _str(buf, pos)
        v, pos = _str(buf, pos)
        out[k] = v
    return out, end


class McapReader:
    """
    Iterate messages: for (channel, log_time_ns, publish_time_ns, data) in reader.messages().

    After iterating, `schemas`, `channels`, `statistics`, `profile`, `ended` ('footer',
    'truncated', 'corrupt') and `problems` describe the file.
    """

    def __init__(self, path):
        self.path = path
        self.schemas = {}      # id -> {'name', 'encoding', 'data'}
        self.channels = {}     # id -> {'topic', 'schema_id', 'encoding', 'metadata'}
        self.statistics = None
        self.profile = None
        self.ended = None
        self.problems = []
        self.chunks = 0
        self.compression = set()
        self.position = 0

    def messages(self):
        with open(self.path, 'rb') as f:
            if f.read(8) != MAGIC:
                raise McapError('not an MCAP file (bad magic)')
            while True:
                head = f.read(9)
                if not head:
                    self.ended = self.ended or 'truncated'
                    return
                if len(head) < 9:
                    self.ended = 'truncated'
                    return
                op, length = head[0], struct.unpack_from('<Q', head, 1)[0]
                if length > 1 << 40:
                    self.ended = 'corrupt'
                    self.problems.append('record with an impossible length at byte %d' %
                                         (f.tell() - 9))
                    return
                if op == OP_CHUNK and length > 64 << 20:
                    body = f.read(length)   # big chunks are fine, just read them
                else:
                    body = f.read(length)
                self.position = f.tell()
                if len(body) < length:
                    self.ended = 'truncated'
                    return
                if op == OP_FOOTER:
                    self.ended = 'footer'
                    return
                try:
                    yield from self._record(op, body)
                except McapError:
                    raise
                except (struct.error, ValueError, UnicodeDecodeError) as e:
                    self.problems.append('unreadable record (opcode %d): %s' % (op, e))

    def _record(self, op, body, in_chunk=False):
        if op == OP_MESSAGE:
            ch, _seq, log_t, pub_t = struct.unpack_from('<HIQQ', body, 0)
            yield ch, log_t, pub_t, body[22:]
        elif op == OP_CHUNK:
            self.chunks += 1
            _start, _end, usize, _crc = struct.unpack_from('<QQQI', body, 0)
            comp, pos = _str(body, 28)
            (rlen,) = struct.unpack_from('<Q', body, pos)
            pos += 8
            records = body[pos:pos + rlen]
            self.compression.add(comp or 'none')
            if len(records) < rlen:
                self.problems.append('a chunk is cut short')
                return
            try:
                data = _decompressor(comp)(bytes(records), usize)
            except McapError:
                raise
            except Exception as e:
                self.problems.append('a %s chunk could not be decompressed: %s' % (comp, e))
                return
            view = memoryview(data)
            p = 0
            while p + 9 <= len(view):
                rop = view[p]
                (rl,) = struct.unpack_from('<Q', view, p + 1)
                p += 9
                if p + rl > len(view):
                    self.problems.append('a record inside a chunk is cut short')
                    break
                yield from self._record(rop, view[p:p + rl], True)
                p += rl
        elif op == OP_SCHEMA:
            (sid,) = struct.unpack_from('<H', body, 0)
            name, pos = _str(body, 2)
            enc, pos = _str(body, pos)
            (n,) = struct.unpack_from('<I', body, pos)
            self.schemas[sid] = {'name': name, 'encoding': enc,
                                 'data': bytes(body[pos + 4:pos + 4 + n])}
        elif op == OP_CHANNEL:
            cid, sid = struct.unpack_from('<HH', body, 0)
            topic, pos = _str(body, 4)
            enc, pos = _str(body, pos)
            meta, pos = _map(body, pos)
            self.channels[cid] = {'topic': topic, 'schema_id': sid, 'encoding': enc,
                                  'metadata': meta}
        elif op == OP_HEADER:
            self.profile, _ = _str(body, 0)
        elif op == OP_STATISTICS:
            count = struct.unpack_from('<Q', body, 0)[0]
            start, end = struct.unpack_from('<QQ', body, 26)
            self.statistics = {'message_count': count, 'start': start, 'end': end}
        elif op == OP_DATA_END:
            self.ended = 'data_end'   # summary follows; the footer will confirm
        # message index, chunk index, attachments, metadata: not needed here
        return
        yield   # pragma: no cover  (makes this a generator in every branch)
