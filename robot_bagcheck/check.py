# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Check one recording: read it, measure it, and explain what is wrong with it."""

import os
import re
import time

from .analyze import bag_silences, NS, Recording, tf_summary, topic_stats

PROBLEM, WARN, INFO = 'problem', 'warning', 'info'
RANK = {PROBLEM: 0, WARN: 1, INFO: 2}
# topics every ROS 2 system has, which are usually empty in a recording
QUIET = ('/parameter_events', '/events/write_split', '/rosout')
HEAVY_RAW = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/PointCloud2', 'sensor_msgs/Image',
             'sensor_msgs/PointCloud2')


def _f(level, title, detail='', fix='', topics=()):
    return {'level': level, 'title': title, 'detail': detail, 'fix': fix, 'topics': list(topics)}


def _t(s):
    """Seconds into the recording -> m:ss."""
    s = max(0, int(round(s)))
    return '%d:%02d' % (s // 60, s % 60) if s < 3600 else '%d:%02d:%02d' % (
        s // 3600, (s % 3600) // 60, s % 60)


def _dur(s):
    if s < 1:
        return '%.0f ms' % (s * 1000)
    if s < 90:
        return '%.1f s' % s
    if s < 5400:
        return '%.1f min' % (s / 60)
    return '%.1f h' % (s / 3600)


def _size(n):
    for u in ('B', 'KB', 'MB', 'GB', 'TB'):
        if n < 1024 or u == 'TB':
            return ('%d %s' % (n, u)) if u == 'B' else '%.1f %s' % (n, u)
        n /= 1024.0


BINS = 120


def _bins(times, start, end, n=BINS):
    """Message counts in n equal slices of the recording (for the timeline)."""
    out = [0] * n
    span = end - start
    if span <= 0:
        if len(times):
            out[0] = len(times)
        return out
    for t in times:
        i = int((t - start) * n // span)
        out[min(max(i, 0), n - 1)] += 1
    return out


def check_bag(bag, topic_filter=None, progress=None):
    """Return a JSON-friendly result dict for one Bag."""
    rec = Recording()
    errors = []
    for i, src in enumerate(bag.sources):
        tick = None
        if progress:
            progress(i, len(bag.sources), src)

            def tick(n, i=i, s=src):
                progress(i, len(bag.sources), s, n)
        try:
            rec.add_file(src, tick=tick)
        except Exception as e:   # unreadable file: report it, keep going
            empty = os.path.exists(src.path) and os.path.getsize(src.path) == 0
            if not empty:
                errors.append('%s: %s' % (os.path.basename(src.path), e))
            ended = 'empty' if empty else 'needs ' + str(e).split()[-1] if 'pip install' in str(
                e) else 'unreadable'
            rec.files.append({'path': src.path, 'kind': src.kind, 'ended': ended,
                              'first': None, 'last': None, 'messages': 0,
                              'problems': [] if empty else [str(e)], 'compression': []})
        try:
            rec.files[-1]['bytes'] = os.path.getsize(src.path)
        except OSError:
            rec.files[-1]['bytes'] = 0
    rec.finish()
    if topic_filter:
        rx = re.compile(topic_filter)
        rec.topics = {k: v for k, v in rec.topics.items() if rx.search(k)}
    firsts = [f['first'] for f in rec.files if f['first'] is not None]
    lasts = [f['last'] for f in rec.files if f['last'] is not None]
    start, end = (min(firsts), max(lasts)) if firsts else (0, 0)
    topics = sorted((topic_stats(a, start) for a in rec.topics.values()),
                    key=lambda t: t['topic'])
    for t in topics:
        t['bins'] = _bins(rec.topics[t['topic']].times, start, end)
    holes = []
    byname = {f['path']: f for f in rec.files}
    for fa, fb, lo, hi in bag.split_gaps():
        a = byname.get(fa, {}).get('last') if fa else None
        b = byname.get(fb, {}).get('first')
        holes.append({'files': (lo, hi), 'after': os.path.basename(fa) if fa else None,
                      'at_s': (a - start) / NS if a and start else None,
                      'duration_s': (b - a) / NS if a and b else None})
    silences = bag_silences(rec, start) if start else []
    for sl in silences:
        sl['missing_files'] = any(
            h['at_s'] is not None and h['duration_s'] and
            _overlap(sl['at_s'], sl['duration_s'], h['at_s'], h['duration_s']) > 0.8 *
            sl['duration_s'] for h in holes)
    tf = tf_summary(rec, start)
    for f in tf['frames']:
        f['gaps'] = [g for g in f['gaps'] if not any(
            _overlap(g['at_s'], g['duration_s'], x['at_s'], x['duration_s']) >
            0.5 * g['duration_s'] for x in silences)]
        f['longest_gap_s'] = max((g['duration_s'] for g in f['gaps']), default=None)
    active = max(1e-9, (end - start) / NS - sum(x['duration_s'] for x in silences))
    for t in topics:
        t['avg_hz'] = t['count'] / active if t['count'] > 1 else None
        # a gap that is a whole-recording silence is reported once, not per topic
        t['gaps'] = [g for g in t['gaps'] if not any(
            _overlap(g['at_s'], g['duration_s'], x['at_s'], x['duration_s']) >
            0.5 * g['duration_s'] for x in silences)]
        t['drops'] = [d for d in t['drops'] if not any(
            _overlap(d['at_s'] - 5, d['duration_s'] + 10, x['at_s'], x['duration_s']) > 0
            for x in silences)]
    res = {
        'bag': bag.name, 'path': bag.path, 'size': bag.size(),
        'files': [dict(f, path=os.path.basename(f['path'])) for f in rec.files],
        'storage': sorted({f['kind'] for f in rec.files}),
        'compression': sorted({c for f in rec.files for c in f['compression']}),
        'start_ns': start, 'end_ns': end, 'duration_s': (end - start) / NS if end else 0,
        'start_iso': time.strftime('%Y-%m-%d %H:%M:%S %Z', time.localtime(start / NS))
        if start else None,
        'messages': sum(t['count'] for t in topics), 'topics': topics,
        'tf': tf, 'silences': silences, 'holes': holes,
        'backwards': [{'at_s': at, 'jump_s': j} for at, j in rec.backwards],
        'metadata': bag.metadata, 'missing_files': bag.missing_files(), 'errors': errors,
        'has_metadata': bag.metadata is not None,
        'directory': os.path.isdir(bag.path),
    }
    res['findings'] = findings(res)
    res['score'] = score(res['findings'])
    return res


def _overlap(a, da, b, db):
    return max(0.0, min(a + da, b + db) - max(a, b))


def score(fs):
    """100 = nothing found. Problems cost 25 (up to 75), warnings 6 (up to 30)."""
    p = sum(1 for f in fs if f['level'] == PROBLEM)
    w = sum(1 for f in fs if f['level'] == WARN)
    return max(0, 100 - min(75, 25 * p) - min(30, 6 * w))


def findings(r):
    out = []
    add = out.append
    topics = {t['topic']: t for t in r['topics']}
    dur = r['duration_s']

    # --- the files themselves --------------------------------------------------
    files = r['files']
    empty = [f for f in files if f['ended'] == 'empty']
    cut = [f for f in files if f['ended'] == 'truncated']
    for f in cut:
        last = f is files[-1] or all(g['ended'] == 'empty' for g in files[files.index(f) + 1:])
        after = files[files.index(f) + 1:]
        disk_full = bool(after) and all(g['ended'] == 'empty' for g in after)
        at = _t(((f['last'] or r['start_ns']) - r['start_ns']) / NS)
        if f['last'] and r['duration_s'] > 3600:
            at += time.strftime(' (%Y-%m-%d %H:%M)', time.localtime(f['last'] / NS))
        if disk_full:
            title = 'Recording stopped at %s: %s is cut off and the %d file(s) after it are ' \
                    'empty' % (at, f['path'], len(after))
            detail = ('The recorder kept opening new files but could not write to them. This is '
                      'what a full disk looks like. %s complete messages were read from %s.'
                      % ('{:,}'.format(f['messages']), f['path']))
            fix = ('Check free space (df -h) and delete or move old recordings; rotate with '
                   '--max-bag-size and remove old splits. Recover the cut-off file with '
                   '`mcap recover in.mcap -o out.mcap`.')
        else:
            title = '%s is cut off%s' % (f['path'], ' (still recording, or the recorder was '
                                         'killed)' if last else '')
            detail = ('The file has no end marker: the recorder was stopped abruptly, the machine '
                      'lost power, or it is still being written. %s complete messages were read; '
                      'anything after %s was not saved.' % ('{:,}'.format(f['messages']), at))
            fix = ('Stop recordings with Ctrl-C (SIGINT) and let the recorder exit. To repair '
                   'the file for other tools: `mcap recover in.mcap -o out.mcap` (MCAP) or '
                   '`ros2 bag reindex <bag dir>`.')
        add(_f(WARN if last and not disk_full else PROBLEM, title, detail, fix))
    shown = {g['path'] for f in cut for g in files[files.index(f) + 1:]
             if all(h['ended'] == 'empty' for h in files[files.index(f) + 1:])}
    rest = [f['path'] for f in empty if f['path'] not in shown]
    if rest and len(files) == 1:
        add(_f(PROBLEM, '%s is empty (0 bytes)' % rest[0],
               'Nothing reached the disk: the recorder was killed or crashed before its first '
               'write (MCAP writes in chunks, so the first seconds stay in memory), the disk is '
               'full, or the copy did not finish.',
               'Stop recordings with Ctrl-C and let the recorder exit; check free space (df -h).'))
    elif rest:
        add(_f(PROBLEM if len(rest) > 1 or rest[0] != files[-1]['path'] else WARN,
               '%d file(s) are empty (0 bytes)' % len(rest), ', '.join(rest[:5]) + (
                   ' and %d more' % (len(rest) - 5) if len(rest) > 5 else '') +
               '. The recorder created them but wrote nothing: a full disk, a crash right after '
               'a split, or a copy that did not finish.',
               'Check free space (df -h) on the recording machine.'))
    for f in files:
        if f['ended'] in ('corrupt', 'unreadable'):
            add(_f(PROBLEM, '%s could not be read' % f['path'],
                   '; '.join(f['problems'][:3]) or 'unknown error',
                   'Try `mcap recover` (MCAP) or sqlite3 .recover (db3) on a copy.'))
        elif not f['ended'].startswith('needs '):
            for p in f['problems'][:2]:
                add(_f(WARN, 'Damaged data in %s' % f['path'], p))
    needs = sorted({f['ended'][6:] for f in files if f['ended'].startswith('needs ')})
    for pkg in needs:
        add(_f(PROBLEM, 'This recording is %s-compressed: install %s to read it' % (
            'zstd' if pkg == 'zstandard' else pkg, pkg),
            'Compressed MCAP chunks need one small extra package. Nothing was checked in %d '
            'file(s).' % sum(1 for f in files if f['ended'] == 'needs ' + pkg),
            'pip install %s   (or: uvx --with %s --from git+https://github.com/PhysicalFleet/'
            'robot_bagcheck robot-bagcheck <bag>)' % (pkg, pkg)))
    if r['directory'] and not r['has_metadata'] and files:
        add(_f(WARN, 'metadata.yaml is missing',
               'rosbag2 writes metadata.yaml when a recording ends cleanly; without it '
               '`ros2 bag play` and `ros2 bag info` refuse the directory.',
               'ros2 bag reindex <bag dir>'))
    if r['missing_files']:
        add(_f(PROBLEM, '%d split file(s) listed in metadata.yaml are missing'
               % len(r['missing_files']), ', '.join(r['missing_files'][:5]),
               'Copy the complete recording directory.'))
    elif r['holes']:
        n = sum(h['files'][1] - h['files'][0] + 1 for h in r['holes'])
        add(_f(PROBLEM, '%d split file(s) are missing from the directory' % n,
               '; '.join('numbers %d-%d%s' % (h['files'][0], h['files'][1],
                                              (' (%s of data after %s)' % (
                                                  _dur(h['duration_s']), _t(h['at_s'])))
                                              if h['duration_s'] else '')
                         if h['files'][1] > h['files'][0] else 'number %d' % h['files'][0]
                         for h in r['holes'][:4]) + '.',
               'Copy the complete recording directory.'))
    meta = r['metadata'] or {}
    if meta.get('counts'):
        short = [(name, want, topics[name]['count']) for name, want in meta['counts'].items()
                 if name in topics and topics[name]['count'] < want]
        if short:
            add(_f(WARN, 'Fewer messages on disk than metadata.yaml says',
                   '; '.join('%s: %d of %d' % s for s in short[:5]),
                   'Files were truncated or are incomplete copies.',
                   [s[0] for s in short]))
    if not r['messages'] and (needs or all(
            f['ended'] in ('empty', 'unreadable', 'corrupt') for f in files)):
        return _sort(out)
    if not r['messages']:
        add(_f(PROBLEM, 'The recording contains no messages',
               'Topics were declared but nothing was written.' if topics else
               'No topics and no messages.'))
        return _sort(out)

    # --- whole recording ---------------------------------------------------------
    for b in r['backwards'][:3]:
        add(_f(PROBLEM, 'The system clock jumped back %s at %s' % (_dur(b['jump_s']),
                                                                   _t(b['at_s'])),
               'Message times go backwards, so playback order and time-based tools break. '
               'Typical on boards without a real-time clock (Raspberry Pi) when NTP corrects '
               'the time during a recording. Gaps and silences are not checked in this '
               'recording, because its times are not continuous.',
               'Wait for time sync before recording (timedatectl show -p NTPSynchronized) or '
               'add a battery-backed RTC.'))
    jumped = bool(r['backwards'])    # gaps and silences are artefacts of the jump then
    big = [s for s in r['silences'] if s['duration_s'] >= 2.0 and not s['missing_files']
           and not jumped]
    first = [s for s in big if s['at_s'] < 3]
    for s in first:
        add(_f(INFO, 'Nothing was recorded from %s to %s' % (_t(s['at_s']),
                                                            _t(s['at_s'] + s['duration_s'])),
               'Right after the start: the recorder was probably started before the robot\'s '
               'nodes were publishing.', ''))
    big = [s for s in big if s not in first]
    if big:
        worst = max(big, key=lambda s: s['duration_s'])
        add(_f(WARN, 'Nothing was recorded for %s at %s' % (_dur(worst['duration_s']),
                                                           _t(worst['at_s'])),
               '%s no topic at all was written. The recorder or the whole system stalled: a '
               'slow disk or SD card, CPU or memory pressure, or the system was suspended.'
               % ('In %d stretches (%s)' % (len(big), ', '.join(
                   '%s at %s' % (_dur(s['duration_s']), _t(s['at_s'])) for s in big[:4]))
                  if len(big) > 1 else 'For this stretch'),
               'Record to a fast disk, drop heavy topics, or raise --max-cache-size; check '
               'dmesg for I/O errors.'))

    # --- per topic -------------------------------------------------------------
    tf_static_missing = ('/tf' in topics and topics['/tf']['count'] and
                         not any(f['static'] for f in r['tf']['frames']))
    empty = [t['topic'] for t in r['topics'] if t['count'] == 0 and t['topic'] not in QUIET
             and not (tf_static_missing and t['topic'] == '/tf_static')]
    if empty:
        add(_f(WARN, '%d recorded topic(s) have no messages' % len(empty),
               ', '.join(empty[:8]) + '. The topic existed but nothing arrived: the publisher '
               'was not running, or a QoS mismatch kept the recorder from receiving it.',
               'Check the publisher; for best-effort sensors record with matching QoS '
               '(--qos-profile-overrides-path).', empty))
    future = []
    for t in r['topics']:
        if t['count'] == 0:
            continue
        name = t['topic']
        if t['gaps'] and not jumped:
            g = sorted(t['gaps'], key=lambda g: -g['duration_s'])
            missing = sum(x['missing'] for x in t['gaps'])
            add(_f(WARN, '%s has %d gap%s (longest %s at %s)' % (
                name, len(g), '' if len(g) == 1 else 's', _dur(g[0]['duration_s']),
                _t(g[0]['at_s'])),
                'It normally arrives every %s (%.3g Hz); about %d messages are missing%s.' % (
                    _dur(t['period_s']), t['nominal_hz'], missing,
                    ('; gaps at ' + ', '.join(_t(x['at_s']) for x in g[:5])) if len(g) > 1 else ''),
                'Look at the driver or sensor at those times (USB resets, CPU load, Wi-Fi).',
                [name]))
        t['drops'] = [d for d in t['drops'] if not any(
            _overlap(d['at_s'] - 5, d['duration_s'] + 10, g['at_s'], g['duration_s']) > 0
            for g in t['gaps'])]
        if t['drops'] and not jumped:
            d = max(t['drops'], key=lambda d: d['duration_s'])
            add(_f(INFO, '%s ran slow for %s at %s' % (name, _dur(d['duration_s']),
                                                      _t(d['at_s'])),
                   '%.3g Hz instead of %.3g Hz.' % (d['rate'], t['nominal_hz']), '', [name]))
        if t['periodic'] and dur > 30 and not jumped:
            late = t['first_s']
            early = dur - t['last_s']
            if late > max(5.0, 0.05 * dur):
                add(_f(INFO, '%s started %s after the recording began' % (name, _dur(late)),
                       'The data before %s has no %s.' % (_t(late), name), '', [name]))
            if early > max(5.0, 0.05 * dur):
                add(_f(WARN, '%s stopped %s before the recording ended' % (name, _dur(early)),
                       'Its last message is at %s of %s.' % (_t(t['last_s']), _t(dur)),
                       'The publisher died or the sensor disconnected; check its log.', [name]))
        st = t.get('stamps')
        if st:
            if st.get('sim_time'):
                add(_f(INFO, '%s uses simulation time stamps' % name,
                       'Header stamps start near zero while the recording uses wall-clock '
                       'time. Play it back with --clock and use_sim_time.', '', [name]))
            else:
                if st.get('future'):
                    future.append((name, '%s of %s' % ('{:,}'.format(st['future']),
                                                        '{:,}'.format(t['count'])),
                                   -st['latency_min_s']))
                if st.get('latency_med_s') is not None and st['latency_med_s'] > 0.5:
                    add(_f(WARN, '%s arrives %s after its stamp' % (name,
                                                                   _dur(st['latency_med_s'])),
                           'Median receive time minus header stamp (p99 %s): network or driver '
                           'latency, or clocks out of sync.' % _dur(st['latency_p99_s']), '',
                           [name]))
                if st.get('backwards', 0) >= 3:
                    add(_f(WARN, '%s header stamps go backwards %d times' % (name,
                                                                             st['backwards']),
                           'Out-of-order stamps break interpolation, TF lookups and training '
                           'data alignment.', '', [name]))
                if st.get('frozen_run', 0) >= 10:
                    add(_f(WARN, '%s header stamp stays the same for %d messages' % (
                        name, st['frozen_run'] + 1),
                        'The driver keeps sending the same stamp: stale data or a stuck clock.',
                        '', [name]))
            if st.get('zero'):
                add(_f(WARN, '%s has %d messages with an unset stamp (0)' % (name, st['zero']),
                       'Consumers that use the stamp will treat them as very old.', '', [name]))
        if t['dups'] >= 3 and (st or {}).get('frozen_run', 0) < 10:
            add(_f(WARN, '%s has %d duplicate messages' % (name, t['dups']),
                   'Consecutive messages with the same stamp and content: often two publishers '
                   'on one topic, or a driver republishing.', '', [name]))
    if future:
        add(_f(WARN, '%s %s stamped in the future (up to %s ahead)' % (
            future[0][0] if len(future) == 1 else '%d topics' % len(future),
            'is' if len(future) == 1 else 'are', _dur(max(x[2] for x in future))),
            '%s. Messages were recorded before the time in their header: the clock of the '
            'machine that publishes them is ahead of the recording machine.' % '; '.join(
                '%s: %s messages' % (n, c) for n, c, _ in future[:6]),
            'Sync clocks with chrony or NTP on every machine (chronyc tracking shows the '
            'offset).', [x[0] for x in future]))
    total = sum(t['bytes'] for t in r['topics']) or 1
    for t in r['topics']:
        if t['type'] in HEAVY_RAW and t['bytes'] > 0.5 * total and r['size'] > 200 << 20:
            add(_f(INFO, '%s is %.0f%% of the recording' % (t['topic'], 100 * t['bytes'] / total),
                   'Raw %s at %s.' % (t['type'].split('/')[-1], _size(t['bytes'])),
                   'Record the compressed topic, or record to MCAP with '
                   '--storage-preset-profile zstd_fast.', [t['topic']]))

    # --- TF ------------------------------------------------------------------
    tf = r['tf']
    if tf_static_missing:
        add(_f(WARN, 'No static transforms were recorded',
               '/tf is in the recording but /tf_static is %s. Sensor frames from URDF and '
               'static_transform_publisher will be missing on playback.' % (
                   'empty' if '/tf_static' in topics else 'not'),
               'Record /tf_static too, and start the recording after the static publishers '
               '(they are latched, so rosbag2 still receives them).', ['/tf_static']))
    for f in tf['frames']:
        if len(f['parents']) > 1:
            add(_f(PROBLEM, 'TF frame %s has %d parents: %s' % (
                f['frame'], len(f['parents']), ', '.join(sorted(f['parents']))),
                'Two publishers attach the same child frame to different parents; lookups in '
                'this recording flip between them.',
                'Make exactly one node publish %s.' % f['frame'], ['/tf']))
        if f['gaps'] and f['longest_gap_s'] and f['longest_gap_s'] > 1.0:
            add(_f(WARN, 'Transform to %s has %d gap(s), longest %s' % (
                f['frame'], len(f['gaps']), _dur(f['longest_gap_s'])),
                'Lookups that need this transform fail during the gaps.', '', ['/tf']))
    if len(tf['roots']) > 1:
        add(_f(INFO, 'The TF tree is split into %d trees' % len(tf['roots']),
               'Roots: %s.' % ', '.join(tf['roots'][:6]),
               'Fine if intended; otherwise a transform between them was not recorded.'))
    return _sort(out)


def _sort(out):
    return sorted(out, key=lambda f: RANK[f['level']])


def check_path(path, topic_filter=None, progress=None):
    from .bags import find_bags
    return [check_bag(b, topic_filter, progress) for b in find_bags(path)]

