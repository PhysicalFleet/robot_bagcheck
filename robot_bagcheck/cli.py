# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Command line: robot-bagcheck <bag, file or folder of bags>."""

import argparse
import os
import sys
import time

from . import __version__, report
from .bags import find_bags
from .check import _size, check_bag, PROBLEM, WARN


def _progress(stream):
    state = {'t': 0.0}

    def cb(i, n, src, count=0):
        now = time.time()
        if count and now - state['t'] < 0.2:
            return
        state['t'] = now
        try:
            total = os.path.getsize(src.path)
        except OSError:
            total = 0
        pos = src.position() if count else 0
        pct = (' %3d%%' % (100 * pos / total)) if total and pos else ''
        stream.write('\r\033[Kreading %s%s (%s)%s  {:,} messages'.format(count) % (
            os.path.basename(src.path), (' [%d/%d]' % (i + 1, n)) if n > 1 else '',
            _size(total), pct))
        stream.flush()
    return cb


def main(argv=None):
    ap = argparse.ArgumentParser(
        prog='robot-bagcheck',
        description='Check ROS 2 recordings (rosbag2 MCAP or sqlite3) for cut-off files, gaps, '
                    'dropped rates, clock and stamp problems, and TF errors. No ROS needed.')
    ap.add_argument('path', nargs='+', help='a bag directory, an .mcap/.db3 file, or a folder '
                                            'of recordings')
    ap.add_argument('--html', metavar='FILE', nargs='?', const='',
                    help='also write a self-contained HTML report (default: <bag>.html)')
    ap.add_argument('--json', action='store_true', help='print JSON')
    ap.add_argument('--markdown', action='store_true', help='print Markdown (for issues/chat)')
    ap.add_argument('-t', '--topics', metavar='REGEX', help='only check topics matching REGEX')
    ap.add_argument('-v', '--verbose', action='store_true', help='show TF frames and all notes')
    ap.add_argument('--fail-on', choices=('problem', 'warning', 'never'), default='never',
                    help='exit 1 if anything at this level is found (for CI and scripts)')
    ap.add_argument('--version', action='version', version='robot-bagcheck ' + __version__)
    args = ap.parse_args(argv)
    for stream in (sys.stdout, sys.stderr):    # e.g. a Windows console in cp1252
        try:
            '✔▲█'.encode(stream.encoding or 'ascii')
        except (UnicodeEncodeError, LookupError):
            try:
                stream.reconfigure(errors='replace')
            except AttributeError:
                pass

    bags = []
    for p in args.path:
        found = find_bags(os.path.expanduser(p))
        if not found:
            sys.stderr.write('robot-bagcheck: no recording found at %s\n' % p)
            return 2
        bags.extend(found)
    quiet = args.json or args.markdown
    live = sys.stderr.isatty() and not quiet
    results = []
    for b in bags:
        results.append(check_bag(b, args.topics, _progress(sys.stderr) if live else None))
        if live:
            sys.stderr.write('\r\033[K')
    if args.json:
        print(report.as_json(results))
    elif args.markdown:
        print(report.markdown(results))
    else:
        sys.stdout.write(report.text(results, color=report.use_color(),
                                     verbose=args.verbose) + '\n')
    if args.html is not None:
        out = args.html or (results[0]['bag'].rsplit('.', 1)[0] + '.html' if len(results) == 1
                            else 'bagcheck.html')
        with open(out, 'w', encoding='utf-8') as f:
            f.write(report.html_page(results, __version__))
        sys.stderr.write('HTML report: %s\n' % os.path.abspath(out))
    levels = {f['level'] for r in results for f in r['findings']}
    if args.fail_on == 'problem' and PROBLEM in levels:
        return 1
    if args.fail_on == 'warning' and levels & {PROBLEM, WARN}:
        return 1
    return 0
