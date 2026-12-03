# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Render check results for the terminal, Markdown, JSON or a self-contained HTML page."""

import html
import json
import os
import re
import sys

from .check import _dur, _size, _t, INFO, PROBLEM, WARN

ICONS = {PROBLEM: '✖', WARN: '▲', INFO: '●', 'ok': '✔'}
COLORS = {PROBLEM: '31', WARN: '33', INFO: '36', 'ok': '32', 'dim': '2', 'bold': '1'}


def _color(enabled):
    def c(text, style):
        return '\033[%sm%s\033[0m' % (COLORS[style], text) if enabled else text
    return c


def use_color(stream=sys.stdout):
    return stream.isatty() and not os.environ.get('NO_COLOR') and os.environ.get('TERM') != 'dumb'


def _rate(t):
    if t.get('nominal_hz') and t['periodic']:
        hz, pre = t['nominal_hz'], ''
    elif t.get('avg_hz'):
        hz, pre = t['avg_hz'], '~'
    else:
        return '-'
    return (pre + '%.3g Hz' % hz) if hz >= 0.1 else (pre + 'every %s' % _dur(1 / hz))


def _strip(t, dur, width=40):
    """Message density over the recording as block characters; gaps show as a low bar."""
    bins = t['bins']
    if not any(bins):
        return ' ' * width
    k = max(1, len(bins) // width)
    cells = [sum(bins[i:i + k]) for i in range(0, len(bins), k)][:width]
    nz = sorted(x for x in cells if x)
    ref = nz[len(nz) // 2] or 1
    gapped = set()
    for g in t['gaps']:
        if dur:
            a = int(width * g['at_s'] / dur)
            b = int(width * (g['at_s'] + g['duration_s']) / dur)
            gapped.update(range(max(0, a), min(width, b + 1)))
    out = []
    for i, x in enumerate(cells):
        r = x / ref
        out.append(' ' if x == 0 else '▁' if r < 0.25 or i in gapped else
                   '▄' if r < 0.6 else '█')
    return ''.join(out)


def _topic_flags(t, findings):
    levels = [f['level'] for f in findings if t['topic'] in f['topics']]
    if PROBLEM in levels:
        return PROBLEM
    if WARN in levels:
        return WARN
    return None


def summary_line(r):
    bits = [_dur(r['duration_s']) if r['duration_s'] else 'no duration', _size(r['size']),
            '/'.join(r['storage']) + (' (%s)' % ', '.join(c for c in r['compression']
                                                           if c != 'none')
                                      if any(c != 'none' for c in r['compression']) else ''),
            '%d file%s' % (len(r['files']), '' if len(r['files']) == 1 else 's'),
            '{:,} messages'.format(r['messages'])]
    if r['start_iso']:
        bits.append('started ' + r['start_iso'])
    return '  ·  '.join(bits)


def verdict(r):
    lv = {f['level'] for f in r['findings']}
    if PROBLEM in lv:
        return PROBLEM, 'Problems found'
    if WARN in lv:
        return WARN, 'Usable, with warnings'
    return 'ok', 'Looks healthy'


def text(results, color=False, verbose=False, width=None):
    c = _color(color)
    out = []
    for r in results:
        lvl, word = verdict(r)
        out.append(c(r['bag'], 'bold') + c('  ·  ' + summary_line(r), 'dim'))
        out.append(c('%s %s' % (ICONS[lvl], word), lvl) + c('  ·  health %d/100' % r['score'],
                                                          'dim'))
        out.append('')
        topics = r['topics']
        if topics:
            nw = min(42, max(len(t['topic']) for t in topics))
            tw = min(34, max(len(t['type']) for t in topics))
            out.append(c('%-*s  %-*s %9s %13s %9s  %s' % (
                nw, 'TOPIC', tw, 'TYPE', 'MSGS', 'RATE', 'SIZE',
                '|' + 'timeline'.center(40) + '|'), 'dim'))
            for t in topics:
                flag = _topic_flags(t, r['findings'])
                name = t['topic'] if len(t['topic']) <= nw else '…' + t['topic'][-(nw - 1):]
                typ = t['type'] if len(t['type']) <= tw else '…' + t['type'][-(tw - 1):]
                strip = _strip(t, r['duration_s'])
                line = '%-*s  %s %9s %13s %9s  %s' % (
                    nw, name, c('%-*s' % (tw, typ), 'dim'), '{:,}'.format(t['count']),
                    _rate(t), _size(t['bytes']), c('|', 'dim') + strip + c('|', 'dim'))
                if flag:
                    line += ' ' + c(ICONS[flag], flag)
                out.append(line)
            if r['duration_s']:
                out.append(c('%-*s  %*s  %-20s%20s' % (nw, '', tw + 33, '', '0:00',
                                                       _t(r['duration_s'])), 'dim'))
            out.append('')
        if r['tf']['frames'] and verbose:
            out.append(c('TF', 'bold'))
            for f in r['tf']['frames']:
                out.append('  %-28s <- %-20s %s%s' % (
                    f['frame'], ', '.join(f['parents']), 'static' if f['static'] else '',
                    ('%.3g Hz' % f['hz']) if f['hz'] else ''))
            out.append('')
        if r['findings']:
            out.append(c('FINDINGS', 'bold'))
            for f in r['findings']:
                if f['level'] == INFO and not verbose and len(r['findings']) > 12:
                    continue
                out.append(c(ICONS[f['level']], f['level']) + ' ' + f['title'])
                if f['detail']:
                    out.append('    ' + f['detail'])
                if f['fix']:
                    out.append('    ' + c('fix: ', 'dim') + f['fix'])
        else:
            out.append(c('✔ No problems found: every file ended cleanly, no gaps, stamps and TF '
                         'look sane.', 'ok'))
        out.append('')
    if len(results) > 1:
        out.append(c('SUMMARY  ·  %d recordings' % len(results), 'bold'))
        for r in results:
            lvl, word = verdict(r)
            out.append('%s %-40s %3d/100  %s' % (c(ICONS[lvl], lvl), r['bag'][:40], r['score'],
                                                summary_line(r)))
        out.append('')
    return '\n'.join(out)


def markdown(results):
    out = []
    for r in results:
        lvl, word = verdict(r)
        out.append('### %s `%s`: %s (health %d/100)' % (ICONS[lvl], r['bag'], word, r['score']))
        out.append('')
        out.append(summary_line(r))
        out.append('')
        if r['topics']:
            out.append('| Topic | Type | Messages | Rate | Size |')
            out.append('|---|---|---:|---:|---:|')
            for t in r['topics']:
                out.append('| `%s` | %s | %s | %s | %s |' % (
                    t['topic'], t['type'], '{:,}'.format(t['count']), _rate(t),
                    _size(t['bytes'])))
            out.append('')
        for f in r['findings']:
            out.append('- %s **%s**%s%s' % (ICONS[f['level']], f['title'],
                                            ('<br>' + f['detail']) if f['detail'] else '',
                                            ('<br>fix: `%s`' % f['fix']) if f['fix'] else ''))
        out.append('')
    out.append('<sub>Checked with [robot-bagcheck](https://github.com/PhysicalFleet/'
               'robot_bagcheck)</sub>')
    return '\n'.join(out)


def as_json(results):
    return json.dumps({'recordings': results}, indent=2, default=str)


# ------------------------------------------------------------------ HTML ---

_CSS = """
:root{--bg:#fff;--fg:#1d2329;--dim:#6b7580;--line:#e5e8eb;--card:#f7f8f9;--bar:#3d7bd9;
--gap:#d64545;--warn:#c98a00;--info:#2f8fa8;--ok:#2e9b5e}
@media (prefers-color-scheme:dark){:root{--bg:#14171a;--fg:#e4e7ea;--dim:#8c96a0;
--line:#2a3036;--card:#1b1f23;--bar:#5b9bf0;--gap:#f06464;--warn:#e6a817;--info:#4fb3cc;
--ok:#46c27e}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);
font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif}
main{max-width:1180px;margin:0 auto;padding:24px 16px 64px}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:28px 0 10px}
.meta{color:var(--dim);font-size:13px}.verdict{display:inline-flex;gap:8px;align-items:center;
margin:12px 0 4px;font-weight:600}.score{color:var(--dim);font-weight:400}
.problem{color:var(--gap)}.warning{color:var(--warn)}.info{color:var(--info)}.ok{color:var(--ok)}
.bag{border-top:1px solid var(--line);padding-top:20px;margin-top:28px}
.bag:first-of-type{border-top:0;margin-top:0}
.f{background:var(--card);border-radius:8px;padding:10px 14px;margin:8px 0;
border-left:3px solid var(--dim)}.f.problem{border-color:var(--gap)}
.f.warning{border-color:var(--warn)}.f.info{border-color:var(--info)}
.f b{color:var(--fg)}.f p{margin:4px 0 0;color:var(--dim)}
code{font:12px ui-monospace,SFMono-Regular,Menlo,monospace;background:var(--card);
padding:1px 4px;border-radius:4px}.f code{background:var(--bg)}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;min-width:760px}
th,td{text-align:left;padding:5px 8px;border-bottom:1px solid var(--line);white-space:nowrap}
th{font-size:12px;color:var(--dim);font-weight:500}td.n{text-align:right;
font-variant-numeric:tabular-nums}td.tl{width:44%;min-width:260px}
td.ty{color:var(--dim);font-size:12px}svg.tl{width:100%;height:18px;display:block}
.tl rect.b{fill:var(--bar)}.tl rect.g{fill:var(--gap);opacity:.35}
.axis{display:flex;justify-content:space-between;color:var(--dim);font-size:11px}
footer{margin-top:40px;color:var(--dim);font-size:12px}a{color:var(--bar)}
"""


def _md(text):
    """Escape for HTML and turn `code` spans into <code>."""
    return re.sub(r'`([^`]+)`', r'<code>\1</code>', html.escape(text))


def _svg_timeline(t, dur):
    bins = t['bins']
    n = len(bins)
    nz = sorted(x for x in bins if x)
    ref = max(nz[len(nz) // 2] if nz else 1, 1)
    parts = []
    for i, x in enumerate(bins):
        if x:
            h = max(2.0, min(18.0, 18.0 * x / max(ref * 1.25, 1)))
            parts.append('<rect class="b" x="%d" y="%.1f" width="1" height="%.1f"/>' % (
                i, 18 - h, h))
    for g in t['gaps']:
        if dur:
            x0 = n * g['at_s'] / dur
            w = max(0.6, n * g['duration_s'] / dur)
            parts.append('<rect class="g" x="%.2f" y="0" width="%.2f" height="18"><title>gap '
                         '%s at %s</title></rect>' % (x0, w, _dur(g['duration_s']),
                                                     _t(g['at_s'])))
    return ('<svg class="tl" viewBox="0 0 %d 18" preserveAspectRatio="none">%s</svg>'
            % (n, ''.join(parts)))


def html_page(results, version=''):
    e = html.escape
    body = []
    for r in results:
        lvl, word = verdict(r)
        b = ['<section class="bag"><h1>%s</h1><div class="meta">%s</div>' % (
            e(r['bag']), e(summary_line(r))),
            '<div class="verdict %s">%s %s <span class="score">health %d/100</span></div>' % (
                lvl, ICONS[lvl], e(word), r['score'])]
        if r['findings']:
            b.append('<h2>Findings</h2>')
            for f in r['findings']:
                b.append('<div class="f %s"><b>%s %s</b>%s%s</div>' % (
                    f['level'], ICONS[f['level']], _md(f['title']),
                    ('<p>%s</p>' % _md(f['detail'])) if f['detail'] else '',
                    ('<p>fix: %s</p>' % (_md(f['fix']) if '`' in f['fix'] else
                                         '<code>%s</code>' % e(f['fix'])))
                    if f['fix'] else ''))
        if r['topics']:
            b.append('<h2>Topics</h2><div class="scroll"><table><tr><th>Topic</th><th>Type</th>'
                     '<th>Messages</th><th>Rate</th><th>Size</th><th>Timeline</th></tr>')
            for t in r['topics']:
                flag = _topic_flags(t, r['findings'])
                b.append('<tr><td>%s%s</td><td class="ty">%s</td><td class="n">%s</td>'
                         '<td class="n">%s</td><td class="n">%s</td><td class="tl">%s</td></tr>'
                         % (e(t['topic']), (' <span class="%s">%s</span>' % (flag, ICONS[flag]))
                            if flag else '', e(t['type']), '{:,}'.format(t['count']),
                            e(_rate(t)), e(_size(t['bytes'])),
                            _svg_timeline(t, r['duration_s'])))
            b.append('<tr><td colspan="5"></td><td><div class="axis"><span>0:00</span><span>%s'
                     '</span><span>%s</span></div></td></tr></table></div>' % (
                         _t(r['duration_s'] / 2), _t(r['duration_s'])))
        if r['tf']['frames']:
            b.append('<h2>TF frames</h2><div class="scroll"><table><tr><th>Frame</th>'
                     '<th>Parent</th><th>Kind</th><th>Rate</th></tr>')
            for f in r['tf']['frames']:
                b.append('<tr><td>%s</td><td>%s</td><td>%s</td><td class="n">%s</td></tr>' % (
                    e(f['frame']), e(', '.join(f['parents'])),
                    'static' if f['static'] and not f['dynamic'] else
                    'static + dynamic' if f['static'] else 'dynamic',
                    ('%.3g Hz' % f['hz']) if f['hz'] else ''))
            b.append('</table></div>')
        b.append('<h2>Files</h2><div class="scroll"><table><tr><th>File</th><th>Format</th>'
                 '<th>Messages</th><th>Ended</th></tr>')
        for f in r['files']:
            b.append('<tr><td>%s</td><td>%s</td><td class="n">%s</td><td>%s</td></tr>' % (
                e(f['path']), e(f['kind']), '{:,}'.format(f['messages']),
                e({'footer': 'cleanly', 'complete': 'cleanly', 'truncated': 'cut off',
                   'data_end': 'cleanly (no footer)'}.get(f['ended'], f['ended'] or '?'))))
        b.append('</table></div></section>')
        body.append(''.join(b))
    title = results[0]['bag'] if len(results) == 1 else '%d recordings' % len(results)
    return ('<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" '
            'content="width=device-width,initial-scale=1"><title>Bag check: %s</title>'
            '<style>%s</style></head><body><main>%s<footer>Generated by <a href="https://'
            'github.com/PhysicalFleet/robot_bagcheck">robot-bagcheck</a> %s</footer></main>'
            '</body></html>' % (e(title), _CSS, ''.join(body), e(version)))
