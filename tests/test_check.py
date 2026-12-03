# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
import json
import os
import subprocess
import sys

import pytest

from bagmaker import healthy, NS, T0, TOPICS, write_db3, write_mcap, write_metadata
from robot_bagcheck import report
from robot_bagcheck.bags import find_bags
from robot_bagcheck.check import check_bag, check_path
from robot_bagcheck.mcap import McapReader

HEADER = b'std_msgs/Header header\n'
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def one(path):
    (r,) = check_path(str(path))
    return r


def titles(r, level=None):
    return [f['title'] for f in r['findings'] if level is None or f['level'] == level]


def test_healthy_mcap_has_no_findings(tmp_path):
    p = write_mcap(tmp_path / 'ok.mcap', TOPICS, healthy())
    r = one(p)
    assert r['findings'] == [], r['findings']
    assert r['score'] == 100
    imu = {t['topic']: t for t in r['topics']}['/imu']
    assert imu['count'] == 1500
    assert imu['periodic'] and abs(imu['nominal_hz'] - 50) < 0.5
    assert imu['header'] and abs(imu['stamps']['latency_med_s'] - 0.002) < 1e-3
    frames = {f['frame']: f for f in r['tf']['frames']}
    assert frames['base_link']['parents'] == {'odom': 750}
    assert frames['imu_link']['static']


def test_chunked_and_sqlite_read_the_same(tmp_path):
    msgs = healthy(seconds=5)
    a = one(write_mcap(tmp_path / 'a.mcap', TOPICS, msgs, chunked=True))
    b = one(write_db3(str(tmp_path / 'b.db3'), TOPICS, msgs))
    assert a['messages'] == b['messages'] == len(msgs)
    assert [t['count'] for t in a['topics']] == [t['count'] for t in b['topics']]
    assert a['findings'] == b['findings'] == []


def test_zstd_chunks(tmp_path):
    pytest.importorskip('zstandard')
    r = one(write_mcap(tmp_path / 'z.mcap', TOPICS, healthy(seconds=5), chunked=True,
                       compression='zstd'))
    assert r['compression'] == ['zstd'] and r['messages'] > 0 and r['findings'] == []


def test_truncated_file_keeps_every_complete_message(tmp_path):
    msgs = healthy(seconds=5)
    p = write_mcap(tmp_path / 'cut.mcap', TOPICS, msgs, end='cut')
    rd = McapReader(str(p))
    n = sum(1 for _ in rd.messages())
    assert rd.ended == 'truncated' and n == len(msgs) - 1
    r = one(p)
    assert any('is cut off' in t for t in titles(r, 'warning'))


def test_gap_is_found_with_its_time(tmp_path):
    r = one(write_mcap(tmp_path / 'g.mcap', TOPICS, healthy(skip=lambda s: 10 <= s < 13)))
    imu = {t['topic']: t for t in r['topics']}['/imu']
    (gap,) = imu['gaps']
    assert abs(gap['at_s'] - 10) < 0.1 and abs(gap['duration_s'] - 3) < 0.1
    assert any(t.startswith('/imu has 1 gap') for t in titles(r))
    assert any('Transform to base_link' in t for t in titles(r))


def test_stalled_recorder_is_one_finding_not_one_per_topic(tmp_path):
    msgs = [m for m in healthy() if not (T0 + 10 * NS < m[1] < T0 + 14 * NS)]
    r = one(write_mcap(tmp_path / 's.mcap', TOPICS, msgs))
    t = titles(r)
    assert any(x.startswith('Nothing was recorded for 4.0 s at 0:10') for x in t), t
    assert not any('has 1 gap' in x for x in t), t


def test_clock_ahead_frozen_and_backwards_stamps(tmp_path):
    ahead = one(write_mcap(tmp_path / 'a.mcap', TOPICS, healthy(stamp=lambda t: t + 2 * NS)))
    assert any('stamped in the future' in t for t in titles(ahead))

    frozen = one(write_mcap(tmp_path / 'f.mcap', TOPICS,
                            healthy(stamp=lambda t: T0 if t < T0 + 2 * NS else t)))
    assert any('stays the same' in t for t in titles(frozen))

    sim = one(write_mcap(tmp_path / 's.mcap', TOPICS, healthy(stamp=lambda t: t - T0)))
    assert any('simulation time' in t for t in titles(sim, 'info'))
    assert not any('future' in t or 'arrives' in t for t in titles(sim))


def test_tf_two_parents_and_missing_static(tmp_path):
    r = one(write_mcap(tmp_path / 't.mcap', TOPICS,
                       healthy(tf_parents=('odom', 'map'), static=False)))
    assert 'TF frame base_link has 2 parents: map, odom' in titles(r, 'problem')
    assert 'No static transforms were recorded' in titles(r, 'warning')


def test_system_clock_jump_back(tmp_path):
    msgs = healthy(seconds=40)
    msgs = [(n, t - 60 * NS if t > T0 + 5 * NS else t, d) for n, t, d in msgs]
    r = one(write_mcap(tmp_path / 'j.mcap', TOPICS, msgs))
    assert 'The system clock jumped back 60.0 s at 0:05' in titles(r, 'problem')
    assert 59 < r['duration_s'] < 61          # earliest to latest message
    imu = {t['topic']: t for t in r['topics']}['/imu']
    assert imu['hz'] < 100
    assert not any(t.startswith('Nothing was recorded') for t in titles(r))


def test_jazzy_metadata_counts():
    from robot_bagcheck.bags import read_metadata
    m = read_metadata(os.path.join(ROOT, 'tests', 'fixtures', 'jazzy_metadata.yaml'))
    assert m['counts']['/imu'] == 1453 and m['counts']['/never'] == 0
    assert m['message_count'] == 3144 and m['files'] == ['clean_mcap_0.mcap']


def test_empty_db3_is_reported_as_empty(tmp_path):
    (tmp_path / 'x.db3').write_bytes(b'')
    r = one(tmp_path / 'x.db3')
    assert titles(r) == ['x.db3 is empty (0 bytes)']


def test_split_directory_with_full_disk(tmp_path):
    bag = tmp_path / 'run'
    bag.mkdir()
    msgs = healthy(seconds=30)
    third = len(msgs) // 3
    write_mcap(bag / 'run_0.mcap', TOPICS, msgs[:third])
    write_mcap(bag / 'run_1.mcap', TOPICS, msgs[third:2 * third])
    write_mcap(bag / 'run_2.mcap', TOPICS, msgs[2 * third:], end='cut')
    (bag / 'run_3.mcap').write_bytes(b'')
    (bag / 'run_4.mcap').write_bytes(b'')
    r = one(bag)
    assert [f['path'] for f in r['files']] == ['run_%d.mcap' % i for i in range(5)]
    top = r['findings'][0]
    assert top['level'] == 'problem' and 'the 2 file(s) after it are empty' in top['title']
    assert 'full disk' in top['detail']
    assert 'metadata.yaml is missing' in titles(r)
    assert r['messages'] == len(msgs) - 1


def test_missing_split_files(tmp_path):
    bag = tmp_path / 'run'
    bag.mkdir()
    msgs = healthy(seconds=30)
    write_mcap(bag / 'run_0.mcap', TOPICS, msgs[:500])
    write_mcap(bag / 'run_3.mcap', TOPICS, msgs[-500:])
    r = one(bag)
    assert '2 split file(s) are missing from the directory' in titles(r, 'problem')
    assert not any(t.startswith('Nothing was recorded') for t in titles(r))

    write_metadata(str(bag), ['run_0.mcap', 'run_1.mcap', 'run_2.mcap', 'run_3.mcap'],
                   {'/imu': 1500})
    r = one(bag)
    assert '2 split file(s) listed in metadata.yaml are missing' in titles(r, 'problem')
    assert 'Fewer messages on disk than metadata.yaml says' in titles(r)


def test_empty_topic_and_infrastructure_topics(tmp_path):
    topics = dict(TOPICS, **{'/camera': ('sensor_msgs/msg/Image', HEADER),
                             '/parameter_events': ('rcl_interfaces/msg/ParameterEvent', b'')})
    r = one(write_mcap(tmp_path / 'e.mcap', topics, healthy(seconds=5)))
    assert titles(r) == ['1 recorded topic(s) have no messages']
    assert r['findings'][0]['topics'] == ['/camera']


def test_not_a_bag(tmp_path):
    p = tmp_path / 'x.mcap'
    p.write_bytes(b'hello world, not mcap')
    r = one(p)
    assert r['findings'][0]['level'] == 'problem'
    assert 'could not be read' in r['findings'][0]['title']


def test_find_bags_in_a_folder_of_recordings(tmp_path):
    for name in ('a', 'b'):
        d = tmp_path / name
        d.mkdir()
        write_mcap(d / (name + '_0.mcap'), TOPICS, healthy(seconds=2))
    write_db3(str(tmp_path / 'c.db3'), TOPICS, healthy(seconds=2))
    (tmp_path / 'notes').mkdir()
    assert [b.name for b in find_bags(str(tmp_path))] == ['a', 'b', 'c.db3']


def test_reports_render(tmp_path):
    msgs = [m for m in healthy() if not (T0 + 10 * NS < m[1] < T0 + 14 * NS)]
    rs = [check_bag(b) for b in find_bags(str(write_mcap(tmp_path / 's.mcap', TOPICS, msgs)))]
    txt = report.text(rs, color=False)
    assert 'FINDINGS' in txt and '/imu' in txt
    md = report.markdown(rs)
    assert '| `/imu` |' in md
    page = report.html_page(rs, '0.1.0')
    assert page.startswith('<!doctype html>') and '<svg' in page and 'http' not in page.split(
        '<footer>')[0]
    assert json.loads(report.as_json(rs))['recordings'][0]['bag'] == 's.mcap'


def test_cli_exit_codes_and_html(tmp_path):
    good = write_mcap(tmp_path / 'good.mcap', TOPICS, healthy(seconds=5))
    bad = write_mcap(tmp_path / 'bad.mcap', TOPICS,
                     healthy(seconds=5, tf_parents=('odom', 'map')))
    run = [sys.executable, '-m', 'robot_bagcheck']
    ok = subprocess.run(run + [str(good), '--fail-on', 'warning'], cwd=ROOT,
                        capture_output=True, text=True)
    assert ok.returncode == 0, ok.stdout + ok.stderr
    assert 'Looks healthy' in ok.stdout
    html = tmp_path / 'r.html'
    fail = subprocess.run(run + [str(bad), '--fail-on', 'problem', '--html', str(html)],
                          cwd=ROOT, capture_output=True, text=True)
    assert fail.returncode == 1 and html.exists()
    j = subprocess.run(run + [str(bad), '--json'], cwd=ROOT, capture_output=True, text=True)
    assert json.loads(j.stdout)['recordings'][0]['findings']
    missing = subprocess.run(run + [str(tmp_path / 'nope')], cwd=ROOT, capture_output=True,
                             text=True)
    assert missing.returncode == 2


def test_zstd_without_the_package_says_what_to_install(tmp_path, monkeypatch):
    pytest.importorskip('zstandard')
    p = write_mcap(tmp_path / 'z.mcap', TOPICS, healthy(seconds=2), chunked=True,
                   compression='zstd')
    monkeypatch.setitem(sys.modules, 'zstandard', None)
    monkeypatch.setitem(sys.modules, 'compression', None)
    r = one(p)
    assert titles(r) == ['This recording is zstd-compressed: install zstandard to read it']
