# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
capture_sonar.py: pings saved from the sonars of a running Gazebo.

The boat of worlds/survey_boat.sdf sits still at (-6, 0) heading east, its
imaging sonar looking ahead at the wreck to port and the block to
starboard. The world starts paused, so the capture of a numbered ping is
waiting before that ping is sent; the other captures take whatever ping
comes, and are checked for what holds of any ping. Needs a GPU, or a
software renderer.
"""

from collections import namedtuple
import json
import math
import re
import shutil

from conftest import (has_subscriber, poll_until, read_png, resume, run_example, start_example,
                      start_server)
import numpy as np
import pytest

WORLD = 'survey'
FAN = '/boat/sonar_forward/image'
SIDESCAN = '/boat/sidescan/port/image'
# The fan: the ECHO's 256 beams, 256 samples to 15 m, ten pings a second.
BEAMS, SAMPLES, RATE = 256, 256, 10
# The imaging sonar in the world: 0.4 m ahead of the boat, 0.08 m down.
SONAR = np.array([-6.0 + 0.4, 0.0, -0.08])
# The corner of each target nearest the sonar, on its top.
WRECK_CORNER = np.array([-1.0, 2.5, -3.0])
BLOCK_CORNER = np.array([-0.5, -6.5, -3.0])

Running = namedtuple('Running', 'env out numbered')


@pytest.fixture(scope='module')
def server(request, tmp_path_factory):
    """
    Capture ping 3 with its labels from a paused world, then let it run.

    Ping k is sent at k / 10 s of sim time, so on a world paused at zero
    ping 3 is still to come; the capture is started, seen to subscribe and
    seen to wait, before the world resumes.
    """
    env = start_server(request, tmp_path_factory, 'survey_boat.sdf', [FAN, SIDESCAN],
                       paused=True)
    out = tmp_path_factory.mktemp('captures')
    capture = start_example('capture_sonar.py', FAN, out, '--name', 'fan', '--labels',
                            '--ping', 3, env=env)
    try:
        # The labels are the last topic it subscribes to.
        poll_until(lambda: has_subscriber(env, FAN + '/labels'), 30,
                   'the capture never subscribed to the sonar')
        assert capture.poll() is None, 'the capture ended before any ping was sent'
        resume(env, WORLD)
        stdout, stderr = capture.communicate(timeout=60)
    finally:
        if capture.poll() is None:
            capture.kill()
    assert capture.returncode == 0, stderr
    return Running(env, out, stdout)


def load(out, name):
    """Return a capture's .json as a dict."""
    return json.loads((out / f'gz_sonar_{name}.json').read_text())


def test_a_numbered_ping_is_saved_with_its_labels(server):
    """--ping 3 --labels saves ping 3: the frame, one label per beam and sample, and the names."""
    stem = server.out / 'gz_sonar_fan'
    assert server.numbered == f'{stem}.npy: ping 3, {BEAMS} x {SAMPLES}, with labels\n'
    meta = load(server.out, 'fan')
    assert meta['kind'] == 'imaging'
    assert meta['ping'] == 3
    assert meta['stamp'] == pytest.approx(3 / RATE)
    frame = np.load(f'{stem}_u8.npy')
    assert frame.shape == (BEAMS, SAMPLES) and frame.dtype == np.uint8
    as_float = np.load(f'{stem}.npy')
    assert as_float.dtype == np.float32 and (as_float == frame).all()
    azimuths, ranges = np.degrees(meta['azimuths']), np.array(meta['ranges'])
    assert azimuths.shape == (BEAMS,) and (np.diff(azimuths) > 0).all()
    assert ranges.shape == (SAMPLES,) and 0.2 < ranges[0] < ranges[-1] < 15

    ids = np.load(f'{stem}_labels.npy')
    assert ids.shape == (BEAMS, SAMPLES) and ids.dtype == np.uint8
    names = meta['label_names']
    assert names[0] == '' and ids.max() < len(names)
    for model in ('seabed', 'wreck', 'block'):
        assert f'{WORLD}::{model}' in names
    # Each target is labeled where the world has it: from its nearest
    # corner out, the wreck to port (positive azimuths) and the block to
    # starboard.
    for model, corner, side in (('wreck', WRECK_CORNER, 1), ('block', BLOCK_CORNER, -1)):
        beams, samples = np.nonzero(ids == names.index(f'{WORLD}::{model}'))
        assert len(beams) > 100, model
        assert ranges[samples].min() == pytest.approx(np.linalg.norm(corner - SONAR),
                                                      abs=0.15), model
        bearing = math.degrees(math.atan2(corner[1], corner[0] - SONAR[0]))
        assert np.median(azimuths[beams]) == pytest.approx(bearing, abs=8), model
        assert side * np.median(azimuths[beams]) > 0, model
    # No label, no echo to speak of.
    assert frame[ids == 0].mean() < 2 < frame[ids != 0].mean()


def test_the_default_keeps_the_first_ping_received(server, tmp_path):
    """Without options: one ping named capture, no labels, in a directory made for it."""
    out = tmp_path / 'made' / 'here'
    printed = run_example('capture_sonar.py', FAN, out, env=server.env).stdout
    found = re.fullmatch(rf'{re.escape(str(out))}/gz_sonar_capture\.npy: ping (\d+), '
                         rf'{BEAMS} x {SAMPLES}\n', printed)
    assert found, printed
    meta = load(out, 'capture')
    assert meta['ping'] == int(found.group(1)) > 3
    assert meta['stamp'] == pytest.approx(meta['ping'] / RATE)
    assert 'label_names' not in meta
    assert sorted(p.name for p in out.iterdir()) == [
        'gz_sonar_capture.json', 'gz_sonar_capture.npy', 'gz_sonar_capture_u8.npy']
    assert np.load(out / 'gz_sonar_capture_u8.npy').any()


def test_count_keeps_a_later_ping_with_its_own_labels(server, tmp_path):
    """--count 3 --labels saves the third ping received, with the labels of that ping."""
    printed = run_example('capture_sonar.py', FAN, tmp_path, '--name', 'third', '--count', 3,
                          '--labels', env=server.env).stdout
    assert printed.endswith(f'{BEAMS} x {SAMPLES}, with labels\n')
    meta = load(tmp_path, 'third')
    assert f'ping {meta["ping"]},' in printed
    assert meta['stamp'] == pytest.approx(meta['ping'] / RATE)
    # The boat has not moved: the labels are those of ping 3 but for the
    # few cells where speckle tips the balance between two objects.
    ids = np.load(tmp_path / 'gz_sonar_third_labels.npy')
    assert meta['label_names'] == load(server.out, 'fan')['label_names']
    assert (ids == np.load(server.out / 'gz_sonar_fan_labels.npy')).mean() > 0.9


def test_a_sidescan_line_is_saved_in_decibels(server, tmp_path):
    """A sidescan side gives one beam of float levels in dB, dark before the seabed."""
    printed = run_example('capture_sonar.py', SIDESCAN, tmp_path, '--name', 'line',
                          env=server.env).stdout
    assert re.fullmatch(rf'{re.escape(str(tmp_path))}/gz_sonar_line\.npy: ping \d+, 1 x 300\n',
                        printed), printed
    meta = load(tmp_path, 'line')
    assert meta['kind'] == 'sidescan_line'
    assert meta['azimuths'] == [0.0]
    line = np.load(tmp_path / 'gz_sonar_line.npy')
    assert line.shape == (1, 300) and line.dtype == np.float32
    assert not (tmp_path / 'gz_sonar_line_u8.npy').exists()
    ranges = np.array(meta['ranges'])
    assert ranges.shape == (300,) and 1 < ranges[0] < ranges[-1] < 15
    # The seabed is 3.92 m under the sidescan.
    assert line[0, ranges < 3.5].max() < np.median(line[0, ranges > 5]) - 30


def test_no_wanted_ping_in_time_is_an_error(server, tmp_path):
    """A silent topic, or a ping number already gone, ends with 1 and says what was received."""
    out = run_example('capture_sonar.py', '/boat/nothing/image', tmp_path, '--timeout', 1,
                      check=False, env=server.env)
    assert out.returncode == 1
    assert 'no wanted ping on /boat/nothing/image in 1.0 s (0 received)\n' in out.stderr
    # Ping 1 was sent before the first test; how many later ones arrive in
    # a second depends on the machine.
    out = run_example('capture_sonar.py', FAN, tmp_path, '--ping', 1, '--timeout', 1,
                      check=False, env=server.env)
    assert out.returncode == 1
    assert re.search(rf'no wanted ping on {FAN} in 1\.0 s \(\d+ received\)\n', out.stderr), \
        out.stderr
    assert not list(tmp_path.iterdir())


def test_a_bad_command_line_is_refused(server, tmp_path):
    """A name that is no topic, or --count with --ping, stops before anything is saved."""
    out = run_example('capture_sonar.py', '/bad topic', tmp_path, check=False, env=server.env)
    assert out.returncode == 1
    assert 'cannot subscribe to /bad topic\n' in out.stderr
    out = run_example('capture_sonar.py', FAN, tmp_path, '--count', 2, '--ping', 9,
                      check=False, env=server.env)
    assert out.returncode == 2
    assert 'not allowed with argument' in out.stderr
    assert not list(tmp_path.iterdir())


def test_draw_ping_draws_a_capture_and_its_labels(server, tmp_path):
    """The recipe's last step: the saved ping as a fan, and the fan beside its labels."""
    out = tmp_path / 'pings'
    shutil.copytree(server.out, out)
    assert run_example('draw_ping.py', out).stdout.splitlines() == [
        str(out / 'gz_sonar_fan_labels.png'), str(out / 'gz_sonar_fan.png')]
    assert read_png(out / 'gz_sonar_fan.png').shape[:2] == (540, 840)
    picture = read_png(out / 'gz_sonar_fan_labels.png')
    assert picture.shape[:2] == (504, 1440)
    assert picture[:, :720, :3].std() > 0.05 and picture[:, 720:, :3].std() > 0.05
