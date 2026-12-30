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
Map a shipwreck, at a reduced size: the survey examples end to end.

The recipe of docs/tutorials/sensors/sonar-profiling.md on worlds/survey_boat.sdf:
record_survey.py records while survey_lawnmower.py drives two lines, 10 m
long and 3 m apart; the recording is stopped as with Ctrl-C, and
sidescan_mosaic.py, soundings_cloud.py and compare_wreck.py make and score
the maps. The second line passes over a box, the wreck; a block lies 7 m
south of the first. What the sonars return varies a little from run to run
with the boat's exact track, so the maps are checked against the world's
geometry, with room for that. Needs a GPU, or a software renderer.
"""

from collections import namedtuple
import math
import re
import signal

from conftest import (has_subscriber, poll_until, read_png, run_example, start_example,
                      start_server, stop_process_group, write_box_glb)
from gz.msgs.double_pb2 import Double
from gz.transport import Node
import numpy as np
import pytest

WORLD = 'survey'
PORT = '/boat/sidescan/port/image'
STBD = '/boat/sidescan/stbd/image'
PROFILER = '/boat/profiler/detections'
POSES = f'/world/{WORLD}/dynamic_pose/info'
# The world: the seabed's height, the wreck's pose (a box 2 x 1 x 1 m), and
# the sonars' rate.
SEABED = -4.0
WRECK = (0, 3, -3.5, 0, 0, 0)
RATE = 10

Survey = namedtuple('Survey', 'env out lawnmower recorder commands')


@pytest.fixture(scope='module')
def survey(request, tmp_path_factory):
    """
    Record a survey of two lines; return what each example printed.

    The recorder is started first and seen to subscribe, then the boat is
    driven, then the recorder is interrupted. The propeller commands the
    lawnmower publishes are collected here as well, in `commands`.
    """
    env = start_server(request, tmp_path_factory, 'survey_boat.sdf',
                       [PORT, STBD, PROFILER, POSES])
    out = tmp_path_factory.mktemp('survey')
    recorder = start_example('record_survey.py', WORLD, out / 'survey.npz', 600,
                             '--model', 'boat', '--sidescan', PORT, STBD,
                             '--profiler', PROFILER, env=env)
    request.addfinalizer(lambda: recorder.poll() is None and stop_process_group(recorder))
    # The poses are the last topic it subscribes to.
    poll_until(lambda: has_subscriber(env, POSES), 30, 'the recorder never subscribed')

    commands = {'port': [], 'stbd': []}
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('GZ_PARTITION', env['GZ_PARTITION'])
        node = Node()
    for side, values in commands.items():
        assert node.subscribe(Double, f'/boat/prop_{side}/cmd',
                              lambda msg, values=values: values.append(msg.data))
    lawnmower = run_example('survey_lawnmower.py', WORLD, '--model', 'boat',
                            '--x0', -5, '--x1', 5, '--y0', 0, '--y1', 3, '--spacing', 3,
                            env=env, timeout=180)
    for side in commands:
        node.unsubscribe(f'/boat/prop_{side}/cmd')

    recorder.send_signal(signal.SIGINT)
    stdout, stderr = recorder.communicate(timeout=30)
    assert recorder.returncode == 0, stderr
    return Survey(env, out, lawnmower.stdout, stdout, commands)


@pytest.fixture(scope='module')
def cloud(survey):
    """Make the point cloud of the survey's soundings; return what was printed."""
    return run_example('soundings_cloud.py', survey.out / 'survey.npz',
                       survey.out / 'cloud.ply').stdout


@pytest.fixture(scope='module')
def wreck_model(tmp_path_factory):
    """Return a model directory with the world's wreck as a mesh, in glTF's axes."""
    model = tmp_path_factory.mktemp('wreck')
    write_box_glb(model / 'meshes' / 'wreck.glb', (1, 1, 2))
    return model


def yaw_of(poses):
    """Return the heading of pose rows (t, x, y, z, qw, qx, qy, qz), rad."""
    w, x, y, z = poses[:, 4:8].T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def score(printed):
    """Return compare_wreck.py's report as {name: (points, median, 95 %, max)}."""
    found = re.findall(r'^(.+): (\d+) points, distance to the true surface: median ([\d.]+) m, '
                       r'95 % ([\d.]+) m, max ([\d.]+) m$', printed, re.MULTILINE)
    return {name: (int(n), float(a), float(b), float(c)) for name, n, a, b, c in found}


def test_the_lawnmower_announces_each_line_and_stops_the_propellers(survey):
    """Two lines, east along y = 0 and back along y = 3, then both propellers at zero."""
    assert survey.lawnmower == ('line 1/2: y = 0.0, x -5 to 5\n'
                                'line 2/2: y = 3.0, x 5 to -5\n'
                                'survey done\n')
    for side, values in survey.commands.items():
        assert len(values) > 100, side
        assert min(values) >= -1.0 and max(values) <= 1.0, side
        assert values[-1] == 0.0, side
    # Under way on a line both propellers turn at the thrust asked for, 0.3
    # by default; in the turn to port the starboard one works harder.
    port, stbd = (np.array(survey.commands[s]) for s in ('port', 'stbd'))
    assert np.median(port) == pytest.approx(0.3, abs=0.02)
    assert np.median(stbd) == pytest.approx(0.3, abs=0.02)
    assert stbd.max() > port.max()


def test_the_recorder_saves_what_it_heard_when_interrupted(survey):
    """Ctrl-C saves every line, ping and pose so far, each with its sim time, and says how many."""
    path = survey.out / 'survey.npz'
    found = re.fullmatch(rf'{re.escape(str(path))}: (\d+) poses, (\d+) lines on {PORT}, '
                         rf'(\d+) lines on {STBD}, (\d+) pings of soundings\n', survey.recorder)
    assert found, survey.recorder
    poses, port, stbd, pings = (int(v) for v in found.groups())
    data = np.load(path)
    assert list(data['sidescan_topics']) == [PORT, STBD]
    assert data['pose'].shape == (poses, 8)
    np.testing.assert_allclose(np.linalg.norm(data['pose'][:, 4:8], axis=1), 1.0)
    assert (np.diff(data['pose'][:, 0]) > 0).all()
    # The survey takes some 20 s: lines and pings at 10 a second on each sonar.
    assert min(port, stbd, pings) > 150
    for k, lines in enumerate((port, stbd)):
        assert data[f's{k}_t'].shape == (lines,)
        assert data[f's{k}_db'].shape == (lines, 300)
        assert data[f's{k}_tvg'].shape == (lines, 300)
        assert data[f's{k}_gain'].shape == (lines,)
        ranges = data[f's{k}_r']
        assert ranges.shape == (300,) and 1 < ranges[0] < ranges[-1] < 15
        # One line per ping, on the sonar's rate grid.
        steps = np.diff(data[f's{k}_t']) * RATE
        np.testing.assert_allclose(steps, steps.round(), atol=1e-6)
        assert steps.min() > 0.5 and np.median(steps) == pytest.approx(1)
    assert data['p_t'].shape == data['p_c'].shape == (pings,)
    assert (data['p_c'] == 1500.0).all()
    assert data['p_angle'].shape == data['p_tt'].shape == data['p_flag'].shape
    assert data['p_angle'].shape[0] == pings and 10 <= data['p_angle'].shape[1] <= 20
    # An 80 degree fan; a sounding is padded with NaN in all three or in none.
    assert np.nanmax(np.abs(data['p_angle'])) < math.radians(45)
    padded = np.isnan(data['p_angle'])
    assert (padded == np.isnan(data['p_tt'])).all() and (padded == np.isnan(data['p_flag'])).all()


def test_the_boat_held_each_line(survey):
    """The recorded track runs east within 0.3 m of y = 0, then west within 0.3 m of y = 3."""
    poses = np.load(survey.out / 'survey.npz')['pose']
    x, y, z, yaw = poses[:, 1], poses[:, 2], poses[:, 3], yaw_of(poses)
    assert np.abs(z).max() < 0.05
    east = (np.abs(yaw) < 0.2) & (np.abs(x) < 4)
    west = (np.abs(yaw) > math.pi - 0.2) & (np.abs(x) < 4)
    for on_line, offset in ((east, 0.0), (west, 3.0)):
        assert np.count_nonzero(on_line) > 100
        assert np.abs(y[on_line] - offset).max() < 0.3
    # East first, and to the end of the second line.
    assert poses[east, 0].max() < poses[west, 0].min()
    assert x.max() > 5 and x[-1] < -5


def test_the_recorder_stops_by_itself_after_the_time_given(survey, tmp_path):
    """Given 1.5 s, one sidescan side and no profiler, it saves that side and no soundings."""
    path = tmp_path / 'short.npz'
    out = run_example('record_survey.py', WORLD, path, 1.5, '--model', 'boat',
                      '--sidescan', STBD, '--profiler', '', env=survey.env)
    found = re.fullmatch(rf'{re.escape(str(path))}: (\d+) poses, (\d+) lines on {STBD}, '
                         r'0 pings of soundings\n', out.stdout)
    assert found, out.stdout
    poses, lines = (int(v) for v in found.groups())
    data = np.load(path)
    assert list(data['sidescan_topics']) == [STBD]
    # How much arrives in 1.5 s depends on the machine: what is reported is
    # what was saved, whatever that is.
    assert len(data['pose']) == poses
    assert len(data['s0_t']) == len(data['s0_db']) == len(data['s0_gain']) == lines
    if lines:
        assert data['s0_db'].shape == (lines, 300)
    assert 's1_db' not in data
    assert data['p_t'].shape == (0,) and data['p_angle'].size == 0


def test_the_mosaic_shows_the_block_and_its_shadow_where_they_are(survey):
    """The sidescan's map: the block's near side bright at y = -6, its shadow dark beyond."""
    png = survey.out / 'mosaic.png'
    out = run_example('sidescan_mosaic.py', survey.out / 'survey.npz', png)
    mosaic = np.load(survey.out / 'mosaic.npz')
    grid, res = mosaic['db'], float(mosaic['resolution'])
    rows, cols = grid.shape
    assert out.stdout == (f'{png}: {cols} x {rows} cells of 0.25 m, '
                          f'{np.count_nonzero(np.isfinite(grid))} filled\n')
    x, y = np.meshgrid(mosaic['origin'][0] + res * (np.arange(cols) + 0.5),
                       mosaic['origin'][1] + res * (np.arange(rows) + 0.5))
    # Both lines' swaths, 15 m of slant range to each side of y = 0 and y = 3.
    assert y.min() < -13 and y.max() > 16 and x.min() < -4.5 and x.max() > 4.5
    assert np.isfinite(grid).mean() > 0.9

    def level(x0, x1, y0, y1):
        return np.nanmean(grid[(x > x0) & (x < x1) & (y > y0) & (y < y1)])
    # The block is 1 m wide at x = 0, its near side at y = -6.5 and its top
    # 2.9 m under the sidescan; proud of the seabed, it is laid a little
    # toward the track, and hides the seabed from y = -7.5 to -10.
    assert level(-0.4, 0.4, -6.4, -5.9) > level(2, 4, -6.4, -5.9) + 8
    assert level(-0.3, 0.3, -9.5, -8) < level(2, 4, -9.5, -8) - 20
    # The open seabed is even from one side of the map to the other.
    assert level(2, 4, -6.4, -5.9) == pytest.approx(level(-4, -2, -6.4, -5.9), abs=3)
    picture = read_png(png)
    assert picture.shape[1] == 1080 and picture[..., :3].std() > 0.05


def test_the_cloud_has_every_good_sounding_on_the_seabed_or_the_wreck(survey, cloud):
    """One point per good sounding: 4 m down on the open seabed, 3 m down on the wreck's top."""
    ply = survey.out / 'cloud.ply'
    data = np.load(survey.out / 'survey.npz')
    good = np.count_nonzero((data['p_flag'] == 0) & np.isfinite(data['p_angle']))
    assert cloud == f'{ply}: {good} points\n'
    lines = ply.read_text().splitlines()
    assert lines[:7] == ['ply', 'format ascii 1.0', f'element vertex {good}',
                         'property float x', 'property float y', 'property float z',
                         'end_header']
    points = np.array([[float(v) for v in row.split()] for row in lines[7:]])
    assert points.shape == (good, 3)
    on_wreck = (np.abs(points[:, 0]) < 0.8) & (np.abs(points[:, 1] - 3) < 0.3)
    clear = (np.abs(points[:, 0]) > 1.5) | (np.abs(points[:, 1] - 3) > 1.0)
    assert np.count_nonzero(on_wreck) > 10
    assert np.median(points[on_wreck, 2]) == pytest.approx(-3.0, abs=0.05)
    assert np.median(points[clear, 2]) == pytest.approx(SEABED, abs=0.03)
    assert np.percentile(np.abs(points[clear, 2] - SEABED), 99) < 0.15
    # The swath of an 80 degree fan 3.9 m up, about each line.
    assert -3.6 < points[:, 1].min() < -2.5 and 5.5 < points[:, 1].max() < 6.6
    assert read_png(survey.out / 'cloud.png').shape[:2] == (840, 1080)


def test_the_soundings_are_close_to_the_true_wreck_and_seabed(survey, cloud, wreck_model):
    """Scored against the world's own geometry, the soundings are within centimeters."""
    out = run_example('compare_wreck.py', survey.out / 'cloud.ply', wreck_model,
                      '--pose', *WRECK, '--seabed', SEABED)
    report = score(out.stdout)
    assert list(report) == ['over the wreck', 'open seabed']
    points = int(cloud.split()[-2])
    assert report['over the wreck'][0] + report['open seabed'][0] == points
    assert report['over the wreck'][0] > 100
    for name, (_, median, high, _) in report.items():
        assert median < 0.05, name
        assert high < 0.15, name
    assert read_png(survey.out / 'cloud_error.png').shape[:2] == (440, 770)


def test_pose_noise_shows_in_the_score_of_the_wreck(survey, cloud, wreck_model):
    """With 0.5 m and 2 degrees of noise the wreck's edges blur; the flat seabed does not care."""
    noisy = survey.out / 'noisy.ply'
    printed = run_example('soundings_cloud.py', survey.out / 'survey.npz', noisy,
                          '--pose-noise', 0.5, '--heading-noise', 2).stdout
    assert printed == cloud.replace('cloud.ply', 'noisy.ply')
    args = (wreck_model, '--pose', *WRECK, '--seabed', SEABED)
    true = score(run_example('compare_wreck.py', survey.out / 'cloud.ply', *args).stdout)
    blurred = score(run_example('compare_wreck.py', noisy, *args).stdout)
    assert blurred['over the wreck'][2] > 3 * true['over the wreck'][2]
    assert blurred['open seabed'][1] == pytest.approx(true['open seabed'][1], abs=0.005)
    assert blurred['open seabed'][2] == pytest.approx(true['open seabed'][2], abs=0.02)
