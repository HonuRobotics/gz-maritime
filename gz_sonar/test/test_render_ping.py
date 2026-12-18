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
Render a ping without Gazebo: gz_sonar_render_ping and draw_ping.py.

The recipe of docs/reference/design/render-a-ping.md: the three imaging scenes, the
sidescan pass and the profiling pass rendered into one directory, then
drawn. The scenes are synthetic and the engine is seeded, so the data are
the same in every run and are checked against the scenes' geometry.
"""

from collections import namedtuple
import json
import math
import shutil

from conftest import read_png, run_example
import numpy as np
import pytest

RENDER = 'gz_sonar_render_ping'
USAGE = 'usage: gz_sonar_render_ping imaging A|B|C <out_dir>'
# The Sonoptix ECHO's fan, and the samples render_ping.cc sets.
BEAMS, SAMPLES = 256, 512

Rendered = namedtuple('Rendered', 'out stdout')
Fan = namedtuple('Fan', 'linear frame azimuths ranges')


@pytest.fixture(scope='module')
def rendered(tmp_path_factory):
    """Render everything the walkthrough renders, into one directory."""
    out = tmp_path_factory.mktemp('sonar')
    stdout = {s: run_example(RENDER, 'imaging', s, out).stdout for s in 'ABC'}
    stdout['sidescan'] = run_example(RENDER, 'sidescan', out).stdout
    stdout['profiling'] = run_example(RENDER, 'profiling', out).stdout
    return Rendered(out, stdout)


def load_fan(stem):
    """Return an imaging ping: its linear levels, 8-bit frame and axes (degrees, m)."""
    meta = json.loads(stem.with_suffix('.json').read_text())
    assert meta['kind'] == 'imaging'
    return Fan(np.load(f'{stem}.npy'), np.load(f'{stem}_u8.npy'),
               np.degrees(meta['azimuths']), np.array(meta['ranges']))


def first_return(fan, beams):
    """Return the median range of the first lit sample over some beams."""
    return np.median([fan.ranges[np.argmax(row > 0)] for row in fan.frame[beams]])


def test_each_imaging_scene_is_a_frame_with_its_axes(rendered):
    """Each scene gives the linear levels, the 8-bit frame and the axes of both."""
    for scene in 'ABC':
        stem = rendered.out / f'gz_sonar_{scene}'
        assert rendered.stdout[scene] == f'imaging scene {scene}: {stem}.npy\n'
        fan = load_fan(stem)
        assert fan.linear.shape == (BEAMS, SAMPLES) and fan.linear.dtype == np.float32
        assert fan.frame.shape == (BEAMS, SAMPLES) and fan.frame.dtype == np.uint8
        assert (fan.linear >= 0).all()
        # 120 degrees of fan, starboard first, and the range window to 10 m.
        assert fan.azimuths.shape == (BEAMS,) and (np.diff(fan.azimuths) > 0).all()
        assert fan.azimuths[0] == pytest.approx(-fan.azimuths[-1])
        assert 59 < fan.azimuths[-1] < 60
        assert fan.ranges.shape == (SAMPLES,) and (np.diff(fan.ranges) > 0).all()
        assert 0.2 < fan.ranges[0] < 0.25 and 9.95 < fan.ranges[-1] < 10


def test_scene_a_shows_the_sphere_at_its_range_dead_ahead(rendered):
    """The sphere 5 m ahead, 0.25 m in radius, is the strongest echo, at 4.75 m."""
    fan = load_fan(rendered.out / 'gz_sonar_A')
    beam, sample = np.unravel_index(np.argmax(fan.linear), fan.linear.shape)
    assert abs(fan.azimuths[beam]) < 1
    assert fan.ranges[sample] == pytest.approx(4.75, abs=0.05)
    assert fan.frame[beam, sample] == 255
    # Open water before it: next to nothing nearer than 4 m.
    assert np.count_nonzero(fan.frame[:, fan.ranges < 4]) < 0.001 * fan.frame.size


def test_scene_b_shows_the_box_and_its_shadow_on_the_seabed(rendered):
    """The box 4.5 m ahead is bright, the seabed behind it dark, and nothing is nearer than 2 m."""
    fan = load_fan(rendered.out / 'gz_sonar_B')
    ahead = np.abs(fan.azimuths) < 3
    aside = (np.abs(fan.azimuths) > 15) & (np.abs(fan.azimuths) < 25)
    # The face toward the sonar, from (4.5, 0, 0.5) down, seen from 2 m up.
    face = np.abs(fan.ranges - math.hypot(4.5, 1.5)) < 0.15
    assert fan.frame[ahead][:, face].max() == 255
    # The top's far edge hides the seabed from 5.5 m out to 7.3 m.
    shadow = (fan.ranges > 6.0) & (fan.ranges < 7.3)
    assert fan.frame[ahead][:, shadow].mean() < 0.5 * fan.frame[aside][:, shadow].mean()
    # The sonar is 2 m above the seabed: no echo from nearer than that.
    assert not fan.frame[:, fan.ranges < 2].any()


def test_scene_c_shows_the_seabed_rising_to_starboard(rendered):
    """A seabed rising to starboard returns sooner there than to port; a level one does not."""
    port = slice(-60, -20)
    starboard = slice(20, 60)
    sloped = load_fan(rendered.out / 'gz_sonar_C')
    assert sloped.azimuths[starboard].max() < 0 < sloped.azimuths[port].min()
    assert first_return(sloped, starboard) < first_return(sloped, port) - 0.5
    level = load_fan(rendered.out / 'gz_sonar_B')
    assert first_return(level, starboard) == pytest.approx(first_return(level, port), abs=0.1)


def test_the_sidescan_pass_is_a_waterfall_with_the_two_targets(rendered):
    """250 lines of 400 samples in dB: the nadir gap, the box and the glass float."""
    stem = rendered.out / 'gz_sonar_sidescan'
    assert rendered.stdout['sidescan'] == f'sidescan pass: {stem}.npy\n'
    meta = json.loads(stem.with_suffix('.json').read_text())
    assert meta['kind'] == 'sidescan'
    waterfall = np.load(f'{stem}.npy')
    assert waterfall.shape == (250, 400) and waterfall.dtype == np.float32
    ranges, along, tvg = (np.array(meta[k]) for k in ('ranges', 'along_track', 'tvg_db'))
    assert ranges.shape == (400,) and 1 < ranges[0] < 1.1 and 19.9 < ranges[-1] < 20
    np.testing.assert_allclose(along, 0.1 * np.arange(250))
    # Time-varied gain grows with range.
    assert tvg.shape == (400,) and (np.diff(tvg) > 0).all()
    # The boat is 3 m up: nothing returns from nearer, the seabed does from beyond.
    assert waterfall[:, ranges < 2.9].max() < np.median(waterfall[:, ranges > 3.5]) - 40
    # The box, 3.5 m to port and 0.5 m high, between 9.5 and 10.5 m along.
    near_box = np.abs(ranges - math.hypot(3.5, 2.75)) < 0.25
    over_box = (along > 9.6) & (along < 10.4)
    assert waterfall[over_box][:, near_box].mean() > waterfall[along < 8][:, near_box].mean() + 6
    # The glass float's glint is the strongest echo of the pass: 16 m along,
    # its center 6 m to port and 2.75 m below the boat.
    line, sample = np.unravel_index(np.argmax(waterfall), waterfall.shape)
    assert along[line] == pytest.approx(16.0, abs=0.1)
    assert ranges[sample] == pytest.approx(math.hypot(6, 2.75) - 0.25, abs=0.1)


def test_the_profiling_pass_is_a_table_of_georeferenced_soundings(rendered):
    """Up to 20 soundings a ping, on the seabed and, over the box, on its top."""
    path = rendered.out / 'gz_sonar_profiling.csv'
    assert rendered.stdout['profiling'] == f'profiling pass: {path}\n'
    assert path.read_text().splitlines()[0] == \
        'ping,along_track,angle,range,travel_time,x,y,z,flag'
    data = np.genfromtxt(path, delimiter=',', names=True)
    assert set(data['ping']) == set(range(250))
    assert np.bincount(data['ping'].astype(int)).max() <= 20
    np.testing.assert_allclose(data['along_track'], 0.1 * data['ping'])
    np.testing.assert_allclose(data['x'], data['along_track'], atol=1e-6)
    # Range is half the travel time at 1500 m/s.
    np.testing.assert_allclose(data['range'], 750 * data['travel_time'], rtol=1e-4)
    # An 80 degree fan from 3 m up, across a track along y = 4.
    assert np.abs(data['angle']).max() < math.radians(42)
    assert np.abs(data['y'] - 4).max() < 3 * math.tan(math.radians(42))
    good = data[data['flag'] == 0]
    on_box = (np.abs(good['x'] - 10) < 0.3) & (np.abs(good['y'] - 4) < 0.3)
    off_box = np.abs(good['x'] - 10) > 1
    assert np.count_nonzero(on_box) > 5
    assert np.median(good['z'][on_box]) == pytest.approx(0.5, abs=0.05)
    assert np.median(good['z'][off_box]) == pytest.approx(0.0, abs=0.02)
    assert np.percentile(np.abs(good['z'][off_box]), 99) < 0.15


def test_a_setting_changes_the_ping_and_a_name_keeps_it_apart(tmp_path):
    """An unshaded array carries the sphere's arc across the fan; less dynamic range dims it."""
    shaded = tmp_path / 'gz_sonar_A'
    unshaded = tmp_path / 'gz_sonar_A_unshaded'
    narrow = tmp_path / 'gz_sonar_A_narrow'
    run_example(RENDER, 'imaging', 'A', tmp_path)
    out = run_example(RENDER, 'imaging', 'A', tmp_path, 'sidelobe=-13', 'name=unshaded')
    assert out.stdout == f'imaging scene A: {unshaded}.npy\n'
    run_example(RENDER, 'imaging', 'A', tmp_path, 'dynamic_range=40', 'name=narrow')
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(
        f'{stem.name}{end}' for stem in (shaded, unshaded, narrow)
        for end in ('.json', '.npy', '_u8.npy'))
    a, b, c = load_fan(shaded), load_fan(unshaded), load_fan(narrow)
    # The arc at the sphere's range, more than 45 degrees off the axis.
    arc = np.ix_(np.abs(a.azimuths) > 45, np.abs(a.ranges - 4.75) < 0.15)
    assert a.frame[arc].max(axis=1).mean() < 20
    assert b.frame[arc].max(axis=1).mean() > 100
    # 40 dB below full scale instead of 60: the peak stays, the faint echoes go.
    assert c.frame.max() == 255
    assert 0 < np.count_nonzero(c.frame) < 0.1 * np.count_nonzero(a.frame)
    assert not (c.frame > a.frame).any()


def test_a_missing_output_directory_is_created(tmp_path):
    """Each kind of ping makes its output directory, as capture_sonar.py does."""
    run_example(RENDER, 'imaging', 'B', tmp_path / 'a' / 'fan')
    assert (tmp_path / 'a' / 'fan' / 'gz_sonar_B_u8.npy').exists()
    run_example(RENDER, 'sidescan', tmp_path / 'b')
    assert (tmp_path / 'b' / 'gz_sonar_sidescan.npy').exists()
    run_example(RENDER, 'profiling', tmp_path / 'c')
    assert (tmp_path / 'c' / 'gz_sonar_profiling.csv').exists()


def test_an_output_directory_that_cannot_be_made_is_an_error(tmp_path):
    """A path under a file is refused with a message, for every kind."""
    blocker = tmp_path / 'file'
    blocker.write_text('')
    for args in (('imaging', 'A'), ('sidescan',), ('profiling',)):
        out = run_example(RENDER, *args, blocker / 'out', check=False)
        assert out.returncode == 1
        assert out.stderr == f'cannot create the directory [{blocker / "out"}]\n'
        assert out.stdout == ''


def test_a_bad_command_line_is_refused(tmp_path):
    """Too few arguments or an unknown kind print the usage; a bad setting names itself."""
    for args in ((), ('imaging',), ('imaging', 'A'), ('sidescan',), ('doppler', tmp_path)):
        out = run_example(RENDER, *args, check=False)
        assert out.returncode == 1, args
        assert out.stderr.startswith(USAGE), args
    for args, message in (
            (('A', tmp_path, 'gain=3'), 'unknown setting [gain=3]\n'),
            (('A', tmp_path, 'sidelobe=loud'), 'not a number in [sidelobe=loud]\n'),
            (('A', tmp_path, 'dynamic_range'), 'not a number in [dynamic_range]\n'),
            (('D', tmp_path), 'unknown scene [D]\n')):
        out = run_example(RENDER, 'imaging', *args, check=False)
        assert out.returncode == 1, args
        assert out.stderr == message
    assert not list(tmp_path.iterdir())


def test_draw_ping_draws_every_ping_beside_its_data(rendered, tmp_path):
    """One PNG per rendered output, named as printed, each a picture of the stated size."""
    out = tmp_path / 'sonar'
    shutil.copytree(rendered.out, out)
    names = [f'gz_sonar_{n}.png' for n in ('A', 'B', 'C', 'sidescan', 'profiling')]
    assert run_example('draw_ping.py', out).stdout.splitlines() == [
        str(out / n) for n in names]
    for name in names:
        picture = read_png(out / name)
        # 7 by 4.5 inches at 120 dots per inch, and not one flat color.
        assert picture.shape[:2] == (540, 840), name
        assert picture[..., :3].std() > 0.05, name


def test_draw_ping_draws_the_current_directory_by_default(rendered, tmp_path):
    """Without a directory it draws where it is run; with nothing to draw it prints nothing."""
    assert run_example('draw_ping.py', cwd=tmp_path).stdout == ''
    for end in ('.json', '.npy', '_u8.npy'):
        shutil.copy(rendered.out / f'gz_sonar_B{end}', tmp_path)
    assert run_example('draw_ping.py', cwd=tmp_path).stdout == 'gz_sonar_B.png\n'
    assert read_png(tmp_path / 'gz_sonar_B.png').shape[:2] == (540, 840)


def test_draw_ping_draws_a_capture_beside_its_labels(rendered, tmp_path):
    """A capture with labels gets a second picture; one sidescan line gets none."""
    # A capture as capture_sonar.py saves one, made from scene B: the box
    # where the echo is strongest, the seabed wherever else there is one.
    fan = load_fan(rendered.out / 'gz_sonar_B')
    for end in ('.npy', '_u8.npy'):
        shutil.copy(rendered.out / f'gz_sonar_B{end}', tmp_path / f'gz_sonar_fan{end}')
    labels = np.where(fan.frame == 255, 2, np.where(fan.frame > 0, 1, 0)).astype(np.uint8)
    np.save(tmp_path / 'gz_sonar_fan_labels.npy', labels)
    meta = json.loads((rendered.out / 'gz_sonar_B.json').read_text())
    meta['label_names'] = ['', 'scene::seabed', 'scene::box', 'scene::unseen']
    (tmp_path / 'gz_sonar_fan.json').write_text(json.dumps(meta))
    np.save(tmp_path / 'gz_sonar_line.npy', np.full((1, SAMPLES), -30, np.float32))
    (tmp_path / 'gz_sonar_line.json').write_text(json.dumps(
        {'kind': 'sidescan_line', 'ranges': meta['ranges'], 'azimuths': [0.0]}))

    out = run_example('draw_ping.py', tmp_path)
    assert out.stdout.splitlines() == [str(tmp_path / 'gz_sonar_fan_labels.png'),
                                       str(tmp_path / 'gz_sonar_fan.png')]
    assert not (tmp_path / 'gz_sonar_line.png').exists()
    assert read_png(tmp_path / 'gz_sonar_fan.png').shape[:2] == (540, 840)
    # 12 by 4.2 inches: the fan on the left, its labels on the right.
    picture = read_png(tmp_path / 'gz_sonar_fan_labels.png')
    assert picture.shape[:2] == (504, 1440)
    assert picture[:, :720, :3].std() > 0.05 and picture[:, 720:, :3].std() > 0.05
