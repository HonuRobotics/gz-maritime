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
The mapping examples on surveys written here, where every answer is known.

sidescan_mosaic.py, soundings_cloud.py and compare_wreck.py, and the pose
helper they share, are given survey files in record_survey.py's format with
a straight track, a flat seabed and one target, so where each sample and
each sounding must land follows from the geometry alone. test_survey.py
runs the same examples on a survey recorded in Gazebo.
"""

import math
import sys

from conftest import EXAMPLES, PREFIX, read_png, run_example, write_box_glb
import numpy as np
import pytest

sys.path.insert(0, str(EXAMPLES))

import compare_wreck  # noqa: E402, I100, I202
import sidescan_mosaic  # noqa: E402, I100
import survey_pose  # noqa: E402, I100

PORT = '/boat/sidescan/port/image'
STBD = '/boat/sidescan/stbd/image'
# A sidescan line: 90 samples 0.1 m apart, the seabed 4.05 m below. Levels
# in dB: every seabed level here is within 20 dB of any line's peak, which
# is what the mosaic's bottom track looks for.
RANGES = 1.05 + 0.1 * np.arange(90)
ALTITUDE = 4.05
WATER, SEABED, TARGET, STILL, TURNING = -80.0, -28.0, -15.0, -10.0, -5.0


def pose(t, x, y, yaw, z=0.0):
    """Return a pose row as record_survey.py saves it: t, x, y, z, qw, qx, qy, qz."""
    return (t, x, y, z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def eastward(seconds=10.0, rate=20):
    """Return the poses of a boat running east along y = 0 at 1 m/s, x = t."""
    return [pose(t, t, 0.0, 0.0)
            for t in np.arange(-1.0, seconds + 1.0 + 0.5 / rate, 1.0 / rate)]


def line(level=SEABED, target=None):
    """Return one sidescan line: water, then the seabed, with an optional target."""
    db = np.where(RANGES < ALTITUDE - 0.01, WATER, level)
    if target is not None:
        db[np.abs(RANGES - target) < 0.11] = TARGET
    return db


def write_survey(path, poses, sidescan=None, soundings=()):
    """
    Write a survey file as record_survey.py does.

    sidescan: for each topic, its (time, line) pairs. soundings: per ping,
    (time, angles, travel times, flags), padded here to one length.
    """
    sidescan = sidescan or {}
    out = {'pose': np.array(poses), 'sidescan_topics': np.array(list(sidescan))}
    for k, lines in enumerate(sidescan.values()):
        out[f's{k}_t'] = np.array([t for t, _ in lines])
        out[f's{k}_db'] = np.array([db for _, db in lines], dtype=np.float32)
        out[f's{k}_tvg'] = np.zeros((len(lines), len(RANGES)), np.float32)
        out[f's{k}_gain'] = np.full(len(lines), 45.0)
        out[f's{k}_r'] = RANGES.astype(np.float32)
    width = max((len(p[1]) for p in soundings), default=0)

    def pad(values):
        return list(values) + [np.nan] * (width - len(values))
    out['p_t'] = np.array([p[0] for p in soundings])
    out['p_c'] = np.full(len(soundings), 1500.0)
    out['p_angle'] = np.array([pad(p[1]) for p in soundings])
    out['p_tt'] = np.array([pad(p[2]) for p in soundings])
    out['p_flag'] = np.array([pad(p[3]) for p in soundings])
    np.savez(path, **out)
    return path


def read_ply(path):
    """Return an ASCII PLY's header lines and its points."""
    lines = path.read_text().splitlines()
    end = lines.index('end_header')
    return lines[:end + 1], np.array([[float(v) for v in row.split()]
                                      for row in lines[end + 1:]])


def write_ply(path, points):
    """Write points as soundings_cloud.py does."""
    header = ['ply', 'format ascii 1.0', f'element vertex {len(points)}',
              'property float x', 'property float y', 'property float z', 'end_header']
    rows = [' '.join(f'{v:.4f}' for v in p) for p in points]
    path.write_text('\n'.join(header + rows) + '\n')
    return path


def cell_centers(mosaic):
    """Return the x and y of every cell's center of a saved mosaic."""
    rows, cols = mosaic['db'].shape
    res = float(mosaic['resolution'])
    return np.meshgrid(mosaic['origin'][0] + res * (np.arange(cols) + 0.5),
                       mosaic['origin'][1] + res * (np.arange(rows) + 0.5))


# ---------------------------------------------------------------------------
# survey_pose.py
# ---------------------------------------------------------------------------

def test_rpy_matrix_is_fixed_axis_roll_pitch_yaw():
    """Yaw turns x to y, pitch turns x down, roll turns y up; together, roll is applied first."""
    quarter = math.pi / 2
    np.testing.assert_allclose(survey_pose.rpy_matrix(0, 0, quarter) @ [1, 0, 0],
                               [0, 1, 0], atol=1e-12)
    np.testing.assert_allclose(survey_pose.rpy_matrix(0, quarter, 0) @ [1, 0, 0],
                               [0, 0, -1], atol=1e-12)
    np.testing.assert_allclose(survey_pose.rpy_matrix(quarter, 0, 0) @ [0, 1, 0],
                               [0, 0, 1], atol=1e-12)
    roll, pitch, yaw = 0.3, -0.5, 1.1
    together = (survey_pose.rpy_matrix(0, 0, yaw) @ survey_pose.rpy_matrix(0, pitch, 0)
                @ survey_pose.rpy_matrix(roll, 0, 0))
    np.testing.assert_allclose(survey_pose.rpy_matrix(roll, pitch, yaw), together, atol=1e-12)
    np.testing.assert_allclose(together @ together.T, np.eye(3), atol=1e-12)


def test_quat_matrix_agrees_with_the_same_rotation_as_angles():
    """The identity, a quarter turn about z, and a rotation about all three axes."""
    np.testing.assert_allclose(survey_pose.quat_matrix(1, 0, 0, 0), np.eye(3))
    half = math.sqrt(0.5)
    np.testing.assert_allclose(survey_pose.quat_matrix(half, 0, 0, half),
                               survey_pose.rpy_matrix(0, 0, math.pi / 2), atol=1e-12)
    # 120 degrees about (1, 1, 1) takes x to y, y to z and z to x.
    np.testing.assert_allclose(survey_pose.quat_matrix(0.5, 0.5, 0.5, 0.5),
                               [[0, 0, 1], [1, 0, 0], [0, 1, 0]], atol=1e-12)


def test_a_trajectory_interpolates_position_and_heading_between_poses():
    """Half way between two poses is half way along and half way round, in any order given."""
    track = survey_pose.Trajectory([pose(12.0, 4.0, 2.0, math.pi / 2, z=-1.0),
                                    pose(10.0, 0.0, 0.0, 0.0)])
    position, rotation = track.at(11.0)
    np.testing.assert_allclose(position, [2.0, 1.0, -0.5])
    np.testing.assert_allclose(rotation, survey_pose.rpy_matrix(0, 0, math.pi / 4), atol=1e-12)
    position, rotation = track.at(10.0)
    np.testing.assert_allclose(position, [0, 0, 0])
    np.testing.assert_allclose(rotation, np.eye(3), atol=1e-12)
    # Past the last pose the position stays there.
    np.testing.assert_allclose(track.at(13.0)[0], [4.0, 2.0, -1.0])


def test_a_trajectory_takes_either_sign_of_a_quaternion_for_one_heading():
    """A quaternion and its negative are one rotation: between them the heading holds."""
    a = pose(0.0, 0.0, 0.0, 1.0)
    b = pose(1.0, 1.0, 0.0, 1.0)
    flipped = b[:4] + tuple(-v for v in b[4:])
    _, rotation = survey_pose.Trajectory([a, flipped]).at(0.5)
    np.testing.assert_allclose(rotation, survey_pose.rpy_matrix(0, 0, 1.0), atol=1e-12)


def test_trajectory_noise_is_seeded_and_leaves_the_height_alone():
    """Noise of the stated size in x, y and heading, the same again from the same seed."""
    poses = eastward()
    truth = survey_pose.Trajectory(poses)
    times = np.linspace(0.0, 10.0, 2000)
    noisy = [survey_pose.Trajectory(poses, 0.5, math.radians(2.0)).at(t) for t in times]
    again = [survey_pose.Trajectory(poses, 0.5, math.radians(2.0)).at(t) for t in times]
    for (p, r), (q, s) in zip(noisy[:3], again[:3]):
        np.testing.assert_array_equal(p, q)
        np.testing.assert_array_equal(r, s)
    # One trajectory draws afresh at every query.
    one = survey_pose.Trajectory(poses, 0.5, math.radians(2.0))
    offsets = np.array([one.at(t)[0] - truth.at(t)[0] for t in times])
    assert (offsets[:, 2] == 0).all()
    assert offsets[:, :2].std() == pytest.approx(0.5, rel=0.1)
    assert abs(offsets[:, :2].mean()) < 0.05
    yaws = np.array([math.atan2(r[1, 0], r[0, 0]) for r in (one.at(t)[1] for t in times)])
    assert yaws.std() == pytest.approx(math.radians(2.0), rel=0.1)


# ---------------------------------------------------------------------------
# sidescan_mosaic.py
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def pass_survey(tmp_path_factory):
    """
    One pass east with a target to port, then a stop, then a turn.

    A line every 0.1 s on each side from x = 0.05 to 9.45; the port lines
    from 4.55 to 5.45 m along hold a target at 5.05 m of slant range. At
    x = 10 the boat sits still for 2 s, then moves on turning at 20 degrees
    a second for 2 s; the lines of each of those have a level of their own.
    """
    poses = eastward(10.0)[:-20]
    poses += [pose(t, 10.0, 0.0, 0.0) for t in np.arange(10.05, 12.01, 0.05)]
    poses += [pose(t, t - 2.0, 0.0, math.radians(20.0) * (t - 12.0))
              for t in np.arange(12.05, 14.51, 0.05)]
    times = 0.05 + 0.1 * np.arange(95)
    port = [(t, line(target=5.05 if 4.5 < t < 5.5 else None)) for t in times]
    stbd = [(t, line()) for t in times]
    for side in (port, stbd):
        side += [(t, line(STILL)) for t in 10.05 + 0.1 * np.arange(20)]
        side += [(t, line(TURNING)) for t in 12.05 + 0.1 * np.arange(20)]
    return write_survey(tmp_path_factory.mktemp('pass') / 'survey.npz', poses,
                        {PORT: port, STBD: stbd})


def test_bottom_track_finds_the_first_seabed_return():
    """Each line's altitude is where its seabed starts, whatever one line's water holds."""
    lines = np.array([line(target=5.05 if 40 <= k < 50 else None) for k in range(60)])
    # A speckle peak in the water column of one line, as bright as the seabed.
    lines[20, 10:15] = SEABED
    heights = sidescan_mosaic.bottom_track(lines, RANGES)
    assert heights.shape == (60,)
    # A little beyond straight down, never short of it.
    assert (heights >= ALTITUDE - 1e-9).all() and (heights <= ALTITUDE + 0.15).all()
    assert np.ptp(heights) == 0


def test_the_mosaic_lays_a_target_at_its_ground_range_on_its_side(pass_survey, tmp_path):
    """A port target at 5.05 m of slant range lands 3 m to port of where the boat passed it."""
    png = tmp_path / 'mosaic.png'
    out = run_example('sidescan_mosaic.py', pass_survey, png)
    mosaic = np.load(tmp_path / 'mosaic.npz')
    grid = mosaic['db']
    rows, cols = grid.shape
    filled = np.count_nonzero(np.isfinite(grid))
    assert out.stdout == f'{png}: {cols} x {rows} cells of 0.25 m, {filled} filled\n'
    assert float(mosaic['resolution']) == 0.25
    # The sidescan sits 0.2 m ahead of the boat's origin, and reaches 9.95 m
    # of slant range. The last steady line is at 9.45 m along: the map ends
    # there, short of the lines of the stop and the turn.
    reach = math.sqrt(RANGES[-1] ** 2 - ALTITUDE ** 2)
    assert list(mosaic['origin']) == [0, math.floor(-reach)]
    assert cols == pytest.approx((9.45 + 0.2) / 0.25, abs=1)
    assert rows == pytest.approx((reach - mosaic['origin'][1]) / 0.25, abs=1)
    x, y = cell_centers(mosaic)
    target = np.nan_to_num(grid, nan=WATER) > SEABED + 1
    assert target.any()
    # Along the track where the boat was, and to port, +y for a boat heading east.
    assert x[target].mean() == pytest.approx(5.0 + 0.2, abs=0.15)
    assert x[target].min() > 4.2 and x[target].max() < 6.2
    assert y[target].mean() == pytest.approx(math.sqrt(5.05 ** 2 - ALTITUDE ** 2), abs=0.25)
    # Everything else is the seabed.
    assert np.nanmax(grid) == pytest.approx(TARGET)
    assert np.nanmin(grid) == pytest.approx(SEABED)
    np.testing.assert_allclose(grid[np.isfinite(grid) & ~target], SEABED, atol=1e-4)
    # Nothing is laid nearer than the edge of the nadir gap.
    assert not np.isfinite(grid[np.abs(y) < 0.5]).any()
    picture = read_png(png)
    assert picture.shape[1] == 1080 and picture[..., :3].std() > 0.05


def test_the_mosaic_keeps_still_and_turning_lines_only_when_asked(pass_survey, tmp_path):
    """--min-speed 0 lets the lines of the stop in; a high --max-turn-rate those of the turn."""
    run_example('sidescan_mosaic.py', pass_survey, tmp_path / 'still.png', '--min-speed', 0)
    assert np.nanmax(np.load(tmp_path / 'still.npz')['db']) == pytest.approx(STILL)
    run_example('sidescan_mosaic.py', pass_survey, tmp_path / 'turn.png',
                '--max-turn-rate', 25)
    turn = np.load(tmp_path / 'turn.npz')
    assert np.nanmax(turn['db']) == pytest.approx(TURNING)
    # They reach past where the pass ended.
    x, _ = cell_centers(turn)
    assert x[np.nan_to_num(turn['db'], nan=WATER) > STILL + 1].max() > 10.5


def test_mosaic_cells_keep_the_mean_of_their_samples(tmp_path):
    """With lines alternating between two levels, a cell ten lines long holds their mean."""
    times = 0.05 + 0.1 * np.arange(100)
    lines = [(t, line(SEABED if k % 2 else SEABED + 4.0)) for k, t in enumerate(times)]
    survey = write_survey(tmp_path / 'survey.npz', eastward(), {PORT: lines, STBD: lines})
    png = tmp_path / 'coarse.png'
    out = run_example('sidescan_mosaic.py', survey, png, '--resolution', 1, '--mount', 0, 0, 0)
    mosaic = np.load(tmp_path / 'coarse.npz')
    grid = mosaic['db']
    assert grid.shape == (20, 10) and list(mosaic['origin']) == [0, -10]
    filled = np.isfinite(grid)
    assert out.stdout == f'{png}: 10 x 20 cells of 1.0 m, {np.count_nonzero(filled)} filled\n'
    np.testing.assert_allclose(grid[filled], SEABED + 2.0, atol=1e-4)
    # Both sides, out to the last sample's ground range.
    _, y = cell_centers(mosaic)
    assert filled[np.abs(y) < 9].all()


def test_pose_noise_blurs_the_mosaic_the_same_way_every_time(pass_survey, tmp_path):
    """Noisy poses move the target's samples; the noise is seeded, so a rerun agrees."""
    run_example('sidescan_mosaic.py', pass_survey, tmp_path / 'true.png')
    for name in ('noisy', 'again'):
        run_example('sidescan_mosaic.py', pass_survey, tmp_path / f'{name}.png',
                    '--pose-noise', 0.5, '--heading-noise', 2)
    true, noisy, again = (np.load(tmp_path / f'{n}.npz')['db'] for n in ('true', 'noisy', 'again'))
    np.testing.assert_array_equal(noisy, again)

    def lit(grid):
        return np.count_nonzero(np.nan_to_num(grid, nan=WATER) > SEABED + 1)
    # The same target samples, spread over more cells of a wider map.
    assert lit(noisy) > lit(true)
    assert noisy.size > true.size
    assert read_png(tmp_path / 'noisy.png').shape[1] == 1080


# ---------------------------------------------------------------------------
# soundings_cloud.py
# ---------------------------------------------------------------------------

DEPTH = 4.0
ANGLES = (0.5, 0.0, -0.5)
PING_TIMES = 0.05 + 0.1 * np.arange(20)


def soundings(times=PING_TIMES):
    """
    Return pings of three soundings on a seabed 4 m under the profiler.

    Ping 5 is all rejected, ping 6 has its middle sounding rejected, and
    ping 7 has one sounding fewer, as a ping of the Surveyor can.
    """
    travel = [2 * DEPTH / math.cos(a) / 1500.0 for a in ANGLES]
    pings = [(t, ANGLES, travel, (0, 0, 0)) for t in times]
    pings[5] = (times[5], ANGLES, travel, (1, 1, 1))
    pings[6] = (times[6], ANGLES, travel, (0, 2, 0))
    pings[7] = (times[7], ANGLES[:2], travel[:2], (0, 0))
    return pings


def good_soundings(times=PING_TIMES):
    """Return (time, angle) of every sounding of soundings() that is kept."""
    kept = []
    for k, t in enumerate(times):
        for j, a in enumerate(ANGLES):
            if k == 5 or (k, j) in ((6, 1), (7, 2)):
                continue
            kept.append((t, a))
    return np.array(kept)


def test_soundings_land_under_the_boat_to_the_side_their_angle_gives(tmp_path):
    """Heading east, a positive angle is to port (+y); the mount's offset is added."""
    survey = write_survey(tmp_path / 'survey.npz', eastward(3.0), soundings=soundings())
    ply = tmp_path / 'cloud.ply'
    out = run_example('soundings_cloud.py', survey, ply)
    header, points = read_ply(ply)
    kept = good_soundings()
    assert len(kept) == 20 * 3 - 3 - 1 - 1
    assert out.stdout == f'{ply}: {len(kept)} points\n'
    assert header == ['ply', 'format ascii 1.0', f'element vertex {len(kept)}',
                      'property float x', 'property float y', 'property float z',
                      'end_header']
    # The BlueBoat's profiler: 0.35 m ahead of the origin and 0.08 m below.
    expected = np.column_stack([kept[:, 0] + 0.35, DEPTH * np.tan(kept[:, 1]),
                                np.full(len(kept), -0.08 - DEPTH)])
    np.testing.assert_allclose(points, expected, atol=2e-4)
    # The plan view beside it: 9 by 7 inches at 120 dots per inch.
    picture = read_png(tmp_path / 'cloud.png')
    assert picture.shape[:2] == (840, 1080) and picture[..., :3].std() > 0.05


def test_soundings_turn_with_the_boat_and_with_the_mount(tmp_path):
    """Heading north, port is -x; a mount yawed a quarter turn lays the fan along the track."""
    north = [pose(t, 0.0, t, math.pi / 2) for t in np.arange(-1.0, 4.0, 0.05)]
    survey = write_survey(tmp_path / 'north.npz', north, soundings=soundings())
    run_example('soundings_cloud.py', survey, tmp_path / 'north.ply')
    kept = good_soundings()
    expected = np.column_stack([-DEPTH * np.tan(kept[:, 1]), kept[:, 0] + 0.35,
                                np.full(len(kept), -0.08 - DEPTH)])
    np.testing.assert_allclose(read_ply(tmp_path / 'north.ply')[1], expected, atol=2e-4)

    survey = write_survey(tmp_path / 'east.npz', eastward(3.0), soundings=soundings())
    run_example('soundings_cloud.py', survey, tmp_path / 'along.ply', '--mount', 0, 0, 0,
                '--mount-rpy', 0, math.pi / 2, math.pi / 2)
    expected = np.column_stack([kept[:, 0] - DEPTH * np.tan(kept[:, 1]),
                                np.zeros(len(kept)), np.full(len(kept), -DEPTH)])
    np.testing.assert_allclose(read_ply(tmp_path / 'along.ply')[1], expected, atol=2e-4)


def test_pose_noise_moves_the_soundings_sideways_only_and_is_seeded(tmp_path):
    """Noise in x, y and heading leaves every height alone, and a rerun writes the same cloud."""
    survey = write_survey(tmp_path / 'survey.npz', eastward(3.0), soundings=soundings())
    run_example('soundings_cloud.py', survey, tmp_path / 'true.ply')
    for name in ('noisy', 'again'):
        run_example('soundings_cloud.py', survey, tmp_path / f'{name}.ply',
                    '--pose-noise', 0.3, '--heading-noise', 5)
    assert (tmp_path / 'noisy.ply').read_text() == (tmp_path / 'again.ply').read_text()
    true, noisy = (read_ply(tmp_path / f'{n}.ply')[1] for n in ('true', 'noisy'))
    np.testing.assert_allclose(noisy[:, 2], true[:, 2], atol=1e-4)
    offsets = np.linalg.norm(noisy[:, :2] - true[:, :2], axis=1)
    assert 0.1 < np.median(offsets) < 1.0


# ---------------------------------------------------------------------------
# compare_wreck.py
# ---------------------------------------------------------------------------

REPORT = ('{name}: {count} points, distance to the true surface: median {median:.3f} m, '
          '95 % {high:.3f} m, max {top:.3f} m')


def test_point_triangle_distance_in_every_region_of_a_triangle():
    """Above the face, beside each edge and beyond each corner, the nearest point is right."""
    triangle = np.array([[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]]])
    root2 = math.sqrt(2)
    cases = [
        ([0.5, 0.5, 0.7], 0.7),     # over the face
        ([0.5, 0.5, -0.7], 0.7),    # under it
        ([1.0, -1.0, 0.0], 1.0),    # beside the edge from the first corner to the second
        ([-1.0, 1.0, 0.0], 1.0),    # beside the edge from the first to the third
        ([2.0, 2.0, 0.0], root2),   # beside the edge opposite the first corner
        ([-1.0, -1.0, 0.0], root2),  # beyond the first corner
        ([3.0, -1.0, 0.0], root2),  # beyond the second
        ([-1.0, 3.0, 0.0], root2),  # beyond the third
        ([1.0, -3.0, 4.0], 5.0),    # off an edge and above it
    ]
    points = np.array([p for p, _ in cases])
    np.testing.assert_allclose(compare_wreck.point_triangle_distance(points, triangle),
                               [d for _, d in cases], atol=1e-9)


def test_point_triangle_distance_takes_the_nearest_of_many_for_many_points():
    """Each point gets its own nearest triangle, past the 256 points worked at a time."""
    low = np.array([[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [0.0, 100.0, 0.0]])
    high = low + [0.0, 0.0, 10.0]
    heights = np.linspace(-3.0, 13.0, 600)
    points = np.column_stack([np.full(600, 10.0), np.full(600, 10.0), heights])
    expected = np.minimum(np.abs(heights), np.abs(heights - 10.0))
    np.testing.assert_allclose(
        compare_wreck.point_triangle_distance(points, np.array([low, high])), expected,
        atol=1e-9)
    assert len(compare_wreck.point_triangle_distance(np.zeros((0, 3)), low[None])) == 0


def test_read_glb_returns_the_triangles_of_a_mesh(tmp_path):
    """A box of 12 triangles comes back at its size; the wreck's hull at its true length."""
    write_box_glb(tmp_path / 'box.glb', (1.0, 0.6, 2.0))
    triangles = compare_wreck.read_glb(tmp_path / 'box.glb')
    assert triangles.shape == (12, 3, 3)
    np.testing.assert_allclose(np.ptp(triangles.reshape(-1, 3), axis=0), [1.0, 0.6, 2.0])
    # Every triangle lies in a face: its area is half a face's.
    areas = 0.5 * np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                          triangles[:, 2] - triangles[:, 0]), axis=1)
    assert sorted(areas.round(6)) == sorted([0.3] * 4 + [1.0] * 4 + [0.6] * 4)
    # The Monohansett is 48.8 m long, along glTF's z.
    hull = compare_wreck.read_glb(
        PREFIX / 'share' / 'gz_sonar' / 'models' / 'shipwreck' / 'meshes' / 'hull_visual.glb')
    assert np.ptp(hull.reshape(-1, 3)[:, 2]) == pytest.approx(48.8, abs=0.01)


@pytest.fixture
def box_wreck(tmp_path):
    """
    Return a model directory whose wreck is one box, and where the world puts it.

    2 m along x, 1 m along y and 0.6 m high in Gazebo's axes, which is 1,
    0.6 and 2 in glTF's; resting on a seabed at -4 m, centered on (10, 20).
    """
    write_box_glb(tmp_path / 'model' / 'meshes' / 'box.glb', (1.0, 0.6, 2.0))
    return tmp_path / 'model', ('--pose', 10, 20, -3.7, 0, 0, 0, '--seabed', -4)


def box_cloud(swap=False):
    """
    Return soundings around the box wreck, in three groups.

    40 a quarter meter above its top, 10 beside its long side and 0.3 m
    from it, and 30 on the open seabed: 20 of them 0.1 m high, 10 0.2 m low.
    With `swap`, laid out for the box turned a quarter turn.
    """
    along = np.linspace(-0.9, 0.9, 40)
    above = np.column_stack([along, 0.4 * np.sin(7 * along), np.full(40, -3.4 + 0.25)])
    beside = np.column_stack([np.linspace(-0.8, 0.8, 10), np.full(10, 0.5 + 0.3),
                              np.full(10, -3.5)])
    if swap:
        above[:, :2] = above[:, 1::-1]
        beside[:, :2] = beside[:, 1::-1]
    seabed = np.column_stack([np.linspace(20.0, 25.0, 30), np.zeros(30),
                              np.where(np.arange(30) < 20, -3.9, -4.2)])
    return above + [10, 20, 0], beside + [10, 20, 0], seabed + [10, 20, 0]


def test_soundings_are_scored_against_the_wreck_and_the_seabed(box_wreck, tmp_path):
    """Each sounding's error is its distance to the box or the seabed, whichever is nearer."""
    model, where = box_wreck
    ply = write_ply(tmp_path / 'cloud.ply', np.concatenate(box_cloud()))
    out = run_example('compare_wreck.py', ply, model, *where)
    assert out.stdout.splitlines() == [
        REPORT.format(name='over the wreck', count=50, median=0.25, high=0.3, top=0.3),
        REPORT.format(name='open seabed', count=30, median=0.1, high=0.2, top=0.2)]
    # The histogram beside the cloud: 7 by 4 inches at 110 dots per inch.
    picture = read_png(tmp_path / 'cloud_error.png')
    assert picture.shape[:2] == (440, 770) and picture[..., :3].std() > 0.05


def test_the_wreck_is_placed_with_the_yaw_of_its_pose(box_wreck, tmp_path):
    """Turned a quarter turn, the box is under soundings laid out for it turned, not as it was."""
    model, _ = box_wreck
    turned = ('--pose', 10, 20, -3.7, 0, 0, math.pi / 2, '--seabed', -4)
    above, beside, _ = box_cloud(swap=True)
    ply = write_ply(tmp_path / 'turned.ply', np.concatenate([above, beside]))
    out = run_example('compare_wreck.py', ply, model, *turned)
    assert out.stdout.splitlines() == [
        REPORT.format(name='over the wreck', count=50, median=0.25, high=0.3, top=0.3)]
    # Against the box as it was, the soundings past its sides are farther
    # from it: the last ones 0.25 m above its top and 0.4 m out.
    out = run_example('compare_wreck.py', ply, model, '--pose', 10, 20, -3.7, 0, 0, 0,
                      '--seabed', -4)
    assert out.stdout.splitlines()[0].endswith(f'max {math.hypot(0.25, 0.4):.3f} m')


def test_the_margin_sets_which_soundings_count_as_over_the_wreck(box_wreck, tmp_path):
    """With a margin under 0.3 m the soundings beside the box are scored as open seabed."""
    model, where = box_wreck
    ply = write_ply(tmp_path / 'cloud.ply', np.concatenate(box_cloud()))
    out = run_example('compare_wreck.py', ply, model, *where, '--margin', 0.1)
    assert out.stdout.splitlines() == [
        REPORT.format(name='over the wreck', count=40, median=0.25, high=0.25, top=0.25),
        REPORT.format(name='open seabed', count=40, median=0.15, high=0.5, top=0.5)]


def test_a_cloud_clear_of_the_wreck_reports_the_seabed_alone(box_wreck, tmp_path):
    """With no sounding over the wreck there is one line, and still a histogram."""
    model, where = box_wreck
    ply = write_ply(tmp_path / 'clear.ply', box_cloud()[2])
    out = run_example('compare_wreck.py', ply, model, *where)
    assert out.stdout.splitlines() == [
        REPORT.format(name='open seabed', count=30, median=0.1, high=0.2, top=0.2)]
    assert read_png(tmp_path / 'clear_error.png').shape[:2] == (440, 770)


def test_the_shipwreck_model_is_read_and_placed_as_its_world_places_it(tmp_path):
    """By default the wreck is where sonar_shipwreck.sdf puts it: its boiler's shell is found."""
    model = PREFIX / 'share' / 'gz_sonar' / 'models' / 'shipwreck'
    # ground_truth/features.yaml: the boiler is 3.0 m across, its axis fore
    # and aft, centered at (-2, 0, 1.8) in the model's frame. The world's
    # pose is 0 0 -8 with a yaw of 0.6, compare_wreck.py's default.
    yaw = 0.6
    center = np.array([-2.0 * math.cos(yaw), -2.0 * math.sin(yaw), -8.0 + 1.8])
    seabed = [[60.0 + k, 60.0, -7.95] for k in range(5)]
    ply = write_ply(tmp_path / 'wreck.ply', np.array([center, center, *seabed]))
    lines = run_example('compare_wreck.py', ply, model).stdout.splitlines()
    assert lines[1] == REPORT.format(name='open seabed', count=5, median=0.05, high=0.05,
                                     top=0.05)
    assert lines[0].startswith('over the wreck: 2 points, ')
    # From the middle of the boiler to its shell: its radius, less the
    # flats of a cylinder drawn with a few sides.
    assert 1.35 < float(lines[0].split('median ')[1].split(' m')[0]) <= 1.5
