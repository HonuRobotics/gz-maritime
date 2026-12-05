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
make_seabed.py, the generator of the survey world's seabed.

The mesh in the repository is what the generator writes, byte for byte, so
a change to one without the other fails here. The mesh is then read back
without the generator's help: its extent, its heights against the formula
worked by hand, normals that point up and triangles that face up, all in
Gazebo's frame, which is what the sonar and the survey examples see.
"""

import importlib.util
import json
import math
from pathlib import Path
import struct
import subprocess
import sys

import numpy as np
import pytest

MODEL = Path(__file__).resolve().parents[1] / 'models' / 'survey_seabed'
SCRIPT = MODEL / 'make_seabed.py'
MESH = MODEL / 'meshes' / 'seabed.glb'

spec = importlib.util.spec_from_file_location('make_seabed', SCRIPT)
make_seabed = importlib.util.module_from_spec(spec)
spec.loader.exec_module(make_seabed)


def read_glb(path):
    """Return the positions, normals and triangles of a one mesh GLB."""
    data = path.read_bytes()
    magic, version, total = struct.unpack_from('<III', data, 0)
    assert (magic, version, total) == (0x46546C67, 2, len(data))
    json_length, json_kind = struct.unpack_from('<II', data, 12)
    assert json_kind == 0x4E4F534A and json_length % 4 == 0
    gltf = json.loads(data[20:20 + json_length])
    bin_length, bin_kind = struct.unpack_from('<II', data, 20 + json_length)
    assert bin_kind == 0x004E4942 and bin_length % 4 == 0
    blob = data[28 + json_length:28 + json_length + bin_length]

    def accessor(index, kind, width):
        entry = gltf['accessors'][index]
        view = gltf['bufferViews'][entry['bufferView']]
        return np.frombuffer(blob, kind, entry['count'] * width,
                             view['byteOffset']).reshape(-1, width)

    primitive = gltf['meshes'][0]['primitives'][0]
    return (gltf, accessor(primitive['attributes']['POSITION'], '<f4', 3),
            accessor(primitive['attributes']['NORMAL'], '<f4', 3),
            accessor(primitive['indices'], '<u4', 1).reshape(-1, 3))


def to_gazebo(vectors):
    """Return glTF vectors (+X left, +Y up, +Z forward) in Gazebo's frame."""
    return vectors[:, [2, 0, 1]]


@pytest.mark.parametrize('x, y, z', (
    (0, 0, -8.0),                                        # both swells at zero
    (0, 3.25, -7.7),                                     # the short swell at its crest
    (0, -3.25, -8.3),                                    # and in its trough
    (6.25, -6.25, -8 + 0.6 * math.cos(5 * math.pi / 16)),  # the long swell alone
    (25, 40, -8.0),                                      # a period on in both: flat again
))
def test_the_height_is_two_swells_about_eight_metres_down(x, y, z):
    """A 0.6 m swell of 25 m by 40 m and a 0.3 m one of 13 m across the diagonal."""
    assert make_seabed.height(x, y) == pytest.approx(z, abs=1e-9)


def test_with_arguments_it_prints_the_height_at_each_point():
    """One line per (x, y) pair, to the millimetre, and no mesh is written."""
    before = MESH.stat().st_mtime_ns
    out = subprocess.run([sys.executable, str(SCRIPT), '0', '0', '0', '3.25', '0', '-3.25'],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert out.stdout.splitlines() == ['0.0 0.0 -8.000', '0.0 3.25 -7.700', '0.0 -3.25 -8.300']
    assert MESH.stat().st_mtime_ns == before


def test_the_mesh_in_the_repository_is_what_the_generator_writes(tmp_path, monkeypatch, capsys):
    """Run beside an empty meshes directory, it writes the same bytes and says what it wrote."""
    (tmp_path / 'meshes').mkdir()
    monkeypatch.setattr(make_seabed, '__file__', str(tmp_path / 'make_seabed.py'))
    monkeypatch.setattr(sys, 'argv', ['make_seabed.py'])
    make_seabed.main()
    written = tmp_path / 'meshes' / 'seabed.glb'
    assert written.read_bytes() == MESH.read_bytes()
    assert capsys.readouterr().out == f'{written}: 9801 vertices, 19200 triangles\n'


def test_the_mesh_is_a_one_metre_grid_of_120_by_80_metres():
    """121 by 81 vertices from (-40, -40) to (80, 40) in Gazebo's x and y, each at its height."""
    gltf, positions, _, triangles = read_glb(MESH)
    at = to_gazebo(positions)
    assert len(at) == 121 * 81 and len(triangles) == 120 * 80 * 2
    assert at[:, 0].min() == -40 and at[:, 0].max() == 80
    assert at[:, 1].min() == -40 and at[:, 1].max() == 40
    grid = {(x, y) for x in range(-40, 81) for y in range(-40, 41)}
    assert {(x, y) for x, y in at[:, :2]} == grid
    heights = [make_seabed.height(x, y) for x, y in at[:, :2].astype(float)]
    assert at[:, 2] == pytest.approx(heights, abs=1e-5)
    # The bounds a loader reads without touching the buffer are the real ones.
    bounds = gltf['accessors'][0]
    assert bounds['min'] == pytest.approx(positions.min(axis=0).tolist())
    assert bounds['max'] == pytest.approx(positions.max(axis=0).tolist())


def test_the_normals_are_the_slope_of_the_seabed():
    """Unit vectors, up, tilted against the slope the formula has at each vertex."""
    _, positions, normals, _ = read_glb(MESH)
    at, n = to_gazebo(positions).astype(float), to_gazebo(normals).astype(float)
    assert np.linalg.norm(n, axis=1) == pytest.approx(1, abs=1e-6)
    assert (n[:, 2] > 0.9).all()
    x, y = at[:, 0], at[:, 1]
    k, c = 2 * math.pi, np.cos
    dzdx = (0.6 * k / 25 * c(k * x / 25) * c(k * y / 40) + 0.3 * k / 13 * c(k * (x + y) / 13))
    dzdy = (-0.6 * k / 40 * np.sin(k * x / 25) * np.sin(k * y / 40)
            + 0.3 * k / 13 * c(k * (x + y) / 13))
    assert -n[:, 0] / n[:, 2] == pytest.approx(dzdx, abs=1e-4)
    assert -n[:, 1] / n[:, 2] == pytest.approx(dzdy, abs=1e-4)


def test_every_triangle_faces_up():
    """Counter clockwise seen from above in Gazebo's frame, and none is a sliver."""
    _, positions, _, triangles = read_glb(MESH)
    at = to_gazebo(positions).astype(float)
    a, b, c = (at[triangles[:, i]] for i in range(3))
    facing = np.cross(b - a, c - a)
    assert facing[:, 2] == pytest.approx(1.0)       # twice the area of half a 1 m cell
