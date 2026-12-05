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
generate_water_mesh.py, the generator of the water surface's mesh.

The mesh of the water_surface model is what the generator writes with its
defaults, apart from the date. A small plane is then checked value by value:
the grid, the texture coordinates across it, and triangles that face up, as
the shader that displaces them and the lidar that sees them expect.
"""

import importlib.util
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'tools' / 'generate_water_mesh.py'
MESH = PACKAGE / 'share' / 'models' / 'water_surface' / 'meshes' / 'water.dae'
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}

spec = importlib.util.spec_from_file_location('generate_water_mesh', SCRIPT)
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


def undated(text):
    """Return a COLLADA document without the times it was written at."""
    return re.sub(r'<(created|modified)>[^<]*</\1>', '', text)


def read(text):
    """Return the positions, the texture coordinates and the triangles of a document."""
    mesh = ET.fromstring(text).find('.//c:mesh', NS)

    def floats(source, width):
        array = mesh.find(f"c:source[@id='{source}']/c:float_array", NS)
        values = [float(v) for v in array.text.split()]
        assert int(array.get('count')) == len(values)
        accessor = mesh.find(f"c:source[@id='{source}']//c:accessor", NS)
        assert int(accessor.get('count')) * int(accessor.get('stride')) == len(values)
        return [tuple(values[i:i + width]) for i in range(0, len(values), width)]

    triangles = mesh.find('c:triangles', NS)
    p = [int(v) for v in triangles.find('c:p', NS).text.split()]
    corners = [tuple(p[i:i + 3]) for i in range(0, len(p), 3)]
    assert int(triangles.get('count')) * 3 == len(corners)
    return (floats('WaterPlane-POSITION', 3), floats('WaterPlane-UV0', 2),
            floats('WaterPlane-Normal0', 3),
            [corners[i:i + 3] for i in range(0, len(corners), 3)])


def test_the_mesh_of_the_model_is_what_the_defaults_write():
    """200 m at 1 m: the model's mesh, but for the date it was written."""
    assert undated(tool.generate_collada(200.0, 200)) == undated(MESH.read_text())


def test_a_plane_of_two_segments_value_by_value():
    """Nine vertices 1 m apart about the origin, rows along x, and UV from 0 to 1."""
    positions, uvs, normals, triangles = read(tool.generate_collada(2.0, 2))
    assert positions == [(x, y, 0.0) for y in (-1.0, 0.0, 1.0) for x in (-1.0, 0.0, 1.0)]
    assert uvs == [(u, v) for v in (0.0, 0.5, 1.0) for u in (0.0, 0.5, 1.0)]
    assert normals == [(0.0, 0.0, 1.0)]
    # Each corner is (position, normal, uv): one normal for all, uv as the position.
    assert all(corner == (corner[0], 0, corner[0]) for t in triangles for corner in t)
    assert [tuple(corner[0] for corner in t) for t in triangles] == [
        (0, 1, 4), (0, 4, 3), (1, 2, 5), (1, 5, 4),
        (3, 4, 7), (3, 7, 6), (4, 5, 8), (4, 8, 7)]


@pytest.mark.parametrize('size, segments', ((2.0, 2), (10.0, 4), (3.0, 1)))
def test_every_triangle_faces_up_and_they_cover_the_plane(size, segments):
    """Counter clockwise seen from above, and their areas add up to the plane's."""
    positions, _, _, triangles = read(tool.generate_collada(size, segments))
    assert len(positions) == (segments + 1) ** 2 and len(triangles) == 2 * segments ** 2
    total = 0.0
    for t in triangles:
        (ax, ay, _), (bx, by, _), (cx, cy, _) = (positions[corner[0]] for corner in t)
        twice = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        assert twice > 0
        total += twice / 2
    assert total == pytest.approx(size * size)
    assert {p[0] for p in positions} == {p[1] for p in positions}
    assert min(p[0] for p in positions) == -size / 2 and max(p[0] for p in positions) == size / 2


def test_the_tool_writes_the_file_it_is_asked_for(tmp_path):
    """Run as a user runs it: the file, and a line with what is in it."""
    out = tmp_path / 'small.dae'
    run = subprocess.run(
        [sys.executable, str(SCRIPT), '--size', '10', '--segments', '4', '--out', str(out)],
        capture_output=True, text=True, timeout=60)
    assert run.returncode == 0, run.stderr
    assert run.stdout == f'Wrote {out} (25 verts, 32 tris, 10.0m × 10.0m at 2.500m spacing)\n'
    assert undated(out.read_text()) == undated(tool.generate_collada(10.0, 4))
    assert '<comments>Uniform plane, size=10.0m, segments=4</comments>' in out.read_text()
    assert '<up_axis>Z_UP</up_axis>' in out.read_text()


def test_the_default_output_is_water_dae_where_it_runs(tmp_path):
    """With no arguments: the model's mesh, as water.dae in the working directory."""
    run = subprocess.run([sys.executable, str(SCRIPT)], cwd=tmp_path,
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 0, run.stderr
    assert 'Wrote water.dae (40401 verts, 80000 tris, 200.0m × 200.0m at 1.000m spacing)' \
        in run.stdout
    assert undated((tmp_path / 'water.dae').read_text()) == undated(MESH.read_text())


@pytest.mark.parametrize('segments', ('0', '-3'))
def test_a_plane_with_no_segments_is_refused(tmp_path, segments):
    """It says so, ends with 2 and writes nothing."""
    out = tmp_path / 'none.dae'
    run = subprocess.run([sys.executable, str(SCRIPT), '--segments', segments, '--out', str(out)],
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 2
    assert run.stderr.strip() == '--segments must be >= 1'
    assert not out.exists()
