#!/usr/bin/env python3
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
Regenerate the overview picture on the documentation's home page.

One wide view of a boat, an ROV and a drone in one world, above six tiles:
a competition course, waves, wind and current, an underwater camera and two
kinds of sonar. The wide view and three tiles are rendered here, by a camera
sensor in a copy of an installed world; the other three are cut from figures
the tutorials already use, since the wind and current trails are drawn only
by the GUI and the sonar images need a sonar run.

For the picture only: the ROVs and the drones are held in place, and the
shipwreck world is given clear water and loses its flat surface, which would
shade the wreck. The ROV in the wide view is blended in: the water surface is
drawn opaque from above, so the ROV is rendered below it with the surface
taken away, then shown through the water of the wide view.

Needs what gazebo_figures.py needs, plus bluerobotics_models and
holybro_models built.

    python3 docs/_tools/home_figure.py              # render, then compose
    python3 docs/_tools/home_figure.py waves        # one view, then compose
    python3 docs/_tools/home_figure.py --compose    # compose only

The rendered views are kept in $HOME_FIGURE_CACHE, by default
~/.cache/gz_maritime_home_figure.
"""

import os
import re
import subprocess
import sys
import tempfile
import time
import uuid
from math import cos, sin
from pathlib import Path

from PIL import Image as PILImage
from PIL import ImageDraw
from PIL import ImageFilter
from PIL import ImageFont
from PIL import ImageOps

import numpy as np

DOCS = Path(__file__).resolve().parent.parent
OUT = DOCS / 'images' / 'home.jpg'
FIGURES = DOCS / 'how-to' / 'images'
CACHE = Path(os.environ.get('HOME_FIGURE_CACHE',
                            Path.home() / '.cache' / 'gz_maritime_home_figure'))
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'

WIDTH, GAP = 1600, 8
WIDE = (WIDTH, 660)
TILE = ((WIDTH - 2 * GAP) // 3, 304)

BLUEBOAT, BLUEROV2 = 'model://blueboat', 'model://bluerov2'
X500 = 'model://x500'


def ahead(_camera, _forward, _left, _z, _turn, _pitch=0):
    """Return a pose placed relative to a camera's (x, y, yaw)."""
    x, y, yaw = _camera
    return (f'{x + _forward * cos(yaw) - _left * sin(yaw):.3f} '
            f'{y + _forward * sin(yaw) + _left * cos(yaw):.3f} '
            f'{_z} 0 {_pitch} {yaw + _turn:.3f}')


BAY = (-50, 8.6, 0.62)
COURSE = (-53.2, -2.6, 1.0)
WRECK = (12, -9, 2.4981)

# name: world (package, file), vehicles (uri, name, pose, held in place), sea
# state, camera pose and FOV, picture size, and the simulation time [s].
VIEWS = {
    'vehicles': {
        'world': ('kai_gazebo', 'marina_bay'),
        'vehicles': [
            (BLUEBOAT, 'blueboat', ahead(BAY, 5.2, 1.35, 0.05, 2.5), False),
            (X500, 'x500', ahead(BAY, 4.8, 0.27, 1.73, 2.7, 0.08), True),
            (BLUEBOAT, 'blueboat_b', ahead(BAY, 13, 4.2, 0.05, 2.5), False)],
        'sea_state': 1,
        'camera': f'{BAY[0]} {BAY[1]} 1.35 0 0.085 {BAY[2]}',
        'fov': 1.05, 'size': WIDE, 'at': 10,
    },
    # The same view without the water surface, with and without the ROV: what
    # differs between the two is the ROV.
    'submerged': {
        'world': ('kai_gazebo', 'marina_bay'),
        'vehicles': [(BLUEROV2, 'bluerov2',
                      ahead(BAY, 6.0, -0.9, -0.24, 2.6), True)],
        'camera': f'{BAY[0]} {BAY[1]} 1.35 0 0.085 {BAY[2]}',
        'fov': 1.05, 'size': WIDE, 'at': 3, 'surface': False,
    },
    'submerged_background': {
        'world': ('kai_gazebo', 'marina_bay'),
        'vehicles': [],
        'camera': f'{BAY[0]} {BAY[1]} 1.35 0 0.085 {BAY[2]}',
        'fov': 1.05, 'size': WIDE, 'at': 3, 'surface': False,
    },
    'course': {
        'world': ('kai_gazebo', 'robotx_2026'),
        'vehicles': [(BLUEBOAT, 'blueboat', '-49.6 2.8 0.05 0 0 0.6', False),
                     (X500, 'x500', ahead(COURSE, 4.2, -1.3, 2.2, -0.2, 0.05), True)],
        'sea_state': 1,
        'camera': f'{COURSE[0]} {COURSE[1]} 2.8 0 0.2 {COURSE[2]}',
        'fov': 0.95, 'size': TILE, 'at': 10,
    },
    'waves': {
        'world': ('blueboat_gazebo', 'blueboat_waves'),
        'vehicles': [(BLUEBOAT, 'blueboat', '0 0 0.05 0 0 0.4', False)],
        'sea_state': 5,
        'camera': '3.6 -3 1.0 0 0.08 2.45',
        'fov': 0.75, 'size': TILE, 'at': 12,
    },
    'underwater': {
        'world': ('gz_sonar', 'sonar_shipwreck'),
        'vehicles': [(BLUEROV2, 'rov', ahead(WRECK, 2.6, -0.7, -4.05, -2.4),
                      True)],
        'camera': f'{WRECK[0]} {WRECK[1]} -3.6 0 0.2 {WRECK[2]}',
        'fov': 1.05, 'size': TILE, 'at': 5,
        'water': '<jerlov>IB</jerlov><visibility>92</visibility>',
    },
}

# The tiles in reading order: a view above, or a figure and the box to cut
# from it, and the label.
WIDE_LABEL = 'Surface, underwater and aerial vehicles in one world'
TILES = [
    ('course', None, 'Competition courses'),
    ('waves', None, 'Waves'),
    (FIGURES / 'wind-and-current.jpg', (0, 225, 621, 583), 'Wind and current'),
    ('underwater', None, 'Underwater cameras'),
    (FIGURES / 'sonar-imaging.png', None, 'Imaging sonar'),
    (FIGURES / 'sonar-shipwreck-mosaic.png', (92, 85, 606, 381),
     'Sidescan sonar'),
]

CAMERA = """
    <model name="docs_camera">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <sensor name="camera" type="{type}">
          <topic>docs_camera</topic>
          <update_rate>4</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>{fov}</horizontal_fov>
            <image><width>{width}</width><height>{height}</height></image>
            <clip><near>0.05</near><far>5000</far></clip>
          </camera>
          {plugin}
        </sensor>
      </link>
    </model>
"""


def view_world(_view):
    """Return the view's world with its vehicles, camera and water."""
    from ament_index_python.packages import get_package_share_directory
    package, name = _view['world']
    world = (Path(get_package_share_directory(package))
             / 'worlds' / f'{name}.sdf').read_text()
    if 'sea_state' in _view:
        world = re.sub(r'<sea_state>\d</sea_state>',
                       f'<sea_state>{_view["sea_state"]}</sea_state>', world)
    if not _view.get('surface', True):
        world = re.sub(r'<include>\s*<pose>[^<]*</pose>\s*'
                       r'<uri>model://water_surface_day</uri>\s*</include>',
                       '', world)
    extra = ''.join(
        f'<include><uri>{uri}</uri><name>{name}</name><pose>{pose}</pose>'
        + ('<static>true</static>' if held else '') + '</include>'
        for uri, name, pose, held in _view['vehicles'])
    plugin = ''
    if 'water' in _view:
        world = re.sub(r'<model name="water_surface".*?</model>', '', world,
                       flags=re.S)
        extra += ('<plugin filename="gz-maritime-water-optics-system" '
                  'name="gz::sim::maritime::WaterOptics">'
                  f'{_view["water"]}</plugin>')
        plugin = ('<plugin filename="gz-maritime-underwater-camera-system" '
                  'name="gz::sim::maritime::UnderwaterCamera"/>')
    # Twice the size it is shown at, for smooth edges.
    extra += CAMERA.format(
        pose=_view['camera'], fov=_view['fov'], plugin=plugin,
        type='rgbd_camera' if plugin else 'camera',
        width=2 * _view['size'][0], height=2 * _view['size'][1])
    return world.replace('</world>', extra + '</world>', 1)


def render(_name):
    """Run the view's world and keep the first frame at its capture time."""
    from gz.msgs.image_pb2 import Image
    from gz.transport import Node
    view = VIEWS[_name]
    frames = []

    def on_image(_msg):
        stamp = _msg.header.stamp.sec + _msg.header.stamp.nsec / 1e9
        if not frames and stamp >= view['at']:
            frames.append(_msg)

    node = Node()
    # A plain camera publishes on its <topic>; an rgbd_camera adds /image,
    # and the underwater camera its own output beside it.
    node.subscribe(Image, '/docs_camera/underwater/image'
                   if 'water' in view else '/docs_camera', on_image)
    with tempfile.TemporaryDirectory() as tmp:
        world_file = Path(tmp) / f'{_name}.sdf'
        world_file.write_text(view_world(view))
        server = subprocess.Popen(['gz', 'sim', '-s', '-r', str(world_file)],
                                  stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL)
        try:
            deadline = time.time() + 240
            while not frames and time.time() < deadline:
                time.sleep(0.5)
        finally:
            server.terminate()
            server.wait(timeout=30)
    if not frames:
        sys.exit(f'{_name}: no frame within 240 s')
    CACHE.mkdir(parents=True, exist_ok=True)
    PILImage.frombytes('RGB', (frames[0].width, frames[0].height),
                       frames[0].data).save(CACHE / f'{_name}.png')
    print(f'{_name}: rendered')


def labelled(_image, _size, _label):
    """Return the picture at its size, with its label on the upper left."""
    image = ImageOps.fit(_image.convert('RGB'), _size, PILImage.LANCZOS)
    font = ImageFont.truetype(FONT, 28)
    band = PILImage.new('RGBA', image.size)
    draw = ImageDraw.Draw(band)
    width = draw.textlength(_label, font=font)
    draw.rectangle((0, 0, width + 32, 52), fill=(12, 27, 42, 205))
    draw.text((16, 26), _label, font=font, fill='white', anchor='lm')
    return PILImage.alpha_composite(image.convert('RGBA'), band).convert('RGB')


def seen_through_water(_water, _below, _background):
    """Return the water picture with what is below it showing through."""
    water, below, background = (
        np.asarray(i.convert('RGB'), dtype=float)
        for i in (_water, _below, _background))
    shape = np.abs(below - background).max(axis=2) > 12
    # The turning wheel differs too; what is under water is near the camera.
    shape[:shape.shape[0] // 2] = False
    rows = np.flatnonzero(shape.any(axis=1))
    top, bottom = rows[0], rows[-1]
    # Ripples: each row shifts sideways, more the deeper it is.
    y = np.arange(shape.shape[0])
    depth = np.clip((y - top) / (bottom - top), 0, 1)
    shift = np.rint((2 + 3 * depth) * np.sin(y / 5.0)).astype(int)
    for row in range(top, bottom + 1):
        below[row] = np.roll(below[row], shift[row], axis=0)
        shape[row] = np.roll(shape[row], shift[row])
    mask = PILImage.fromarray((shape * 255).astype('uint8'))
    mask = np.asarray(mask.filter(ImageFilter.GaussianBlur(2)), dtype=float)
    # The deeper, the less of it reaches the camera; red goes first.
    strength = (mask / 255 * (0.72 - 0.42 * depth)[:, None])[..., None]
    tinted = below * np.array([0.45, 0.80, 0.95])
    return PILImage.fromarray(
        (water * (1 - strength) + tinted * strength).astype('uint8'))


def compose():
    """Lay the wide view and the tiles out as one picture."""
    rows = (len(TILES) + 2) // 3
    sheet = PILImage.new(
        'RGB', (WIDTH, WIDE[1] + rows * (TILE[1] + GAP)), 'white')
    wide = seen_through_water(*(
        PILImage.open(CACHE / f'{name}.png')
        for name in ('vehicles', 'submerged', 'submerged_background')))
    sheet.paste(labelled(wide, WIDE, WIDE_LABEL), (0, 0))
    for index, (source, box, label) in enumerate(TILES):
        image = PILImage.open(source if isinstance(source, Path)
                              else CACHE / f'{source}.png')
        if box:
            image = image.crop(box)
        sheet.paste(labelled(image, TILE, label),
                    (index % 3 * (TILE[0] + GAP),
                     WIDE[1] + GAP + index // 3 * (TILE[1] + GAP)))
    sheet.save(OUT, quality=86, optimize=True)
    print(OUT.relative_to(DOCS))


def main():
    """Render the views named on the command line, or all, and compose."""
    os.environ['GZ_PARTITION'] = f'docs_home_{uuid.uuid4().hex[:8]}'
    if sys.argv[1:] != ['--compose']:
        for name in sys.argv[1:] or VIEWS:
            render(name)
    compose()


if __name__ == '__main__':
    main()
