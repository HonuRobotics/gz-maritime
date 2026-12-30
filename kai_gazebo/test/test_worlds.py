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
The worlds are well formed, pass the SDF check and run headless.

Every world is parsed and checked for the contract the docs state: the
name every command relies on, the systems every vehicle needs, gz-maritime's
buoyancy naming nobody, a wave source, the drawn sea (none indoors) and the
three GUI panels, drawing nothing until asked. The world with no
Fuel model in it, the open sea, also passes the SDF checker with every
include resolved and runs for a few hundred steps without rendering, so a
broken mesh path or a plugin that fails to load shows up here rather than
at the first launch. The site worlds need Fuel (each site's model), a
download on first use that has no place in a unit test; the sites' water, which
ships here, is checked on its own.
"""

import os
from pathlib import Path
import subprocess
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

WORLDS = Path(get_package_share_directory('kai_gazebo')) / 'worlds'
ALL = ('open_water', 'sydney_regatta', 'sydney_regatta_lite', 'benderson_park',
       'benderson_park_lite', 'sand_island', 'sand_island_lite', 'la_spezia', 'la_spezia_lite',
       'marina_bay', 'marina_bay_lite', 'robotx_2026', 'aquatic_centre', 'acoustic_demo',
       'underwater_camera_demo')
# Worlds indoors, whose water is their own model's: no drawn sea.
INDOOR = ('aquatic_centre',)
# Worlds with no Fuel model in them, so they load with no network and no cache.
LOCAL = ('open_water', 'acoustic_demo', 'underwater_camera_demo')
REQUIRED_SYSTEMS = (
    'gz-sim-physics-system', 'gz-sim-user-commands-system',
    'gz-sim-scene-broadcaster-system', 'gz-sim-sensors-system',
    'gz-sim-imu-system', 'gz-sim-magnetometer-system', 'gz-sim-navsat-system',
    'gz-sim-air-pressure-system', 'gz-maritime-buoyancy-system',
    'gz-maritime-wind-system', 'gz-maritime-ocean-current-system',
    'gz-maritime-locator-pinger-world-system', 'gz-maritime-water-optics-system',
)
# The gz_maritime_gui panels every world docks, drawing off (but in the
# acoustic demo, whose point is the locator pinger panel's drawing).
REQUIRED_PANELS = ('OceanCurrentPanel', 'WindPanel', 'ScenarioPanel', 'LocatorPingerPanel')


def sdf_env():
    """Return the gz CLI environment: model:// resolves through SDF_PATH, not the sim path."""
    env = dict(os.environ)
    env['SDF_PATH'] = os.pathsep.join(
        p for p in (env.get('GZ_SIM_RESOURCE_PATH'), env.get('SDF_PATH')) if p)
    return env


@pytest.mark.parametrize('world', ALL)
def test_world_keeps_the_contract(world):
    """Named default, with every system a vehicle needs, buoyancy naming nobody, a sea."""
    root = ET.parse(WORLDS / f'{world}.sdf').getroot()
    w = root.find('world')
    # Every world is named 'default' so /world/default/... commands work on all.
    assert w.get('name') == 'default'
    plugins = {p.get('filename') for p in w.findall('plugin')}
    assert set(REQUIRED_SYSTEMS) <= plugins, set(REQUIRED_SYSTEMS) - plugins
    assert any(f.startswith('gz-sim-waves-') for f in plugins), 'no wave source'
    # The water's optics: a Jerlov type the system knows. A copy of the
    # names in gz_water_optics' table (src/Jerlov.cc), matched without case
    # as the system does.
    optics = next(p for p in w.findall('plugin')
                  if p.get('filename') == 'gz-maritime-water-optics-system')
    assert (optics.findtext('jerlov') or '').upper() in (
        'I', 'IA', 'IB', 'II', 'III', '1C', '3C', '5C', '7C', '9C')
    buoyancy = next(p for p in w.findall('plugin')
                    if p.get('filename') == 'gz-maritime-buoyancy-system')
    assert buoyancy.find('enable_by_default').text == 'false'
    assert buoyancy.find('enable') is None, 'the world must name no vehicle'
    assert w.find('spherical_coordinates/latitude_deg') is not None
    # The GUI docks the current, wind and scenario panels, with no drawing
    # until the user turns it on, so the scene looks as before.
    gui = {p.get('filename'): p for p in w.findall('gui/plugin')}
    assert set(REQUIRED_PANELS) <= set(gui), set(REQUIRED_PANELS) - set(gui)
    for panel in ('OceanCurrentPanel', 'WindPanel'):
        display = gui[panel].find('display')
        assert display is not None and display.text == 'off', f'{panel} draws by default'
    if world != 'acoustic_demo':
        for tag in ('max_range', 'pings', 'readings'):
            draw = gui['LocatorPingerPanel'].find(tag)
            assert draw is None or draw.text == 'false', f'the pinger panel draws {tag} by default'
    uris = [i.find('uri').text for i in w.findall('include')]
    drawn = any(u.startswith('model://water_surface') for u in uris)
    if world in INDOOR:
        # A drawn sea would run through the hall's walls.
        assert not drawn, 'a drawn sea indoors'
    else:
        # The drawn sea is the water surface model, or a site's variant of it.
        assert drawn, 'no drawn sea'


@pytest.mark.parametrize('world', LOCAL)
def test_world_passes_the_sdf_check(world):
    """The SDF checker accepts the world with every include resolved."""
    out = subprocess.run(['gz', 'sdf', '-k', str(WORLDS / f'{world}.sdf')],
                         env=sdf_env(), capture_output=True, text=True, timeout=120)
    assert out.returncode == 0 and 'Valid' in out.stdout + out.stderr, \
        f'{world}:\n{out.stdout[-2000:]}\n{out.stderr[-2000:]}'


@pytest.mark.parametrize('world', LOCAL)
def test_world_runs_headless(world):
    """The server loads the world's models and plugins and steps the world."""
    env = dict(os.environ, GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}')
    out = subprocess.run(['gz', 'sim', '-s', '-r', '--iterations', '200',
                          str(WORLDS / f'{world}.sdf')],
                         env=env, capture_output=True, text=True, timeout=300)
    assert out.returncode == 0, f'{world} did not run:\n{out.stdout[-2000:]}\n{out.stderr[-2000:]}'
    for bad in ('Unable to find', 'Failed to load', 'Error parsing'):
        assert bad not in out.stdout + out.stderr, f'{world}: {bad} in the server output'


def test_robotx_makes_up_late_steps():
    """The competition world, cameras on every vehicle, makes up up to 0.1 s of late steps."""
    root = ET.parse(WORLDS / 'robotx_2026.sdf').getroot()
    catch_up = root.find('world/{http://gazebosim.org/schema}policies/real_time_catch_up')
    assert catch_up is not None and float(catch_up.text) == 0.1


@pytest.mark.parametrize('site', ('sydney_regatta', 'benderson_park', 'sand_island', 'la_spezia'))
def test_site_water_is_sheltered(site):
    """The water draws gz_waves_rendering's mesh, sheltered by its map, fading at its edge."""
    models = Path(get_package_share_directory('kai_gazebo')) / 'models'
    root = ET.parse(models / f'water_surface_{site}' / 'model.sdf').getroot()
    uri = root.find('model/link/visual/geometry/mesh/uri').text
    assert uri == 'model://water_surface/meshes/water.dae'
    share = Path(get_package_share_directory('gz_waves_rendering')) / 'models'
    assert (share / uri.removeprefix('model://')).is_file()
    plugin = root.find('model/link/visual/plugin')
    for texture in ('cubeMap', 'shelterMap'):
        path = plugin.find(f'textures/{texture}').text
        assert (models / f'water_surface_{site}' / path).is_file(), path
    params = plugin.find('shader/parameters')
    assert min(float(v) for v in params.find('shelterSize').text.split()) > 0
    assert params.find('fadeEdges').text == 'true'


@pytest.mark.parametrize('water', ('water_surface_day', 'water_surface_overcast'))
def test_marina_bay_water_has_its_mesh_and_sky(water):
    """Marina Bay's water draws gz_waves_rendering's mesh, reflects its sky, fades at its edge."""
    models = Path(get_package_share_directory('kai_gazebo')) / 'models'
    root = ET.parse(models / water / 'model.sdf').getroot()
    uri = root.find('model/link/visual/geometry/mesh/uri').text
    assert uri == 'model://water_surface/meshes/water.dae'
    share = Path(get_package_share_directory('gz_waves_rendering')) / 'models'
    assert (share / uri.removeprefix('model://')).is_file()
    cube = root.find('model/link/visual/plugin/textures/cubeMap').text
    assert (models / water / cube).is_file(), cube
    params = root.find('model/link/visual/plugin/shader/parameters')
    assert params.find('fadeEdges').text == 'true'
