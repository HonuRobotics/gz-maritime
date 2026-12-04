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
"""mount_accessories.py: models of their own, mounted on a vehicle instance."""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import pytest
import yaml

LIB = Path(get_package_prefix('kai_bringup')) / 'lib' / 'kai_bringup'
TOOL = LIB / 'mount_accessories.py'
INSTANTIATE = LIB / 'instantiate_vehicle.py'

VEHICLE = """\
<?xml version="1.0"?>
<sdf version="1.12">
  <model name="usv">
    <link name="base_link"/>
    <frame name="mast" attached_to="base_link"><pose>0 0 1 0 0 0</pose></frame>
  </model>
</sdf>
"""
URDF = """\
<?xml version="1.0"?>
<robot name="usv">
  <link name="base_link"/>
  <link name="mast"/>
  <joint name="mast_joint" type="fixed">
    <parent link="base_link"/><child link="mast"/><origin xyz="0 0 1"/>
  </joint>
</robot>
"""
BRIDGE = [{'ros_topic_name': '/usv/cmd', 'gz_topic_name': '/usv/cmd',
           'ros_type_name': 'std_msgs/msg/Float64', 'gz_type_name': 'gz.msgs.Double',
           'direction': 'ROS_TO_GZ'}]
# An accessory as its maker would ship it: topics and frames of its own, a
# mesh next to the file, a custom sensor, a sensor named as its link.
ACCESSORY = """\
<?xml version="1.0"?>
<sdf version="1.12" xmlns:gz="http://gazebosim.org/schema">
  <model name="gadget">
    <pose>9 9 9 0 0 0</pose>
    <link name="body">
      <pose>0 0 0.1 0 0 0</pose>
      <visual name="v"><geometry><mesh><uri>meshes/body.dae</uri></mesh></geometry></visual>
      <sensor name="cam" type="camera">
        <pose degrees="true">0.1 0 0 0 90 0</pose>
        <topic>/somewhere/else</topic>
        <frame_id>its_own</frame_id>
        <camera><image><width>64</width><height>48</height></image></camera>
      </sensor>
      <sensor name="scan" type="gpu_lidar">
        <lidar><scan><vertical><samples>16</samples></vertical></scan></lidar>
      </sensor>
      <sensor name="range" type="gpu_lidar"/>
      <sensor name="ear" type="custom" gz:type="acoustic_receiver"/>
      <sensor name="odd" type="contact"/>
    </link>
    <link name="imu">
      <pose relative_to="body">0 0 0.05 0 0 0</pose>
      <sensor name="imu" type="imu"/>
    </link>
  </model>
</sdf>
"""


@pytest.fixture
def instance(tmp_path):
    """Return an instance directory, as instantiate_vehicle.py leaves one, and a model."""
    directory = tmp_path / 'usv'
    directory.mkdir()
    (directory / 'model.sdf').write_text(VEHICLE)
    (directory / 'robot.urdf').write_text(URDF)
    (directory / 'ros_gz_bridge.yaml').write_text(yaml.safe_dump(BRIDGE))
    model = tmp_path / 'gadget'
    model.mkdir()
    (model / 'model.sdf').write_text(ACCESSORY)
    return directory


def mount(directory, entries, name='usv', check=True):
    listing = directory.parent / 'accessories.yaml'
    listing.write_text(yaml.safe_dump(entries))
    out = subprocess.run([str(TOOL), '--name', name, '--dir', str(directory),
                          '--accessories', str(listing)],
                         capture_output=True, text=True, timeout=60)
    if check:
        assert out.returncode == 0, out.stderr
    return out


GADGET = {'name': 'top', 'model': 'gadget', 'parent': 'mast', 'xyz': '0 0 0.2'}


def test_the_vehicle_model_is_kept_and_merged(instance):
    mount(instance, [GADGET])
    assert (instance / 'vehicle.sdf').read_text() == VEHICLE
    model = ET.parse(instance / 'model.sdf').getroot().find('model')
    assert model.get('name') == 'usv'
    include = model.find('include')
    assert include.get('merge') == 'true'
    assert include.findtext('uri') == f'file://{instance / "vehicle.sdf"}'
    accessory = model.find('model')
    assert accessory.get('name') == 'top'
    # Its own pose is dropped for the mount's, in the parent frame.
    assert accessory.find('pose').get('relative_to') == 'mast'
    assert accessory.find('pose').text.split() == '0 0 0.2 0 0 0'.split()
    joint = model.find('joint')
    assert (joint.get('type'), joint.findtext('parent'), joint.findtext('child')) == \
        ('fixed', 'mast', 'top')
    # A path given relative to the accessory's file still finds its file.
    assert accessory.find('.//mesh/uri').text == str(instance.parent / 'gadget/meshes/body.dae')


def test_sensors_are_named_after_the_robot_and_the_mount(instance):
    mount(instance, [GADGET], name='boat_a')
    sensors = {s.get('name'): s for s in
               ET.parse(instance / 'model.sdf').getroot().iter('sensor')}
    assert sensors['cam'].findtext('topic') == 'boat_a/top/cam/image'
    assert sensors['cam'].findtext('camera/camera_info_topic') == 'boat_a/top/cam/camera_info'
    assert sensors['cam'].findtext('frame_id') == 'boat_a/top_cam'
    assert sensors['scan'].findtext('topic') == 'boat_a/top/scan'
    assert sensors['imu'].findtext('frame_id') == 'boat_a/top_imu'
    # A type with no topics known is named like the rest.
    assert sensors['odd'].findtext('topic') == 'boat_a/top/odd'
    # The custom sensor keeps its type, prefix and all.
    assert 'gz:type="acoustic_receiver"' in (instance / 'model.sdf').read_text()


def test_bridge_entries_follow_the_sensor_types(instance):
    mount(instance, [GADGET])
    entries = yaml.safe_load((instance / 'ros_gz_bridge.yaml').read_text())
    assert entries[0] == BRIDGE[0]
    by_topic = {e['ros_topic_name']: e for e in entries[1:]}
    assert all(e['gz_topic_name'] == e['ros_topic_name'] for e in entries)
    assert set(by_topic) == {
        '/usv/top/cam/image', '/usv/top/cam/camera_info',
        '/usv/top/scan/points',      # sixteen rings: the cloud
        '/usv/top/range',            # one beam: the scan
        '/usv/top/ear', '/usv/top/ear/set', '/usv/top/imu'}
    assert by_topic['/usv/top/scan/points']['ros_type_name'] == 'sensor_msgs/msg/PointCloud2'
    assert by_topic['/usv/top/range']['ros_type_name'] == 'sensor_msgs/msg/LaserScan'
    assert by_topic['/usv/top/ear/set']['direction'] == 'ROS_TO_GZ'
    assert 'lazy' not in by_topic['/usv/top/ear/set']
    assert all(e.get('lazy') for e in entries[1:] if e['direction'] == 'GZ_TO_ROS')


def test_frames_reach_the_urdf(instance):
    mount(instance, [GADGET])
    root = ET.parse(instance / 'robot.urdf').getroot()
    parents = {}
    for joint in root.findall('joint'):
        origin = joint.find('origin')
        parents[joint.find('child').get('link')] = (
            joint.find('parent').get('link'), origin.get('xyz'), origin.get('rpy'))
    assert parents['top'] == ('mast', '0 0 0.2', '0 0 0')
    assert parents['top_body'] == ('top', '0 0 0.1', '0 0 0')
    # A link posed relative to another hangs from it; degrees become radians.
    assert parents['top_imu'] == ('top_body', '0 0 0.05', '0 0 0')
    assert parents['top_cam'][:2] == ('top_body', '0.1 0 0')
    assert float(parents['top_cam'][2].split()[1]) == pytest.approx(1.5708, abs=1e-4)
    # The sensor named as its link shares the link's frame.
    assert [link.get('name') for link in root.findall('link')].count('top_imu') == 1


def test_a_model_that_merges_the_urdf_keeps_the_vehicle_s_own(instance):
    # As kai_custom_vehicle's models do: Gazebo and TF read one URDF. The
    # frames added to it for TF must not come back into Gazebo as links.
    inertial = '<inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"' \
               ' ixy="0" ixz="0" iyz="0"/></inertial>'
    urdf = URDF.replace('<link name="base_link"/>', f'<link name="base_link">{inertial}</link>')
    merging = f"""\
<?xml version="1.0"?>
<sdf version="1.12">
  <model name="usv">
    <include merge="true"><uri>file://{instance / 'robot.urdf'}</uri></include>
  </model>
</sdf>
"""
    (instance / 'robot.urdf').write_text(urdf)
    (instance / 'model.sdf').write_text(merging)
    mount(instance, [GADGET])
    assert (instance / 'vehicle.urdf').read_text() == urdf
    assert (instance / 'vehicle.sdf').read_text() == merging.replace('robot.urdf', 'vehicle.urdf')
    links = [link.get('name') for link in
             ET.parse(instance / 'robot.urdf').getroot().findall('link')]
    assert 'top' in links
    out = subprocess.run(['gz', 'sdf', '-k', str(instance / 'model.sdf')],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0 and 'Valid' in out.stdout, out.stdout + out.stderr


def test_two_mounts_of_one_model(instance):
    mount(instance, [GADGET, dict(GADGET, name='aft', parent='base_link')])
    topics = [e['ros_topic_name'] for e in
              yaml.safe_load((instance / 'ros_gz_bridge.yaml').read_text())]
    assert '/usv/top/imu' in topics and '/usv/aft/imu' in topics
    assert len(topics) == len(set(topics))


@pytest.mark.parametrize('entries, reason', [
    ([dict(GADGET, parent='nowhere')], "no frame 'nowhere'"),
    ([dict(GADGET, model='missing')], 'no such model'),
    ([dict(GADGET, model='model://missing')], 'no such model'),
    ([dict(GADGET, pose='0 0 0')], 'takes'),
    ([GADGET, GADGET], 'must be unique'),
    ([dict(GADGET, name='mast')], 'exist already'),
    ([dict(GADGET, xyz='0 0')], 'not three numbers'),
    ([dict(GADGET, xyz='up a bit')], 'not three numbers'),
    ([dict(GADGET, xyz='nan 0 0')], 'not three numbers'),
    ([dict(GADGET, rpy=[0, 0])], 'not three numbers'),
    ([dict(GADGET, rpy=[0, 'x', 0])], 'not three numbers'),
    ([dict(GADGET, name='my lidar')], 'letters, digits and underscores'),
    ([dict(GADGET, name='a/b')], 'letters, digits and underscores'),
    ([dict(GADGET, name=7)], 'letters, digits and underscores'),
    ([dict(GADGET, name='vehicle')], "not 'vehicle'"),
    ([dict(GADGET, parent=7)], 'is not a string'),
    (GADGET, 'a list of accessories'),
    (['lidar'], 'each accessory is a mapping'),
    ([dict(GADGET, model='pinned')], 'a static model cannot be mounted'),
])
def test_a_refused_list_leaves_the_instance_alone(instance, entries, reason):
    pinned = instance.parent / 'pinned'
    pinned.mkdir()
    (pinned / 'model.sdf').write_text(ACCESSORY.replace('<pose>9 9 9 0 0 0</pose>',
                                                        '<static>true</static>'))
    out = mount(instance, entries, check=False)
    assert out.returncode != 0 and reason in out.stderr, out.stderr
    assert (instance / 'model.sdf').read_text() == VEHICLE
    assert (instance / 'robot.urdf').read_text() == URDF
    assert not (instance / 'vehicle.sdf').exists()
    assert not (instance / 'vehicle.urdf').exists()


def test_instantiate_mounts_them(instance, tmp_path):
    xacro = tmp_path / 'model.sdf.xacro'
    xacro.write_text(VEHICLE.replace(
        '<sdf version="1.12">', '<sdf version="1.12" xmlns:xacro="http://ros.org/wiki/xacro">'))
    urdf = tmp_path / 'usv.urdf'
    urdf.write_text(URDF)
    listing = tmp_path / 'accessories.yaml'
    listing.write_text(yaml.safe_dump([GADGET]))
    out_dir = tmp_path / 'out'
    for _ in range(2):   # A directory used again gives the same files.
        out = subprocess.run(
            [str(INSTANTIATE), '--name', 'usv', '--out-dir', str(out_dir), '--xacro', str(xacro),
             '--urdf', str(urdf), '--accessories', str(listing)],
            capture_output=True, text=True, timeout=120)
        assert out.returncode == 0, out.stderr
        assert 'carrying top' in out.stdout
        links = [link.get('name') for link in
                 ET.parse(out_dir / 'robot.urdf').getroot().findall('link')]
        assert links.count('top') == 1
        topics = [e['ros_topic_name'] for e in
                  yaml.safe_load((out_dir / 'ros_gz_bridge.yaml').read_text())]
        assert topics.count('/usv/top/imu') == 1


def test_a_pose_may_be_a_yaml_list(instance):
    mount(instance, [dict(GADGET, xyz=[0, 0, 0.5], rpy=[0, 0, 1])])
    pose = ET.parse(instance / 'model.sdf').getroot().find('model/model/pose')
    assert pose.text.split() == '0 0 0.5 0 0 1'.split()


def test_a_camera_with_no_camera_element_is_named(instance):
    gadget = instance.parent / 'gadget' / 'model.sdf'
    gadget.write_text(ACCESSORY.replace(
        '<camera><image><width>64</width><height>48</height></image></camera>', ''))
    mount(instance, [GADGET])
    cam = next(s for s in ET.parse(instance / 'model.sdf').getroot().iter('sensor')
               if s.get('name') == 'cam')
    assert cam.findtext('camera/camera_info_topic') == 'usv/top/cam/camera_info'


def test_a_static_vehicle_stays_static(instance):
    (instance / 'model.sdf').write_text(VEHICLE.replace(
        '<model name="usv">', '<model name="usv">\n    <static>true</static>'))
    mount(instance, [GADGET])
    model = ET.parse(instance / 'model.sdf').getroot().find('model')
    assert model.findtext('static') == 'true'


def test_without_a_urdf_the_parent_is_checked_in_the_model(instance):
    (instance / 'robot.urdf').unlink()
    out = mount(instance, [dict(GADGET, parent='nowhere')], check=False)
    assert out.returncode != 0 and "no frame 'nowhere'" in out.stderr, out.stderr
    assert (instance / 'model.sdf').read_text() == VEHICLE
    mount(instance, [GADGET])


def test_an_instance_carrying_accessories_is_refused(instance):
    (instance / 'robot.urdf').unlink()
    mount(instance, [GADGET])
    wrapper = (instance / 'model.sdf').read_text()
    out = mount(instance, [dict(GADGET, name='aft')], check=False)
    assert out.returncode != 0 and 'carries accessories already' in out.stderr, out.stderr
    assert (instance / 'model.sdf').read_text() == wrapper
    assert (instance / 'vehicle.sdf').read_text() == VEHICLE


def test_a_generator_after_a_vehicle_with_accessories_gets_its_own_urdf(instance, tmp_path):
    # A vehicle that merges its URDF leaves vehicle.urdf, which sorts before
    # the generator's.
    xacro = tmp_path / 'model.sdf.xacro'
    xacro.write_text("""\
<?xml version="1.0"?>
<sdf version="1.12" xmlns:xacro="http://ros.org/wiki/xacro">
  <xacro:arg name="urdf_uri" default=""/>
  <model name="usv">
    <include merge="true"><uri>$(arg urdf_uri)</uri></include>
  </model>
</sdf>
""")
    urdf = tmp_path / 'usv.urdf'
    urdf.write_text(URDF)
    listing = tmp_path / 'accessories.yaml'
    listing.write_text(yaml.safe_dump([GADGET]))
    generator = tmp_path / 'generate.py'
    generator.write_text(f"""#!{sys.executable}
import pathlib, sys
out = pathlib.Path(sys.argv[sys.argv.index('--out-dir') + 1])
(out / 'model.sdf').write_text('<sdf version="1.12"><model name="x"/></sdf>')
(out / 'x500.urdf').write_text('<robot name="x500"/>')
""")
    generator.chmod(0o755)
    out_dir = tmp_path / 'v'
    for source in (['--xacro', str(xacro), '--urdf', str(urdf), '--accessories', str(listing)],
                   ['--generator', str(generator)]):
        out = subprocess.run([str(INSTANTIATE), '--name', 'v', '--out-dir', str(out_dir), *source],
                             capture_output=True, text=True, timeout=120)
        assert out.returncode == 0, out.stderr
        if source[0] == '--xacro':
            assert (out_dir / 'vehicle.urdf').is_file()
    assert (out_dir / 'robot.urdf').read_text() == '<robot name="x500"/>'
