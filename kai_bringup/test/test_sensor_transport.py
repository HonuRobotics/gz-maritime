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
"""sensor_transport.py: the plugin in the model, its sensors out of the bridge."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import pytest
import yaml

sys.path.insert(0, str(Path(get_package_prefix('kai_bringup')) / 'lib' / 'kai_bringup'))
import sensor_transport  # noqa: E402, I100

MODEL = """\
<?xml version="1.0"?>
<sdf version="1.12">
  <model name="boat">
    <link name="base_link">
      <sensor name="cam" type="camera">
        <topic>/boat/cam/image</topic>
        <camera><camera_info_topic>/boat/cam/camera_info</camera_info_topic>
          <image><width>1920</width><height>1080</height></image></camera>
        <update_rate>20</update_rate>
      </sensor>
      <sensor name="imu" type="imu"><topic>/boat/imu</topic></sensor>
    </link>
    <link name="mast">
      <sensor name="lidar" type="gpu_lidar"><topic>/boat/lidar</topic></sensor>
    </link>
  </model>
</sdf>
"""


def entry(gz, ros, ros_type='sensor_msgs/msg/Image', gz_type='gz.msgs.Image'):
    return {'ros_topic_name': ros, 'gz_topic_name': gz, 'ros_type_name': ros_type,
            'gz_type_name': gz_type, 'direction': 'GZ_TO_ROS'}


BRIDGE = [
    entry('/boat/cam/image', 'cam/image'),
    entry('/boat/cam/camera_info', 'cam/camera_info', 'sensor_msgs/msg/CameraInfo',
          'gz.msgs.CameraInfo'),
    entry('/boat/imu', 'imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
    entry('/boat/lidar/points', 'lidar/points', 'sensor_msgs/msg/PointCloud2',
          'gz.msgs.PointCloudPacked'),
]


@pytest.fixture
def instance(tmp_path):
    (tmp_path / 'model.sdf').write_text(MODEL)
    (tmp_path / 'ros_gz_bridge.yaml').write_text(yaml.safe_dump(BRIDGE))
    return tmp_path


def plugins(path):
    model = ET.parse(path).getroot().find('model')
    return [p for p in model.findall('plugin')
            if p.get('filename') == sensor_transport.PLUGIN_FILE]


def test_bridge_changes_nothing(instance):
    assert sensor_transport.apply(instance / 'model.sdf', instance / 'ros_gz_bridge.yaml',
                                  'boat', 'bridge') == []
    assert (instance / 'model.sdf').read_text() == MODEL
    assert yaml.safe_load((instance / 'ros_gz_bridge.yaml').read_text()) == BRIDGE


@pytest.mark.parametrize('mode', ['cpu', 'gpu'])
def test_the_plugin_takes_the_cameras_and_lidars(instance, mode):
    taken = sensor_transport.apply(instance / 'model.sdf', instance / 'ros_gz_bridge.yaml',
                                   'boat', mode)
    assert sorted(taken) == ['cam', 'lidar']
    [plugin] = plugins(instance / 'model.sdf')
    assert plugin.findtext('mode') == mode
    assert plugin.findtext('storage') == ('cuda' if mode == 'gpu' else None)
    # Only the IMU stays bridged
    left = yaml.safe_load((instance / 'ros_gz_bridge.yaml').read_text())
    assert [e['gz_topic_name'] for e in left] == ['/boat/imu']


def test_a_sensor_bridged_under_another_name_is_refused(instance):
    bridge = BRIDGE[:1] + [entry('/boat/cam/camera_info', 'front/info',
                                 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')]
    (instance / 'ros_gz_bridge.yaml').write_text(yaml.safe_dump(bridge))
    with pytest.raises(sensor_transport.TransportError, match='/boat/front/info'):
        sensor_transport.apply(instance / 'model.sdf', instance / 'ros_gz_bridge.yaml',
                               'boat', 'cpu')
    assert not plugins(instance / 'model.sdf')


def test_default_topics_are_matched_by_link_and_sensor(tmp_path):
    (tmp_path / 'model.sdf').write_text(MODEL.replace('<topic>/boat/cam/image</topic>', ''))
    gz = '/world/w/model/boat/link/base_link/sensor/cam/image'
    (tmp_path / 'ros_gz_bridge.yaml').write_text(yaml.safe_dump([entry(gz, gz)]))
    sensor_transport.apply(tmp_path / 'model.sdf', tmp_path / 'ros_gz_bridge.yaml', 'boat',
                           'cpu')
    assert yaml.safe_load((tmp_path / 'ros_gz_bridge.yaml').read_text()) == []


def test_an_unknown_transport_is_refused(instance):
    with pytest.raises(sensor_transport.TransportError, match='bridge, cpu, gpu'):
        sensor_transport.apply(instance / 'model.sdf', None, 'boat', 'cuda')


def test_every_camera_gets_the_size_and_rate():
    root = ET.fromstring(MODEL)
    assert sensor_transport.set_cameras(root, '1280x720@30') == 1
    cam = root.find('model/link/sensor')
    assert cam.findtext('camera/image/width') == '1280'
    assert cam.findtext('camera/image/height') == '720'
    assert cam.findtext('update_rate') == '30'
    with pytest.raises(sensor_transport.TransportError):
        sensor_transport.set_cameras(root, '1280x720')


def test_the_sensors_of_an_included_vehicle_are_taken(tmp_path):
    # As mount_accessories.py leaves an instance: the vehicle in vehicle.sdf, merged in
    (tmp_path / 'vehicle.sdf').write_text(MODEL)
    (tmp_path / 'model.sdf').write_text(f"""<?xml version="1.0"?>
<sdf version="1.12">
  <model name="boat">
    <include merge="true"><uri>file://{tmp_path / 'vehicle.sdf'}</uri></include>
    <model name="extra"><link name="l">
      <sensor name="range" type="gpu_lidar"><topic>/boat/range</topic></sensor>
    </link></model>
  </model>
</sdf>
""")
    (tmp_path / 'ros_gz_bridge.yaml').write_text(yaml.safe_dump(BRIDGE))
    sensor_transport.edit_cameras(tmp_path / 'model.sdf', '640x480@15')
    taken = sensor_transport.apply(tmp_path / 'model.sdf', tmp_path / 'ros_gz_bridge.yaml',
                                   'boat', 'cpu')
    assert sorted(taken) == ['cam', 'lidar', 'range']
    assert len(plugins(tmp_path / 'model.sdf')) == 1
    assert not plugins(tmp_path / 'vehicle.sdf')
    cam = ET.parse(tmp_path / 'vehicle.sdf').getroot().find('model/link/sensor')
    assert cam.findtext('camera/image/width') == '640'
    left = yaml.safe_load((tmp_path / 'ros_gz_bridge.yaml').read_text())
    assert [e['gz_topic_name'] for e in left] == ['/boat/imu']


@pytest.mark.parametrize('kind', ['wide_angle_camera', 'wideanglecamera', 'boundingbox',
                                  'boundingbox_camera', 'rgbd', 'gpu_ray'])
def test_every_name_of_a_type_the_plugin_makes_is_taken(instance, kind):
    """All of sdformat's names and aliases: with only such a sensor the plugin still goes in."""
    model = MODEL.replace('type="camera"', f'type="{kind}"')
    model = model.replace('name="lidar" type="gpu_lidar"', 'name="lidar" type="imu"')
    (instance / 'model.sdf').write_text(model)
    taken = sensor_transport.apply(instance / 'model.sdf', instance / 'ros_gz_bridge.yaml',
                                   'boat', 'cpu')
    assert taken == ['cam']
    assert len(plugins(instance / 'model.sdf')) == 1


def test_only_a_sensors_own_topics_leave_the_bridge(tmp_path):
    """An IMU under an RGB-D camera's topic keeps its bridge entry; the camera's go."""
    (tmp_path / 'model.sdf').write_text("""<?xml version="1.0"?>
<sdf version="1.12">
  <model name="boat"><link name="base_link">
    <sensor name="zed" type="rgbd_camera"><topic>/boat/zed</topic></sensor>
    <sensor name="zed_imu" type="imu"><topic>/boat/zed/imu</topic></sensor>
    <sensor name="box" type="boundingbox_camera"><topic>/boat/box</topic></sensor>
  </link></model>
</sdf>
""")
    camera = ['/boat/zed/image', '/boat/zed/depth_image', '/boat/zed/points',
              '/boat/zed/camera_info', '/boat/box', '/boat/box_image', '/boat/camera_info']
    others = ['/boat/zed/imu', '/boat/zed/image_extra', '/boat/box/other']
    (tmp_path / 'ros_gz_bridge.yaml').write_text(
        yaml.safe_dump([entry(t, t) for t in camera + others]))
    sensor_transport.apply(tmp_path / 'model.sdf', tmp_path / 'ros_gz_bridge.yaml', 'boat',
                           'cpu')
    left = yaml.safe_load((tmp_path / 'ros_gz_bridge.yaml').read_text())
    assert [e['gz_topic_name'] for e in left] == others


def test_plugins_are_added_to_every_camera():
    root = ET.fromstring(MODEL.replace('<sensor name="imu"', '<sensor name="cam2" type="camera">'
                                       '</sensor><sensor name="imu"'))
    glare = ('<plugin filename="gz-maritime-camera-effects-system" '
             'name="gz::maritime::CameraGlare"><order>1</order></plugin>')
    assert sensor_transport.add_camera_plugins(root, glare + glare) == ['cam', 'cam2']
    for sensor in root.iter('sensor'):
        found = sensor.findall('plugin')
        if sensor.get('type') == 'camera':
            assert [p.get('name') for p in found] == ['gz::maritime::CameraGlare'] * 2
            assert found[0] is not found[1]
            assert found[0].findtext('order') == '1'
        else:
            assert not found
    for bad in ('<plugin', '<order>1</order>', ''):
        with pytest.raises(sensor_transport.TransportError, match='camera plugins'):
            sensor_transport.add_camera_plugins(root, bad)


def test_cameras_are_edited_only_in_the_instance_directory(tmp_path):
    """A camera in a file included from elsewhere is refused, and nothing is written."""
    share = tmp_path / 'share'
    share.mkdir()
    (share / 'vehicle.sdf').write_text(MODEL)
    instance = tmp_path / 'instance'
    instance.mkdir()
    model = f"""<?xml version="1.0"?>
<sdf version="1.12">
  <model name="boat">
    <include merge="true"><uri>file://{share / 'vehicle.sdf'}</uri></include>
    <link name="l"><sensor name="front" type="camera"/></link>
  </model>
</sdf>
"""
    (instance / 'model.sdf').write_text(model)
    with pytest.raises(sensor_transport.TransportError, match='not in the instance directory'):
        sensor_transport.edit_cameras(instance / 'model.sdf', '640x480@15')
    assert (share / 'vehicle.sdf').read_text() == MODEL
    assert (instance / 'model.sdf').read_text() == model
    # An included file without cameras is read, not written, and does not stop the edit
    (share / 'vehicle.sdf').write_text(MODEL.replace('type="camera"', 'type="imu"'))
    sensor_transport.edit_cameras(instance / 'model.sdf', '640x480@15')
    front = ET.parse(instance / 'model.sdf').getroot().find('model/link/sensor')
    assert front.findtext('camera/image/width') == '640'


def test_renders_on_demand_reads_the_installed_plugin(tmp_path, monkeypatch):
    import ament_index_python.packages as packages
    library = tmp_path / 'lib' / f'lib{sensor_transport.PLUGIN_FILE}.so'
    library.parent.mkdir()
    monkeypatch.setattr(packages, 'get_package_prefix', lambda _: str(tmp_path))
    assert sensor_transport.renders_on_demand() is None
    library.write_bytes(b'\0gz::sim::v10::events\0')
    assert sensor_transport.renders_on_demand() is False
    library.write_bytes(b'\0_ZN2gz3sim3v116events17OnDemandRenderTagE\0')
    assert sensor_transport.renders_on_demand() is True
