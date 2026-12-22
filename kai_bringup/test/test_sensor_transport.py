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
