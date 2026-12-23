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
"""instantiate_vehicle.py: the instance files for a name, from files or a generator."""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import yaml

TOOL = Path(get_package_prefix('kai_bringup')) / 'lib' / 'kai_bringup' / 'instantiate_vehicle.py'

MODEL_XACRO = """\
<?xml version="1.0"?>
<sdf version="1.12" xmlns:xacro="http://ros.org/wiki/xacro">
  <xacro:arg name="name" default="usv"/>
  <xacro:arg name="urdf_uri" default=""/>
  <model name="$(arg name)">
    <include merge="true"><uri>$(arg urdf_uri)</uri></include>
    <plugin name="p" filename="f"><topic>$(arg name)/motor/cmd</topic></plugin>
  </model>
</sdf>
"""
BRIDGE = [
    {'ros_topic_name': '/clock', 'gz_topic_name': '/clock',
     'ros_type_name': 'rosgraph_msgs/msg/Clock', 'gz_type_name': 'gz.msgs.Clock',
     'direction': 'GZ_TO_ROS'},
    {'ros_topic_name': '/@name@/motor/cmd', 'gz_topic_name': '/@name@/motor/cmd',
     'ros_type_name': 'std_msgs/msg/Float64', 'gz_type_name': 'gz.msgs.Double',
     'direction': 'ROS_TO_GZ'},
]
URDF_XACRO = """\
<?xml version="1.0"?>
<robot name="usv" xmlns:xacro="http://ros.org/wiki/xacro">
  <xacro:property name="w" value="${0.2 + 0.3}"/>
  <link name="base_link"><visual><geometry><box size="1 ${w} 0.3"/></geometry></visual></link>
</robot>
"""


def run(*args, check=True):
    out = subprocess.run([str(TOOL), *args], capture_output=True, text=True, timeout=120)
    if check:
        assert out.returncode == 0, out.stderr
    return out


def source_files(directory):
    model = directory / 'model.sdf.xacro'
    model.write_text(MODEL_XACRO)
    bridge = directory / 'ros_gz_bridge.yaml.in'
    bridge.write_text(yaml.safe_dump(BRIDGE))
    urdf = directory / 'usv.urdf.xacro'
    urdf.write_text(URDF_XACRO)
    return model, bridge, urdf


def test_xacro_sources_render_under_the_name_and_the_bridge_loses_the_clock(tmp_path):
    """The model and URDF xacros render for the name, the bridge is filled in, no clock."""
    model, bridge, urdf = source_files(tmp_path)
    out = tmp_path / 'boat_a'
    run('--name', 'boat_a', '--xacro', str(model), '--bridge', str(bridge),
        '--urdf', str(urdf), '--out-dir', str(out))
    sdf = ET.parse(out / 'model.sdf').getroot()
    assert sdf.find('model').get('name') == 'boat_a'
    assert sdf.find('model/plugin/topic').text == 'boat_a/motor/cmd'
    # The rendered URDF is what the model merges and what the state publisher reads.
    assert sdf.find('model/include/uri').text == f'file://{out / "robot.urdf"}'
    robot = ET.parse(out / 'robot.urdf').getroot()
    assert robot.find('link/visual/geometry/box').get('size') == '1 0.5 0.3'
    entries = yaml.safe_load((out / 'ros_gz_bridge.yaml').read_text())
    assert [e['ros_topic_name'] for e in entries] == ['/boat_a/motor/cmd']
    assert entries[0]['gz_topic_name'] == '/boat_a/motor/cmd'


def test_model_alone_is_enough(tmp_path):
    """A vehicle without a bridge or a URDF yields only model.sdf, and the queries say so."""
    model, _, _ = source_files(tmp_path)
    out = tmp_path / 'boat_a'
    run('--name', 'boat_a', '--xacro', str(model), '--out-dir', str(out))
    assert sorted(p.name for p in out.iterdir()) == ['model.sdf']
    assert run('--name', 'boat_a', '--out-dir', str(out), '--has-bridge').stdout.strip() == 'false'
    assert run('--name', 'boat_a', '--out-dir', str(out), '--has-urdf').stdout.strip() == 'false'
    # A second run with more files, then a third with fewer, leaves nothing stale.
    _, bridge, urdf = source_files(tmp_path)
    run('--name', 'boat_a', '--xacro', str(model), '--bridge', str(bridge),
        '--urdf', str(urdf), '--out-dir', str(out))
    assert run('--name', 'boat_a', '--out-dir', str(out), '--has-urdf').stdout.strip() == 'true'
    run('--name', 'boat_a', '--xacro', str(model), '--out-dir', str(out))
    assert sorted(p.name for p in out.iterdir()) == ['model.sdf']


def fake_generator(directory, urdf='boat.urdf', bridge=True, script='generate.py', sonar=None,
                   sonar_key='/**'):
    """
    Write a generator following the contract: `--name N --out-dir D` fills D.

    It writes model.sdf, a Gazebo flavoured URDF copy, the URDF named `urdf`
    (none when it is None), the bridge config when `bridge` is true, and a
    sonar_bridge.yaml with these gz topics when `sonar` is a list, under
    `sonar_key`, `/**` as the real generators write it.
    """
    lines = [
        f'#!{sys.executable}',
        'import pathlib, sys',
        "name = sys.argv[sys.argv.index('--name') + 1]",
        "out = pathlib.Path(sys.argv[sys.argv.index('--out-dir') + 1])",
        'out.mkdir(parents=True, exist_ok=True)',
        """(out / 'model.sdf').write_text('<model name="%s"/>' % name)""",
    ]
    if bridge:
        lines.append(f"(out / 'ros_gz_bridge.yaml').write_text("
                     f"{yaml.safe_dump(BRIDGE)!r}.replace('@name@', name))")
    if sonar is not None:
        params = {sonar_key: {'ros__parameters': {'gz_topics': sonar}}}
        lines.append(f"(out / 'sonar_bridge.yaml').write_text({yaml.safe_dump(params)!r})")
    if urdf is not None:
        stem = urdf.removesuffix('.urdf')
        lines.append(f"(out / '{stem}.gazebo.urdf').write_text('gazebo flavour, not for TF')")
        lines.append(f"""(out / '{urdf}').write_text('<robot name="%s"/>' % name)""")
    path = directory / script
    path.write_text('\n'.join(lines) + '\n')
    path.chmod(0o755)
    return path


def test_generator_mode_takes_what_the_generator_wrote(tmp_path):
    """The generator's directory is read by convention; the plain URDF is the one kept."""
    script = fake_generator(tmp_path)
    instance = tmp_path / 'boat_b'
    run('--name', 'boat_b', '--generator', str(script), '--out-dir', str(instance))
    assert (instance / 'model.sdf').read_text() == '<model name="boat_b"/>'
    assert (instance / 'robot.urdf').read_text() == '<robot name="boat_b"/>'
    entries = yaml.safe_load((instance / 'ros_gz_bridge.yaml').read_text())
    assert [e['ros_topic_name'] for e in entries] == ['/boat_b/motor/cmd']


def test_a_directory_used_again_takes_the_new_urdf(tmp_path):
    """robot.urdf of an earlier run is not mistaken for the generator's, whatever sorts first."""
    script = fake_generator(tmp_path, urdf='zebra.urdf')
    instance = tmp_path / 'zebra'
    run('--name', 'first', '--generator', str(script), '--out-dir', str(instance))
    run('--name', 'second', '--generator', str(script), '--out-dir', str(instance))
    assert (instance / 'robot.urdf').read_text() == '<robot name="second"/>'


def test_a_directory_used_again_by_another_generator_takes_its_urdf(tmp_path):
    """A URDF another generator left, sorting first, is not taken for this one's."""
    first = fake_generator(tmp_path, urdf='blueboat.urdf', script='blueboat.py')
    second = fake_generator(tmp_path, urdf='x500.urdf', script='x500.py')
    instance = tmp_path / 'v'
    run('--name', 'first', '--generator', str(first), '--out-dir', str(instance))
    run('--name', 'second', '--generator', str(second), '--out-dir', str(instance))
    assert (instance / 'robot.urdf').read_text() == '<robot name="second"/>'


def test_a_directory_used_again_keeps_nothing_the_generator_no_longer_writes(tmp_path):
    """A second run that writes no URDF and no bridge has neither, not the first run's."""
    full = fake_generator(tmp_path, script='full.py')
    bare = fake_generator(tmp_path, urdf=None, bridge=False, script='bare.py')
    instance = tmp_path / 'v'
    run('--name', 'first', '--generator', str(full), '--out-dir', str(instance))
    run('--name', 'second', '--generator', str(bare), '--out-dir', str(instance))
    for query in ('--has-urdf', '--has-bridge'):
        out = run('--name', 'second', '--out-dir', str(instance), query)
        assert out.stdout.strip() == 'false', query
    assert sorted(p.name for p in instance.iterdir()) == ['model.sdf']


def test_sonars_to_bridge_are_said_and_not_kept_for_the_next_run(tmp_path):
    """--has-sonar is true when the generator lists sonars; a run that lists none has none."""
    def has_sonar(name):
        out = run('--name', name, '--out-dir', str(instance), '--has-sonar')
        return out.stdout.strip()

    instance = tmp_path / 'v'
    assert has_sonar('rov') == 'false'
    sonar = fake_generator(tmp_path, script='sonar.py', sonar=['/rov/sonar'])
    run('--name', 'rov', '--generator', str(sonar), '--out-dir', str(instance))
    assert has_sonar('rov') == 'true'
    empty = fake_generator(tmp_path, script='empty.py', sonar=[])
    run('--name', 'rov', '--generator', str(empty), '--out-dir', str(instance))
    assert has_sonar('rov') == 'false'
    run('--name', 'rov', '--generator', str(sonar), '--out-dir', str(instance))
    bare = fake_generator(tmp_path, script='bare.py')
    run('--name', 'rov', '--generator', str(bare), '--out-dir', str(instance))
    assert has_sonar('rov') == 'false'
    assert not (instance / 'sonar_bridge.yaml').exists()
    run('--name', 'rov', '--generator', str(sonar), '--out-dir', str(instance))
    model, _, _ = source_files(tmp_path)
    run('--name', 'rov', '--xacro', str(model), '--out-dir', str(instance))
    assert has_sonar('rov') == 'false'


def test_sonars_count_only_under_a_key_the_bridge_reads(tmp_path):
    """The bridge runs as /<name>/sonar_bridge: a key for another node lists nothing for it."""
    instance = tmp_path / 'v'
    for key, expected in [('/**', 'true'), ('/rov/sonar_bridge', 'true'),
                          ('/**/sonar_bridge', 'true'), ('/*/sonar_bridge', 'true'),
                          ('sonar_bridge', 'false'), ('/sonar_bridge', 'false'),
                          ('/boat/sonar_bridge', 'false'), ('/rov/other', 'false')]:
        script = fake_generator(tmp_path, script='keyed.py', sonar=['/rov/sonar'],
                                sonar_key=key)
        run('--name', 'rov', '--generator', str(script), '--out-dir', str(instance))
        out = run('--name', 'rov', '--out-dir', str(instance), '--has-sonar')
        assert out.stdout.strip() == expected, key


def test_bad_input_is_refused(tmp_path):
    """A name that is not a ROS name, two sources, or a missing file stop with a reason."""
    model, _, _ = source_files(tmp_path)
    out = run('--name', 'boat-b', '--xacro', str(model), '--out-dir', str(tmp_path / 'v'),
              check=False)
    assert out.returncode != 0 and 'invalid instance name' in out.stderr
    out = run('--name', 'boat_b', '--xacro', str(model), '--generator', 'x',
              '--out-dir', str(tmp_path / 'v'), check=False)
    assert out.returncode != 0 and 'exactly one' in out.stderr
    out = run('--name', 'boat_b', '--xacro', str(tmp_path / 'missing.sdf.xacro'),
              '--out-dir', str(tmp_path / 'v'), check=False)
    assert out.returncode != 0 and 'no such file' in out.stderr
