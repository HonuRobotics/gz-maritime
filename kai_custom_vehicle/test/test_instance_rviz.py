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
instance_rviz.py points the package's RViz config at one instance.

rviz.launch.xml runs the script and gives what it prints to rviz2 as the
config to open. Checked here on the config the package installs: the three
things RViz needs for an instance carry its name, nothing else of the config
changes, the script prints the path it wrote and nothing more, and a name
that cannot be a namespace is refused.
"""

from pathlib import Path
import subprocess

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
import pytest
import yaml

BASE = Path(get_package_share_directory('kai_custom_vehicle')) / 'rviz' / 'custom_usv.rviz'
SCRIPT = (Path(get_package_prefix('kai_custom_vehicle'))
          / 'lib' / 'kai_custom_vehicle' / 'instance_rviz.py')


def run(*args):
    """Run the installed script; return the finished process."""
    return subprocess.run([str(SCRIPT), *args], capture_output=True, text=True, timeout=60)


def robot_models(config):
    """Return the RobotModel displays of a parsed RViz config."""
    return [d for d in config['Visualization Manager']['Displays']
            if d.get('Class') == 'rviz_default_plugins/RobotModel']


def test_the_config_written_is_the_instances(tmp_path):
    """Fixed frame, view target, description topic and TF prefix carry the name."""
    out = tmp_path / 'deep' / 'er' / 'boat_b.rviz'
    done = run('--name', 'boat_b', '--config', str(BASE), '--out', str(out))
    assert done.returncode == 0, done.stderr
    # The path and nothing else: the launch file hands it to rviz2 as it is.
    assert done.stdout == str(out)
    manager = yaml.safe_load(out.read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'boat_b/base_link'
    assert manager['Views']['Current']['Target Frame'] == 'boat_b/base_link'
    models = robot_models({'Visualization Manager': manager})
    assert models, 'the base config shows no robot model'
    for model in models:
        assert model['TF Prefix'] == 'boat_b'
        assert model['Description Topic']['Value'] == '/boat_b/robot_description'


def test_nothing_else_of_the_base_config_changes(tmp_path):
    """Put the four values back and the instance's config is the base one."""
    out = tmp_path / 'boat_b.rviz'
    assert run('--name', 'boat_b', '--config', str(BASE), '--out', str(out)).returncode == 0
    base = yaml.safe_load(BASE.read_text())
    written = yaml.safe_load(out.read_text())
    for config in (base, written):
        manager = config['Visualization Manager']
        manager['Global Options']['Fixed Frame'] = None
        manager['Views']['Current']['Target Frame'] = None
        for model in robot_models(config):
            model['TF Prefix'] = None
            model['Description Topic']['Value'] = None
    assert written == base
    # The displays keep their order: RViz draws and lists them in it.
    assert [d.get('Name') for d in written['Visualization Manager']['Displays']] == \
        [d.get('Name') for d in base['Visualization Manager']['Displays']]


@pytest.mark.parametrize('name', ['2boats', 'boat-b', 'boat b', '', 'boat/b'])
def test_a_name_that_cannot_be_a_namespace_is_refused(tmp_path, name):
    """The rule of the spawn launch: letters, digits and underscores, a letter first."""
    out = tmp_path / 'never.rviz'
    done = run('--name', name, '--config', str(BASE), '--out', str(out))
    assert done.returncode != 0
    assert 'invalid instance name' in done.stderr
    assert done.stdout == '' and not out.exists()


def test_the_three_arguments_are_all_needed(tmp_path):
    """Leaving one out ends with which one."""
    done = run('--name', 'boat_b', '--config', str(BASE))
    assert done.returncode != 0 and '--out' in done.stderr
