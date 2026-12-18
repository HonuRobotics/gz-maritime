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

project = 'Gz Maritime'
copyright = 'Honu Robotics'  # noqa: A001 Sphinx requires this name
html_show_sphinx = False
author = 'Honu Robotics'

extensions = ['sphinx_honu']
honu_github = ('HonuRobotics', 'gz-maritime')

# Anchors for headings down to ###, so a page can link to a section
# (`page.md#section-title`).
myst_heading_anchors = 3

# A plain ```mermaid fence renders as a diagram, so it also previews on
# GitHub and in editors. sphinx-honu does this itself from v0.2.1; drop
# this line once honu-docs main carries it.
myst_fence_as_directive = ['mermaid']

# Old paths of pages moved in the documentation refactor (docs/reference/design/documentation/design.md
# in gz-maritime), so published links keep working. Entries for later moves
# are optional while the project is in active development.
redirects = {
    'design/index': '../explanation/waves.html',
    'design/render-a-ping': '../reference/design/render-a-ping.html',
    'design/sonar': '../reference/design/sonar.html',
    'design/sonar-performance': '../reference/design/sonar-performance.html',
    'getting-started/first-simulation': '../tutorials/first-simulation.html',
    'getting-started/index': '../tutorials/index.html',
    'getting-started/installation': '../tutorials/setup.html',
    'getting-started/requirements': '../tutorials/setup.html',
    'how-to/accessories': '../tutorials/own-vehicle/accessories.html',
    'how-to/acoustic-pingers': '../tutorials/sensors/acoustic-pingers.html',
    'how-to/aquatic-centre': '../tutorials/worlds/aquatic-centre.html',
    'how-to/faq': 'troubleshooting.html',
    'how-to/gazebo-composition': '../tutorials/own-vehicle/gazebo-composition.html',
    'how-to/glare': 'sensors/glare.html',
    'how-to/lens-drops': 'sensors/lens-drops.html',
    'how-to/own-vehicle': '../tutorials/own-vehicle/index.html',
    'how-to/own-world': 'own-world.html',
    'how-to/sensors': '../tutorials/own-vehicle/sensors.html',
    'how-to/several-vehicles': '../tutorials/worlds/several-vehicles.html',
    'how-to/site-worlds': '../tutorials/worlds/site-worlds.html',
    'how-to/sonar-add': 'sensors/sonar-add.html',
    'how-to/sonar-features': 'sensors/sonar-features.html',
    'how-to/sonar-imaging': '../tutorials/sensors/sonar-imaging.html',
    'how-to/sonar-survey': '../tutorials/sensors/sonar-survey.html',
    'how-to/spawn-and-drive': '../tutorials/own-vehicle/spawn-and-drive.html',
    'how-to/underwater-camera': 'sensors/underwater-camera.html',
    'how-to/vehicle-description': '../tutorials/own-vehicle/vehicle-description.html',
    'how-to/wind-and-current': '../tutorials/environment/wind-and-current.html',
    'reference/launch-and-world': 'launch-files.html',
    'vehicles/bluerobotics': 'https://honurobotics.github.io/bluerobotics_models/lyrical/index.html',
    'vehicles/custom-usv': '../reference/vehicles/custom-usv.html',
    'vehicles/holybro': 'https://honurobotics.github.io/holybro_models/lyrical/index.html',
    'vehicles/index': '../reference/vehicles/index.html',
}
