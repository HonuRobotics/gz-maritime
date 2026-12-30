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
# this line once docs/requirements.txt pins that release.
myst_fence_as_directive = ['mermaid']
