# Documentation refactor, phase 1: review roadmap

For phase 1 of the documentation refactor we attempted contain the scope by limiting the amount of content changes.  The plan is to then do a full content review in Phase 2.   However, to make reorganize did require some edits.  The purpose of this document is to highlight the content changes significant enough for human review as part of Part 1 review.

This document will be removed once we merge the Phase 1 PR, but including it here, temporarily, allows the document to provide direct, live links to the as-built documentation.

This is the roadmap the author used, so including it in the PR as a suggestion.  

The three pull requests go together: [gz-maritime #147](https://github.com/HonuRobotics/gz-maritime/pull/147), [bluerobotics_models #113](https://github.com/HonuRobotics/bluerobotics_models/pull/113) and [holybro_models #31](https://github.com/HonuRobotics/holybro_models/pull/31).

Links on this page go to the pages themselves, including those on the two vehicle sites. Old pages are not linked, since they no longer exist; paths are relative to each repository's `docs/`. This page is for the phase 1 review and is removed when the review is done.

## Review order and depth

| Step | What | Depth | Where |
|---|---|---|---|
| 1 | The design: audiences, structure, decisions, and the guidance for authors | Read closely. This is the main thing under review. | [`reference/design/documentation/design.md`](design.md) |
| 1a | The setup tutorial | Read closely. The one page whose content was rewritten. | [The setup tutorial](#the-setup-tutorial-read-closely) |
| 1b | Which pages are tutorials and which are how-to guides | Read the test in the design, then scan the two section indexes. | [Tutorials and how-to guides](#tutorials-and-how-to-guides-where-pages-were-placed) |
| 2 | The layout: home pages and section indexes of the three sites | Read. They are short, and together they are the map. | [Layout](#2-layout-home-pages-and-section-indexes) |
| 3 | New pages | Read the VRX 2027 pages; skim the rest, which are section indexes. | [New pages](#3-new-pages) |
| 4 | Pages that were dropped | Check the list of what was lost. No need to read the old pages. | [Dropped pages](#4-dropped-pages) |
| 5 | Pages that were split | Skim for page boundaries and titles. The text is unchanged. | [Split pages](#5-split-pages) |
| 6 | Pages that were merged | Skim the appended sections for fit. The text is unchanged. | [Merged pages](#6-merged-pages) |
| 7 | Pages moved with a small edit | Glance at the one edit named for each. | [Moved with small edits](#7-moved-with-small-edits) |
| 8 | Files that are not pages | Glance. Path updates and build settings. | [Files that are not pages](#8-files-that-are-not-pages) |
| 9 | Pages moved or left unchanged | Skip. 46 moved and 20 stayed, with no change to their text. | [Unchanged pages](#9-unchanged-pages-no-review-needed) |

Not under review: page content. Gaps and uneven pages are phase 2, and the known ones are listed under [Left for phase 2](#left-for-phase-2).

## What was checked, and what was not

- All three sites build with warnings treated as errors.
- Links between the three sites resolve in a combined local build.
- "Unchanged" means each page's old and new text were compared with link targets, figure paths and `toctree` blocks ignored, since every move changes those. A page listed as unchanged has no other difference.
- For the two split pages, every line of the original is in one of the new pages, apart from the headings noted under [Split pages](#5-split-pages).
- Not yet done: the tutorials have not been re-run from a clean workspace since the move, and the rewritten setup page has not been followed end to end on a host install.
- Not yet done: three C++ tests that read a docs page were given the page's new path ([Files that are not pages](#8-files-that-are-not-pages)) and have not been compiled or run since.

## 1. The design

[`reference/design/documentation/design.md`](design.md) is the design description: who the docs are for, the four kinds of page, how the three sites divide the material, and the decisions with their reasons. It ends with three open questions for reviewers. If the design changes, the layout follows, so this is the place to start.

## The setup tutorial: read closely

[`tutorials/setup.md`](../../../tutorials/setup.md) is the one page whose content was rewritten, after the team decision of 2026-12-16 on the development environment. It is a source install with stated minimum requirements (Ubuntu 26.04, and ROS 2 Lyrical and Gazebo Jetty from binary packages), and it offers the drydock container as one option. It was assembled from the bluerobotics_models `quickstarts/setup.md` (workspace, clone, build, drydock) and gz-maritime's old `getting-started/requirements.md` and `installation.md` (requirements table, `rosdep`, check).

## Tutorials and how-to guides: where pages were placed

After the first restructure, the pages under How-to guides were sorted again with the test in the design ([Tutorial or how-to guide](design.md#tutorial-or-how-to-guide)). Sixteen moved to Tutorials with their text unchanged: the Your own vehicle series, the two sonar walkthroughs, the acoustic pinger page, wind and current, the competition sites, the aquatic centre, several vehicles, and the three waypoint missions. How-to guides keeps the sensor pages for your own vehicle, Use your own world, ArduPilot with the launch and Troubleshooting. The old-page columns below show where each page was before the refactor; the links show where it is now.

Worth a reviewer's opinion: whether each page sits on the right side of that test. The pages that do not fit cleanly are listed in the design under phase 2.

## 2. Layout: home pages and section indexes

Rewritten for the new sections. Each is short.

| Site | Page | What changed |
|---|---|---|
| gz-maritime | [`index.md`](../../../index.md) | "Quick start" (a host install) replaced by three places to start and a table of the sections; new sidebar |
| gz-maritime | [`tutorials/index.md`](../../../tutorials/index.md) | Section index, rewritten for the new section |
| gz-maritime | [`how-to/index.md`](../../../how-to/index.md) | Section index, rewritten for the new groups |
| bluerobotics_models | [bluerobotics_models: `how-to/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/index.html) | Section index, rewritten |
| bluerobotics_models | [bluerobotics_models: `design/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/index.html) | Section index, rewritten |
| gz-maritime | [`reference/vehicles/index.md`](../../vehicles/index.md) | Vehicle table stays; "What a world provides, what a vehicle brings" moved to `explanation/world-and-vehicle.md` |
| holybro_models | [holybro_models: `how-to/index.md`](https://honurobotics.github.io/holybro_models/lyrical/how-to/index.html) | "Several vehicles" moved to the front door; links to the autopilot pages now point there |
| gz-maritime | [`reference/index.md`](../../index.md) | Page list for the new Reference section |
| bluerobotics_models | [bluerobotics_models: `index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/index.html) | "Where to start" and the sidebar rewritten; setup and tutorials point to gz-maritime |
| holybro_models | [holybro_models: `design/index.md`](https://honurobotics.github.io/holybro_models/lyrical/design/index.html) | List of the specs and the asset commission added |
| holybro_models | [holybro_models: `index.md`](https://honurobotics.github.io/holybro_models/lyrical/index.html) | "Where to start" added; sidebar rewritten |

The gz-maritime sidebar is Home, Tutorials, How-to guides, Explanation, Reference, Competitions. The vehicle sites are Home, Vehicles, How-to guides, Reference, Design, Contributing.

## 3. New pages

Written in phase 1.

| Page | What it is |
|---|---|
| [`reference/design/documentation/design.md`](design.md) | The design. Read closely. |
| [`competitions/index.md`](../../../competitions/index.md) | Section index. |
| [`competitions/vrx-2027.md`](../../../competitions/vrx-2027.md) | What VRX 2027 is and where announcements appear. Read. |
| [`competitions/prepare.md`](../../../competitions/prepare.md) | What a team can do before the tasks are out. Read. |
| [`competitions/tasks.md`](../../../competitions/tasks.md) | Placeholder. |
| [`competitions/submit.md`](../../../competitions/submit.md) | Placeholder. |
| [`competitions/past.md`](../../../competitions/past.md) | Links to earlier competitions. |
| [`tutorials/autopilot/index.md`](../../../tutorials/autopilot/index.md) | Section index: a list of its pages. |
| [`tutorials/sensors/index.md`](../../../tutorials/sensors/index.md) | Section index: a list of its pages. |
| [`how-to/sensors/index.md`](../../../how-to/sensors/index.md) | Section index: a list of its pages. |
| [`tutorials/worlds/index.md`](../../../tutorials/worlds/index.md) | Section index: a list of its pages. |
| [`explanation/index.md`](../../../explanation/index.md) | Section index: a list of its pages. |
| [`reference/plugins/index.md`](../../plugins/index.md) | Section index: a list of its pages. |
| [`reference/design/index.md`](../index.md) | Section index: a list of its pages. |
| [`reference/design/documentation/index.md`](index.md) | Section index: a list of its pages. |

The two vehicle repositories each gained an `AGENTS.md` at the repository root, which points to the documentation design.

## 4. Dropped pages

These pages are gone. Check that nothing in them is still needed; what they said that no remaining page says is listed after the table.

| Repository | Old page | Replaced by | Why |
|---|---|---|---|
| gz-maritime | `getting-started/requirements.md` | [`tutorials/setup.md`](../../../tutorials/setup.md) | Its requirements table is now on the setup page; the list of optional repositories is gone |
| gz-maritime | `getting-started/installation.md` | [`tutorials/setup.md`](../../../tutorials/setup.md) | Its steps (clone, `rosdep`, build, check) are now on the setup page |
| gz-maritime | `vehicles/bluerobotics.md` | [bluerobotics_models: `index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/index.html) | The vehicles' own site documents them; the vehicle index links there |
| gz-maritime | `vehicles/holybro.md` | [holybro_models: `index.md`](https://honurobotics.github.io/holybro_models/lyrical/index.html) | The vehicle's own site documents it; the vehicle index links there |
| bluerobotics_models | `quickstarts/index.md` | [`tutorials/index.md`](../../../tutorials/index.md) | Section moved to the front door |
| bluerobotics_models | `quickstarts/first-simulation.md` | [`tutorials/first-simulation.md`](../../../tutorials/first-simulation.md) | Stub; the front door tutorial replaces it |
| bluerobotics_models | `developers/index.md` | [bluerobotics_models: `design/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/index.html) | Section split into Design and Contributing |
| holybro_models | `getting-started/index.md` | [`tutorials/index.md`](../../../tutorials/index.md) | Section moved to the front door |
| holybro_models | `getting-started/installation.md` | [`tutorials/setup.md`](../../../tutorials/setup.md) | Replaced by the one setup page; the debs section is parked |
| holybro_models | `getting-started/requirements.md` | [`tutorials/setup.md`](../../../tutorials/setup.md) | Replaced by the one setup page |
| holybro_models | `getting-started/first-simulation.md` | [`tutorials/first-simulation.md`](../../../tutorials/first-simulation.md) | Stub; the front door tutorial replaces it |
| holybro_models | `getting-started/ardupilot-setup.md` | [`tutorials/autopilot/ardupilot-setup.md`](../../../tutorials/autopilot/ardupilot-setup.md) | Duplicate of the bluerobotics_models page, which already builds ArduCopter; its unique notes are a phase 2 gap |

What the dropped pages said that no remaining page says:

- gz-maritime `getting-started/requirements.md`: the description of bluerobotics_models and holybro_models as optional repositories. The setup page now clones all four.
- gz-maritime `getting-started/installation.md`: the note on `--skip-keys ehukai` for an Ehukai installed outside the workspace.
- gz-maritime `vehicles/bluerobotics.md` and `vehicles/holybro.md`: a one-page introduction to each vehicle family with spawn commands on the open water world and three pictures.
- holybro_models `getting-started/ardupilot-setup.md`: it pinned `ardupilot_gazebo` to a different commit (`f116b03`) from the bluerobotics_models page (`082a0fe`), installed MAVProxy with `pip` instead of ArduPilot's installer, and had "Why these versions" and "Why not ArduPilot's installer" notes.
- holybro_models `getting-started/installation.md`: the debs section (parked).

## 5. Split pages

Two long pages were split. The text moved verbatim, one section per new page; each new page got a title, and a section heading that would have repeated the title was dropped or renamed. Check the page boundaries and the new titles.

| Old page (gz-maritime) | New pages |
|---|---|
| `design/index.md` | [`explanation/waves.md`](../../../explanation/waves.md)<br>[`explanation/world-and-vehicle.md`](../../../explanation/world-and-vehicle.md)<br>[`explanation/buoyancy.md`](../../../explanation/buoyancy.md)<br>[`explanation/optics.md`](../../../explanation/optics.md)<br>[`explanation/sonar.md`](../../../explanation/sonar.md)<br>[`explanation/acoustics.md`](../../../explanation/acoustics.md) |
| `reference/launch-and-world.md` | [`reference/launch-files.md`](../../launch-files.md)<br>[`reference/worlds.md`](../../worlds.md)<br>[`reference/plugins/buoyancy.md`](../../plugins/buoyancy.md)<br>[`reference/plugins/wind.md`](../../plugins/wind.md)<br>[`reference/plugins/ocean-current.md`](../../plugins/ocean-current.md)<br>[`reference/plugins/water-optics.md`](../../plugins/water-optics.md)<br>[`reference/plugins/water-pressure.md`](../../plugins/water-pressure.md)<br>[`reference/plugins/underwater-camera.md`](../../plugins/underwater-camera.md)<br>[`reference/plugins/underwater-rendering.md`](../../plugins/underwater-rendering.md)<br>[`reference/plugins/thruster.md`](../../plugins/thruster.md)<br>[`reference/services-and-topics.md`](../../services-and-topics.md) |

In `reference/plugins/`, the three sections named "Wind", "Ocean current" and "Water optics" (the runtime topics) were renamed "Changing the wind while the simulation runs", "Changing the current…" and "Changing the water…", because each now sits under a page title of the same name. In gz-maritime's `vehicles/index.md`, the section "What a world provides, what a vehicle brings" moved to `explanation/world-and-vehicle.md`.

## 6. Merged pages

One page is the base, unchanged, and the other page's text was appended to it as a section, with its headings one level down.

| Old base page (gz-maritime) | Now at | What was added |
|---|---|---|
| `how-to/own-world.md` | [`how-to/own-world.md`](../../../how-to/own-world.md) | Bluerobotics_models "Run in your own world" appended as the section "The BlueBoat and BlueROV2 in your world" |
| `how-to/several-vehicles.md` | [`tutorials/worlds/several-vehicles.md`](../../../tutorials/worlds/several-vehicles.md) | Two sections appended: bluerobotics_models "Several vehicles and several simulations", and "Several X500s" from holybro_models' how-to index |
| `how-to/faq.md` | [`how-to/troubleshooting.md`](../../../how-to/troubleshooting.md) | Bluerobotics_models troubleshooting appended as the section "BlueBoat and BlueROV2", less two entries this page already had |

The two troubleshooting entries removed as duplicates are "Two simulations interfere with each other" and "robot_state_publisher warns about the root link inertia".

## 7. Moved with small edits

| Repository | Old page | New page | The edit |
|---|---|---|---|
| gz-maritime | `how-to/own-vehicle.md` | [`tutorials/own-vehicle/index.md`](../../../tutorials/own-vehicle/index.md) | Becomes the group index; page list added |
| gz-maritime | `design/sonar.md` | [`reference/design/sonar.md`](../sonar.md) | One path in the text updated |
| bluerobotics_models | `quickstarts/ardupilot-setup.md` | [`tutorials/autopilot/ardupilot-setup.md`](../../../tutorials/autopilot/ardupilot-setup.md) | "quickstart" reworded to "tutorial" in two sentences |
| holybro_models | `getting-started/ardupilot-first-flight.md` | [`tutorials/autopilot/x500-ardupilot.md`](../../../tutorials/autopilot/x500-ardupilot.md) | Workspace path `~/ws` changed to `~/maritime_ws` |
| holybro_models | `getting-started/px4-setup.md` | [`tutorials/autopilot/px4-setup.md`](../../../tutorials/autopilot/px4-setup.md) | Paths changed to `~/maritime_ws`; the note now says it was built and flown in drydock; the `sudo apt install python3-venv` step removed (the container has it) |
| holybro_models | `getting-started/px4-first-flight.md` | [`tutorials/autopilot/x500-px4.md`](../../../tutorials/autopilot/x500-px4.md) | Workspace path `~/ws` changed to `~/maritime_ws` |
| bluerobotics_models | `walkthroughs/mission-sitl-boat.md` | [`tutorials/autopilot/mission-blueboat.md`](../../../tutorials/autopilot/mission-blueboat.md) | "The walkthrough" reworded to "This guide" |
| bluerobotics_models | `developers/contributing.md` | [bluerobotics_models: `contributing/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/contributing/index.html) | Becomes the section index; page list added |
| holybro_models | `project/index.md` | [holybro_models: `contributing/index.md`](https://honurobotics.github.io/holybro_models/lyrical/contributing/index.html) | Section renamed Contributing |

### One sentence changed on eleven pages

Pages that told the reader to run their commands in the drydock container now say "in a shell with the workspace sourced", to agree with the setup tutorial. In gz-maritime: `tutorials/autopilot/ardupilot-setup.md`, `blueboat-ardurover.md` and `bluerov2-ardusub.md`, `how-to/autopilot/mission-blueboat.md`, `how-to/sensors/sonar-imaging.md` and `sonar-survey.md`, and `reference/design/render-a-ping.md`. In bluerobotics_models: `how-to/tune-sitl-boat.md`, `tune-sitl-rov.md`, `design/bluerov2-parameters.md` and `index.md`. Statements of where something was tested still name drydock. Several of these pages are listed below as unchanged; this sentence is their only difference.

## 8. Files that are not pages

| Repository | Files | Change |
|---|---|---|
| all three | `docs/requirements.txt`, `.github/workflows/docs.yml` | The docs build follows honu-docs `main` instead of a release tag while the refactor is under way |
| all three | `docs/conf.py` | A `redirects` list from old page paths to new ones. It has no effect yet: redirects are optional during active development and the honu-docs support for them is not merged |
| all three | `AGENTS.md` | A documentation section: follow the documentation design, write US English, and fix links across the three repositories when a page moves |
| gz-maritime | `gz_water_optics`, `gz_underwater_camera` and `gz_underwater_rendering`: `CMakeLists.txt`, and `gz_water_optics/test/water_optics_core_test.cc` | The tests that check a reference page against the code read the page at its new path, and one looks for a renamed heading. Not compiled or run since |
| gz-maritime | `docs/_tools/*.py`, figure scripts under `docs/reference/design/figures/` | Output paths for generated images |
| gz-maritime | `README.md`, package READMEs, comments in `gz_sonar` sources and tests, `UNDERWATER_CAMERA_PLAN.md` | Paths and links to docs pages |
| bluerobotics_models | `README.md`, `CONTRIBUTING.md`, `RELEASING.md`, package READMEs, two `CMakeLists.txt` comments | Paths and links to docs pages |

Images and figures moved with the pages that use them.

## 9. Unchanged pages: no review needed

### Moved, text unchanged

| Repository | Old page | New page |
|---|---|---|
| gz-maritime | `getting-started/first-simulation.md` | [`tutorials/first-simulation.md`](../../../tutorials/first-simulation.md) |
| gz-maritime | `how-to/vehicle-description.md` | [`tutorials/own-vehicle/vehicle-description.md`](../../../tutorials/own-vehicle/vehicle-description.md) |
| gz-maritime | `how-to/gazebo-composition.md` | [`tutorials/own-vehicle/gazebo-composition.md`](../../../tutorials/own-vehicle/gazebo-composition.md) |
| gz-maritime | `how-to/spawn-and-drive.md` | [`tutorials/own-vehicle/spawn-and-drive.md`](../../../tutorials/own-vehicle/spawn-and-drive.md) |
| gz-maritime | `how-to/sensors.md` | [`tutorials/own-vehicle/sensors.md`](../../../tutorials/own-vehicle/sensors.md) |
| gz-maritime | `how-to/accessories.md` | [`tutorials/own-vehicle/accessories.md`](../../../tutorials/own-vehicle/accessories.md) |
| gz-maritime | `how-to/underwater-camera.md` | [`how-to/sensors/underwater-camera.md`](../../../how-to/sensors/underwater-camera.md) |
| gz-maritime | `how-to/lens-drops.md` | [`how-to/sensors/lens-drops.md`](../../../how-to/sensors/lens-drops.md) |
| gz-maritime | `how-to/glare.md` | [`how-to/sensors/glare.md`](../../../how-to/sensors/glare.md) |
| gz-maritime | `how-to/sonar-imaging.md` | [`tutorials/sensors/sonar-imaging.md`](../../../tutorials/sensors/sonar-imaging.md) |
| gz-maritime | `how-to/sonar-survey.md` | [`tutorials/sensors/sonar-survey.md`](../../../tutorials/sensors/sonar-survey.md) |
| gz-maritime | `how-to/sonar-add.md` | [`how-to/sensors/sonar-add.md`](../../../how-to/sensors/sonar-add.md) |
| gz-maritime | `how-to/sonar-features.md` | [`how-to/sensors/sonar-features.md`](../../../how-to/sensors/sonar-features.md) |
| gz-maritime | `how-to/acoustic-pingers.md` | [`tutorials/sensors/acoustic-pingers.md`](../../../tutorials/sensors/acoustic-pingers.md) |
| gz-maritime | `how-to/wind-and-current.md` | [`tutorials/environment/wind-and-current.md`](../../../tutorials/environment/wind-and-current.md) |
| gz-maritime | `how-to/site-worlds.md` | [`tutorials/worlds/site-worlds.md`](../../../tutorials/worlds/site-worlds.md) |
| gz-maritime | `how-to/aquatic-centre.md` | [`tutorials/worlds/aquatic-centre.md`](../../../tutorials/worlds/aquatic-centre.md) |
| gz-maritime | `design/render-a-ping.md` | [`reference/design/render-a-ping.md`](../render-a-ping.md) |
| gz-maritime | `design/sonar-performance.md` | [`reference/design/sonar-performance.md`](../sonar-performance.md) |
| gz-maritime | `vehicles/custom-usv.md` | [`reference/vehicles/custom-usv.md`](../../vehicles/custom-usv.md) |
| bluerobotics_models | `quickstarts/sitl-blueboat.md` | [`tutorials/autopilot/blueboat-ardurover.md`](../../../tutorials/autopilot/blueboat-ardurover.md) |
| bluerobotics_models | `quickstarts/sitl-bluerov2.md` | [`tutorials/autopilot/bluerov2-ardusub.md`](../../../tutorials/autopilot/bluerov2-ardusub.md) |
| holybro_models | `getting-started/autopilots.md` | [`tutorials/autopilot/x500-px4-or-ardupilot.md`](../../../tutorials/autopilot/x500-px4-or-ardupilot.md) |
| holybro_models | `how-to/ardupilot-mission.md` | [`tutorials/autopilot/mission-x500-ardupilot.md`](../../../tutorials/autopilot/mission-x500-ardupilot.md) |
| holybro_models | `how-to/px4-mission.md` | [`tutorials/autopilot/mission-x500-px4.md`](../../../tutorials/autopilot/mission-x500-px4.md) |
| holybro_models | `how-to/ardupilot-launch.md` | [`how-to/ardupilot-launch.md`](../../../how-to/ardupilot-launch.md) |
| bluerobotics_models | `walkthroughs/change-parts.md` | [bluerobotics_models: `how-to/change-parts.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/change-parts.html) |
| bluerobotics_models | `walkthroughs/tune-sitl-boat.md` | [bluerobotics_models: `how-to/tune-sitl-boat.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/tune-sitl-boat.html) |
| bluerobotics_models | `walkthroughs/tune-sitl-rov.md` | [bluerobotics_models: `how-to/tune-sitl-rov.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/tune-sitl-rov.html) |
| bluerobotics_models | `walkthroughs/teleop.md` | [bluerobotics_models: `how-to/teleop.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/teleop.html) |
| bluerobotics_models | `developers/design/architecture.md` | [bluerobotics_models: `design/architecture.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/architecture.html) |
| bluerobotics_models | `developers/design/buoyancy.md` | [bluerobotics_models: `design/buoyancy.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/buoyancy.html) |
| bluerobotics_models | `developers/design/gazebo-composition.md` | [bluerobotics_models: `design/gazebo-composition.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/gazebo-composition.html) |
| bluerobotics_models | `developers/design/parts.md` | [bluerobotics_models: `design/parts.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/parts.html) |
| bluerobotics_models | `developers/design/slots.md` | [bluerobotics_models: `design/slots.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/slots.html) |
| bluerobotics_models | `developers/specs/SITL_SPEC.md` | [bluerobotics_models: `design/specs/SITL_SPEC.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/specs/SITL_SPEC.html) |
| bluerobotics_models | `developers/specs/SITL_SPEC_CONTEXT.md` | [bluerobotics_models: `design/specs/SITL_SPEC_CONTEXT.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/specs/SITL_SPEC_CONTEXT.html) |
| bluerobotics_models | `developers/binary-install.md` | [bluerobotics_models: `design/binary-install.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/binary-install.html) |
| bluerobotics_models | `vehicles/blueboat/parameters.md` | [bluerobotics_models: `design/blueboat-parameters.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/blueboat-parameters.html) |
| bluerobotics_models | `vehicles/bluerov2/parameters.md` | [bluerobotics_models: `design/bluerov2-parameters.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/bluerov2-parameters.html) |
| bluerobotics_models | `vehicles/blueboat/visual_asset_commission.md` | [bluerobotics_models: `design/blueboat-visual-asset-commission.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/design/blueboat-visual-asset-commission.html) |
| bluerobotics_models | `developers/add-part.md` | [bluerobotics_models: `contributing/add-part.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/contributing/add-part.html) |
| bluerobotics_models | `developers/add-sensor-part.md` | [bluerobotics_models: `contributing/add-sensor-part.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/contributing/add-sensor-part.html) |
| holybro_models | `project/ardupilot-sitl-spec.md` | [holybro_models: `design/ardupilot-sitl-spec.md`](https://honurobotics.github.io/holybro_models/lyrical/design/ardupilot-sitl-spec.html) |
| holybro_models | `project/px4-sitl-spec.md` | [holybro_models: `design/px4-sitl-spec.md`](https://honurobotics.github.io/holybro_models/lyrical/design/px4-sitl-spec.html) |
| holybro_models | `vehicles/x500/visual_asset_commission.md` | [holybro_models: `design/x500-visual-asset-commission.md`](https://honurobotics.github.io/holybro_models/lyrical/design/x500-visual-asset-commission.html) |

### Stayed in place, unchanged

| Repository | Page |
|---|---|
| bluerobotics_models | [bluerobotics_models: `reference/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/reference/index.html) |
| bluerobotics_models | [bluerobotics_models: `reference/parts-catalog.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/reference/parts-catalog.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/blueboat/actuators.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/actuators.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/blueboat/configuration.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/configuration.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/blueboat/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/index.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/blueboat/running.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/running.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/blueboat/sensors.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/sensors.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/bluerov2/actuators.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/bluerov2/actuators.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/bluerov2/configuration.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/bluerov2/configuration.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/bluerov2/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/bluerov2/index.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/bluerov2/running.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/bluerov2/running.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/bluerov2/sensors.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/bluerov2/sensors.html) |
| bluerobotics_models | [bluerobotics_models: `vehicles/index.md`](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/index.html) |
| holybro_models | [holybro_models: `reference/index.md`](https://honurobotics.github.io/holybro_models/lyrical/reference/index.html) |
| holybro_models | [holybro_models: `vehicles/index.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/index.html) |
| holybro_models | [holybro_models: `vehicles/x500/actuators.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/x500/actuators.html) |
| holybro_models | [holybro_models: `vehicles/x500/configuration.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/x500/configuration.html) |
| holybro_models | [holybro_models: `vehicles/x500/index.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/x500/index.html) |
| holybro_models | [holybro_models: `vehicles/x500/running.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/x500/running.html) |
| holybro_models | [holybro_models: `vehicles/x500/sensors.md`](https://honurobotics.github.io/holybro_models/lyrical/vehicles/x500/sensors.html) |

## Left for phase 2

Where phase 1 did less than the design, to keep content changes out of this review. These are known; they do not need to be raised as review comments.

1. "Drive a vehicle from ROS 2" and "Change the conditions" are not separate tutorials yet. First simulation already drives the boat and changes the sea state, and splitting them out means rewriting it.
2. First simulation still uses the custom USV, not the BlueBoat (a content change).
3. The Environment group has one guide. Waves and visibility guides are new pages.
4. Explanation has no wind and ocean current page, and Reference has no ehukai page. Both are new pages.
5. The two ArduPilot setup pages were not merged line by line. The bluerobotics_models page, which already builds ArduCopter, is the one setup; what was unique to the holybro_models page is listed under [Dropped pages](#4-dropped-pages).
6. There is no Support, Contributing or citation page yet (new pages; release notes are out of scope). Where they go is an open question in the design.
7. `WAVES_DESIGN.md` stays at the repository root, linked from Reference > Design.

## Decisions already made

1. There is one ArduPilot setup page, the one from bluerobotics_models, with `ardupilot_gazebo` pinned to `082a0fe`.
2. gz-maritime has no pages of its own for the BlueBoat, BlueROV2 and X500; its vehicle index links to the vehicles' own sites.
3. Redirects for moved pages are not required while the project is in active development. The three sites only need to be consistent with each other.
4. Pages are sorted into Tutorials and How-to guides by the test in the design: end to end for a user on what the project ships, or one task or feature for a developer, with the use cases as the tie-break. The vehicle sites have no Tutorials or Explanation section.
4a. The four main sections and their directories carry the Diátaxis names: Tutorials (`tutorials/`), How-to guides (`how-to/`), Explanation (`explanation/`) and Reference (`reference/`).
5. gz-maritime has no Project section, and no separate style guide: the documentation design is also the guidance for authors.
6. The project is installed from source, described on one page. The environment underneath is up to the developer, who must meet the stated minimum requirements; drydock is an option, not the one supported setup.
7. "About these docs" is a section of the gz-maritime home page, and each sidebar starts with a Home link.
