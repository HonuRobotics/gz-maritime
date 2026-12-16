# Documentation design

Design spec for the project-wide documentation refactor: gz-maritime, bluerobotics_models, holybro_models and ehukai, built with the honu-docs template.

## Use cases

The audiences, and the user stories the docs must serve. Story IDs (S, V, P, C) are for tracing pages back to stories in the later sections.

### Maritime autonomy developers

From graduate students to professional developers: groups developing maritime autonomy, from university labs to companies, who are considering the simulator or already using it to support their development of autonomy applications. They know ROS 2, Gazebo and Linux well enough to follow linked prerequisites.

Evaluating:

- S1. As an evaluator, I want to see in a minute what the simulator does and what it looks like, so that I can decide whether it is worth installing.
- S2. As an evaluator, I want to go from a clean machine to a running simulation by copying commands from one page, without asking anyone for help, so that I can try it in an afternoon.
- S3. As an evaluator, I want to know which setup is supported and what the alternatives are, so that I know what I can get help with and what is up to me.
- S4. As an evaluator, I want the docs to be current, with no stale pages, so that I don't conclude the project is inactive.
- S5. As an evaluator, I want to understand the approach and methods behind each feature, such as which wave, wind and current models are used, whether they are stochastic and how detailed they are, so that I can judge the approach. When the code is the best reference for this, the docs say so and link to it rather than duplicating it. S14 covers going deeper into how a model works.

Getting started:

- S6. As a new user, I want to drive a vehicle on the water from ROS 2 and see its topics, so that I can connect my own code to it.
- S7. As a new user, I want to change the environmental factors that exercise navigation, control and autonomy (sea state, wind, current, visibility and so on) while the simulation runs, so that I can see how my vehicle responds to conditions.
- S8. As a new user, I want to run my vehicle under an autopilot (ArduPilot, or PX4 for the X500), so that I can test the same flight code the real vehicle runs.

Building on it:

- S9. As a user, I want to put my own vehicle on the ocean, from its description to floating, thrusters and sensors, so that I can simulate the system I am fielding.
- S10. As a user, I want to add sensors (cameras with underwater effects, sonar, acoustic pingers, GPS and IMU), so that my perception and navigation code gets realistic input.
- S11. As a user, I want to use the provided worlds or my own, and put several vehicles in one simulation, so that I can test multi-vehicle scenarios at a realistic site.
- S12. As a user, I want a gradual path from the standard tasks to less common ones, so that each step builds on the last. Where the next step really is the source code, the docs say so and point to the right place, rather than leaving me to discover it.

Looking things up (reference):

- S13. As a user, I want to find an exact detail (a launch argument, a topic name, a plugin parameter) in a reference page, so that I don't have to read the source.
- S14. As a user, I want to understand how a model works (waves, buoyancy, hydrodynamics, sonar) and its limits, so that I can judge whether its fidelity is enough for my purpose.
- S15. As a user, I want to find the fix for a common failure, so that I can get unstuck without filing an issue.
- S16. As a user, I want to know which release and ROS distribution the docs describe and what changed between releases, so that I can upgrade without surprises.

### VRX participants

Student teams preparing for VRX 2027. Developers, though often new to Gazebo or to maritime simulation. The 2027 tasks are not released yet; these stories separate what the docs can serve now from what waits for the tasks.

Now, before the tasks are released:

- V1. As a participant, I want to set up the environment the competition uses, so that my team is ready when the tasks are released.
- V2. As a participant, I want to know what VRX is, its timeline, and where the tasks and rules will be published, so that I know what to prepare and when to come back.
- V3. As a participant, I want to run the competition sites and the competition vehicle, so that my team can start building and practicing before the tasks are out. Not ready yet: the docs hold a placeholder until it is.
- V4. As a participant new to simulation, I want a path of tutorials from the basics to the capabilities the tasks are likely to use (perception, navigation, autopilot), so that my team builds skills in the right order.
- V5. As a participant, I want to know where to ask questions and report problems, so that I get help through the channel the organizers watch.

Once the tasks are released (placeholder):

- V6. As a participant, I want each task's description, its interface (which topics and services my code may use) and how it is scored, so that I build to the rules.
- V7. As a participant, I want to know how to package and submit a solution and test it locally first, so that my submission runs the same way it ran for me.
- V8. As a returning participant, I want earlier competitions (including VRX Classic) kept apart from the current one, so that I don't follow outdated instructions.

### Sponsors

A secondary, indirect audience: they read the same docs as everyone else. Nothing in the docs addresses them or asks for support.

- P1. As a sponsor, I want to understand from the landing page what the project does and for whom, so that I can see where it fits in maritime autonomy.
- P2. As a sponsor, I want the docs to look like those of a mature project: consistent pages, versioned with releases, release notes, current setup that works, so that I can judge the project's health without asking.
- P3. As a sponsor, I want to see the simulator in use (the VRX competition, the supported vehicles, the competition sites, demonstrations), so that I can see the value it delivers.
- P4. As a sponsor, I want to see how the project's work is cited and built upon, so that I can point to its reach.

### Contributors

A small audience: the people developing these repos, inside and outside Honu. Served by a short contribution guide, kept out of the user path.

- C1. As a contributor, I want one page on how to propose a change (branch, pull request, the checks it must pass), so that my first contribution goes through without back and forth.
- C2. As a contributor, I want the page types and the style guide in one short place, so that the pages I write or update match the rest.
- C3. As a contributor, I want to find the design references for the part of the code I am changing, so that my change fits the existing design.

### Decisions on the use cases

1. Contributors are a fourth, small audience (C1 to C3), served by a short contribution guide.
2. Instructors are not a separate audience; S12 and V4 cover them.

## Documentation outline

The page tree of the new docs, by site. Each page gives its type (Tutorial, Task, Concept, Reference), the stories it serves, and where its content comes from: an existing page, a merge of several, or new. Paths without a repo name are gz-maritime's `docs/`; BR is bluerobotics_models, HB is holybro_models.

### Navigation

The sidebar is organized by what the reader is trying to do, from simple to complex: Get started, Guides, Competitions, How it works, Reference, Project. The sections line up roughly with the page types (Tutorial, Task, Concept, Reference), but they are named for the reader's goal, and a page sits where a reader would look for it even when its type says otherwise (guidelines, not rules).

The landing page has three entry points: Try the simulator (Get started), VRX 2027 (Competitions) and How it works. Sponsors get no entry point of their own; the landing page and Project serve them. Contributors enter from Project.

Every page ends with a "Next" line pointing one step further along the path, which is what makes the path gradual (S12). Where the next step really is the source code, that line says so and links to it. % CLAUDE: Personally, i rarely use the Next feature as I want to poke around, but I understand beginners might like the guidance.  Still want to have a clear navigation mechanism so users can poke around.

### gz-maritime: the front door

- Home: what the simulator is, a picture, what you get, the three entry points, the supported platform line. Concept. S1, P1, P3. From `index.md`.
- About these docs: one short page on how the docs are organized (survey decision 7). Concept. S12, P2. New.

Get started (the simple path, in order):

1. Set up the workspace: the one supported setup (drydock `maritime` container, `~/maritime_ws`, all four repos cloned), with one paragraph on community-supported alternatives. Tutorial. S2, S3, V1. From BR `quickstarts/setup.md`; replaces `getting-started/requirements.md`, `getting-started/installation.md`, and HB's `installation.md` and `requirements.md`.
2. First simulation: launch a world and the BlueBoat, see it float. Tutorial. S1, S2. From `getting-started/first-simulation.md`; BR and HB first-simulation stubs dropped.
3. Drive a vehicle from ROS 2: thruster commands, topics, a gamepad. Tutorial. S6. From the driving half of `how-to/spawn-and-drive.md`, with a link to BR's teleop guide.
4. Change the conditions: sea state, wind, current and visibility while the simulation runs. Tutorial. S7. New, from the sea-state section of `first-simulation.md`, `how-to/wind-and-current.md` and `how-to/underwater-camera.md`.
5. Add an autopilot (optional):
   - Set up ArduPilot SITL. Tutorial. S8. Merges BR `quickstarts/ardupilot-setup.md` and HB `getting-started/ardupilot-setup.md`.
   - Drive the BlueBoat with ArduRover; dive the BlueROV2 with ArduSub; fly the X500 with ArduPilot. Tutorial. S8. From BR `quickstarts/sitl-blueboat.md`, `quickstarts/sitl-bluerov2.md` and HB `getting-started/ardupilot-first-flight.md`.
   - Set up PX4 SITL and fly the X500 with PX4. Tutorial. S8. From HB `getting-started/px4-setup.md` and `px4-first-flight.md`, moved to `~/maritime_ws` once PX4 is in drydock.

Guides (building on it; each group ordered simple to complex):

- Your own vehicle: overview; describe the vehicle; compose the Gazebo model; spawn and drive; add sensors; mount an accessory. Task, in sequence. S9, S10. From the `how-to/` sequence (`own-vehicle`, `vehicle-description`, `gazebo-composition`, `spawn-and-drive`, `sensors`, `accessories`); the custom USV stays the worked example.
- Sensors: see through the water; rain on the lens; sun glare; imaging sonar; profiling and sidescan sonar survey; add a sonar; sonar features and truth labels; find an acoustic pinger. Task. S10. From the matching `how-to/` pages.
- Environment: waves and sea state; wind and current; visibility. Task. S7. Waves is new (no page today); the others from `how-to/wind-and-current.md` and the water-optics parts of `how-to/underwater-camera.md`.
- Worlds and fleets: sail the competition sites; dive in the aquatic center; use your own world; several vehicles on one ocean. Task. S11. From `how-to/site-worlds.md`, `aquatic-centre.md`, `own-world.md` (merged with BR `walkthroughs/own-world.md`) and `several-vehicles.md` (merged with BR `walkthroughs/namespaces.md` and HB's multi-vehicle section).
- Autopilot missions: a waypoint mission for the BlueBoat; missions for the X500 with ArduPilot and PX4; ArduPilot started from the launch file. Task. S8. From BR `walkthroughs/mission-sitl-boat.md` and HB `how-to/ardupilot-mission.md`, `px4-mission.md`, `ardupilot-launch.md`.
- Troubleshooting. Task. S15. Merges `how-to/faq.md` and BR `walkthroughs/troubleshooting.md`.

Competitions (placeholder until the VRX 2027 tasks are released):

- About VRX 2027: what it is, the timeline, where tasks and rules will be published. Concept. V2. New.
- Prepare now: the tutorial path for teams (links into Get started and Guides) and the competition sites and vehicle (placeholder, not ready yet). Tutorial, mostly links. V1, V3, V4. New.
- Tasks: description, interface and scoring for each task. Reference. V6. Placeholder.
- Submit a solution: package, test locally, submit. Task. V7. Placeholder.
- Past competitions: VRX Classic and earlier, linked, kept apart. Reference. V8. New, links only.

How it works (S5, S14; each page states the approach, the model type, its limits, and links to the code or design document that goes deeper):

- The world and the vehicle: what a world provides, what a vehicle brings, one name per instance, one thruster interface. Concept. S5, S9. From `vehicles/index.md` and the matching sections of `design/index.md`.
- Waves. Concept. S5, S14. From `design/index.md` "The waves", summarizing `WAVES_DESIGN.md`.
- Buoyancy and hydrodynamics. Concept. S5, S14. From `design/index.md` "Buoyancy that follows the waves".
- Wind and ocean current. Concept. S5, S14. New.
- Underwater optics and cameras. Concept. S5, S14. From `design/index.md` "Seeing through the water".
- Sonar. Concept. S5, S14. A short summary of `design/sonar.md`, which moves to Reference > Design.
- Acoustics. Concept. S5, S14. From `design/index.md` "Pingers in the world, receivers on vehicles".

Reference (S13):

- Launch files. Reference. From `reference/launch-and-world.md`.
- Worlds. Reference. From `reference/launch-and-world.md`.
- Plugin parameters: one page per system (buoyancy markup, wind, ocean current, water optics, water pressure, underwater camera, underwater rendering, thruster command). Reference. Split from `reference/launch-and-world.md`.
- Services and topics. Reference. From `reference/launch-and-world.md`.
- Vehicles: a short index linking each vehicle to its manual in its own repo (architecture decision 4). Reference. Replaces `vehicles/bluerobotics.md`, `vehicles/holybro.md`; `vehicles/custom-usv.md` stays as gz-maritime's own vehicle.
- ehukai: what it is, its role in the FFT waves, link to its README. Reference. New, from ehukai's README.
- Design: sonar simulation design; render a ping without Gazebo; sonar performance; the waves design. Reference. C3, S14. From `design/sonar.md`, `render-a-ping.md`, `sonar-performance.md`, and `WAVES_DESIGN.md` once it moves in. The other repo-root plan files stay out until they become designs.

Project:

- Release notes: what changed, per release and distribution. Reference. S16, P2. New. % CLAUDE: Move the release notes out of scope for this effort. 
- Support: the supported setup, what community supported means, where to ask questions and report problems. Concept. S3, V5. New. % CLAUDE: Keep this brief.
- Cite the project. Reference. P4. New.
- Contributing: branch, pull request, the checks a change must pass. Task. C1. From BR `developers/contributing.md`, generalized. % CLAUDE: keep this brief as well.
- Writing the docs: the page types and the style guide. Reference. C2. Lives in honu-docs (architecture decision 6), linked from here. % CLAUDE: Let's discuss.   I think we watnt the style to not be global to honu, but to be local to the project.   Other projects may use other conventions and honu-docs could support all?   Thoughts?

### Vehicle repos: bluerobotics_models and holybro_models

Each keeps only what is specific to its own code (architecture decision 8), in the same skeleton:

- Home: the vehicles, a picture, and a link to the front door for setup and tutorials. Concept. From each `index.md`.
- Vehicles: one manual per vehicle, five pages each: overview, launch and worlds, actuators, sensors, configuration. Reference. S13. BR `vehicles/blueboat/`, `vehicles/bluerov2/`; HB `vehicles/x500/`.
- Guides for this repo's code: BR change the fitted parts, tune the BlueBoat and the BlueROV2 under ArduPilot, teleoperate with a gamepad (`bluerobotics_teleop`). Task. S8, S9. From BR `walkthroughs/`. HB has none yet.
- Reference: BR parts catalog and slots; HB config schema. Reference. S13.
- Design: architecture, parts, slots, buoyancy, Gazebo composition, vehicle parameter derivations, SITL specs, visual asset commissioning. Reference. C3. From BR `developers/design/`, `developers/specs/`, `vehicles/*/parameters.md`, `visual_asset_commission.md`; HB `design/`, `project/*-spec.md`, `vehicles/x500/visual_asset_commission.md`.
- Contributing: add a part; add a sensor part; a link to the front door's contributing page. Task. C1. From BR `developers/add-part.md`, `add-sensor-part.md`.

Moving to the front door: setup, ArduPilot and PX4 setup, the autopilot first runs and missions, own world, several vehicles, troubleshooting, and HB's "PX4 or ArduPilot" page (folded into Add an autopilot). Dropped: the first-simulation stubs, HB's debs section (parked), gz-maritime's per-vehicle pages for other repos' vehicles.

ehukai keeps its README; its Reference page is on the front door (architecture decision 5).

### Coverage

Every story maps to at least one page above except S4 (no stale pages), which no single page can serve. It needs a practice: docs built and checked in CI, setup pages tested against drydock, and stale pages removed during each release. That belongs in the Maturity signals section.

### Decisions on the outline

Agreed 2026-12-16.

1. Navigation is by reader goal: Get started, Guides, Competitions, How it works, Reference, Project, with the page types as guidelines underneath.
2. First simulation uses the BlueBoat. The custom USV stays as the worked example in Your own vehicle.
3. Autopilot missions live in the front door; tuning stays in the vehicle repos.
4. The 5,800-word reference page is split into one page per plugin, each next to that plugin's Concept page.
5. The sonar design stays in the site under Reference > Design, with a short Concept summary in How it works.

## Outline of the remaining sections

To be filled in after the use cases are agreed.

- Principles: simple things simple, complex things possible; no repetition; link prerequisites rather than teach them; guidelines, not rules.
- Page types and the style guide: Concept, Task, Tutorial, Reference, with their descriptions (honu-docs).
- Site architecture: drafted in Documentation outline (sites and what stays in each repo).
- Navigation: proposed in Documentation outline.
- Setup: the one supported setup page and the autopilot setup pages.
- Competition section: the VRX 2027 placeholder.
- Maturity signals: release notes, citation page, version flyout, and the practice that keeps pages current (S4).
- Mapping: each story (S, V, P, C) to the pages that serve it; drafted inline in Documentation outline.
- Migration: what moves where from the current docs.
