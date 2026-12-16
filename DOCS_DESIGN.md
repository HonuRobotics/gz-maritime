# Documentation design

Design spec for the project-wide documentation refactor: gz-maritime, bluerobotics_models, holybro_models and ehukai, built with the honu-docs template. Draft; sections after Use cases are an outline to be filled in.

Background work lives in `maritime-workspace/notes/documentation/`: the survey of other projects' docs and decisions 1 to 8 (`documentation_example.md`), the assessment of the current docs with architecture decisions 1 to 9 (`current_docs_assessment.md`), and the dependency audit (`dependency_audit.md`).

## Use cases

The audiences, and the user stories the docs must serve. Story IDs (S, V, P) are for tracing pages back to stories in the later sections.

### Simulation users

Groups developing maritime autonomy, from university labs to companies, who are considering the simulator or already using it. Developers: they know ROS 2, Gazebo and Linux well enough to follow a linked prerequisite.

Evaluating:

- S1. As an evaluator, I want to see in a minute what the simulator does and what it looks like, so that I can decide whether it is worth installing.
- S2. As an evaluator, I want to go from a clean machine to a running simulation by copying commands from one page, without asking anyone for help, so that I can try it in an afternoon.
- S3. As an evaluator, I want to know which setup is supported and what the alternatives are, so that I know what I can get help with and what is up to me.

Getting started:

- S4. As a new user, I want to drive a vehicle on the water from ROS 2 and see its topics, so that I can connect my own code to it.
- S5. As a new user, I want to change the sea state, wind and current while the simulation runs, so that I can see how my vehicle responds to conditions.
- S6. As a new user, I want to run my vehicle under an autopilot (ArduPilot, or PX4 for the X500), so that I can test the same flight code the real vehicle runs.

Building on it:

- S7. As a user, I want to put my own vehicle on the ocean, from its description to floating, thrusters and sensors, so that I can simulate the system I am fielding.
- S8. As a user, I want to add sensors (cameras with underwater effects, sonar, acoustic pingers, GPS and IMU), so that my perception and navigation code gets realistic input.
- S9. As a user, I want to use the provided worlds or my own, and put several vehicles in one simulation, so that I can test multi-vehicle scenarios at a realistic site.
- S10. As a user, I want to go from the standard tasks to less common ones by a gradual path, so that I never have to jump from a tutorial straight into the source code.

Looking things up:

- S11. As a user, I want to find an exact detail (a launch argument, a topic name, a plugin parameter) in a reference page, so that I don't have to read the source.
- S12. As a user, I want to understand how a model works (waves, buoyancy, hydrodynamics, sonar) and its limits, so that I can judge whether its fidelity is enough for my purpose.
- S13. As a user, I want to find the fix for a common failure, so that I can get unstuck without filing an issue.
- S14. As a user, I want to know which release and ROS distribution the docs describe and what changed between releases, so that I can upgrade without surprises.

### VRX participants

Student teams preparing for VRX 2027. Developers, though often new to Gazebo or to maritime simulation. The 2027 tasks are not released yet; these stories separate what the docs can serve now from what waits for the tasks.

Now, before the tasks are released:

- V1. As a participant, I want to set up the environment the competition uses, so that my team is ready when the tasks are released.
- V2. As a participant, I want to know what VRX is, its timeline, and where the tasks and rules will be published, so that I know what to prepare and when to come back.
- V3. As a participant, I want to run the competition sites and the competition vehicle, so that my team can start building and practicing before the tasks are out.
- V4. As a participant new to simulation, I want a path of tutorials from the basics to the capabilities the tasks are likely to use (perception, navigation, autopilot), so that my team builds skills in the right order.
- V5. As a participant, I want to know where to ask questions and report problems, so that I get help through the channel the organizers watch.

Once the tasks are released (placeholder):

- V6. As a participant, I want each task's description, its interface (which topics and services my code may use) and how it is scored, so that I build to the rules.
- V7. As a participant, I want to know how to package and submit a solution and test it locally first, so that my submission runs the same way it ran for me.
- V8. As a returning participant, I want earlier competitions (including VRX Classic) kept apart from the current one, so that I don't follow outdated instructions.

### Sponsors

A secondary, indirect audience: they read the same docs as everyone else. Nothing in the docs addresses them or asks for support (survey decision 6).

- P1. As a sponsor, I want to understand from the landing page what the project does and for whom, so that I can see where it fits in maritime autonomy.
- P2. As a sponsor, I want the docs to look like those of a mature project: consistent pages, versioned with releases, release notes, current setup that works, so that I can judge the project's health without asking.
- P3. As a sponsor, I want to see the simulator in use (the VRX competition, the supported vehicles, the competition sites, demonstrations), so that I can see the value it delivers.
- P4. As a sponsor, I want to see how the project's work is cited and built upon, so that I can point to its reach.

### Open questions on the use cases

1. Contributors (the people developing these repos, inside and outside Honu) are implied by several decisions (the style guide, design material under Reference, the contributing pages) but are not a named audience. Add them as a fourth audience with their own stories? Recommend yes, as a small one, so the design has a home for contributor pages without letting them crowd the user path.
2. Instructors (faculty advising VRX teams or using the simulator in a course) are a likely subset of VRX participants and simulation users. Recommend not a separate audience for now; V4 and S10 cover them.

## Outline of the remaining sections

To be filled in after the use cases are agreed.

- Principles: simple things simple, complex things possible; no repetition; link prerequisites rather than teach them; guidelines, not rules.
- Page types and the style guide: Concept, Task, Tutorial, Reference, with their descriptions (honu-docs).
- Site architecture: gz-maritime as the front door and default home; what stays in each repo; ehukai.
- Navigation: how a reader moves from simple to complex, and how each audience enters (still open).
- Setup: the one supported setup page and the autopilot setup pages.
- Competition section: the VRX 2027 placeholder.
- Maturity signals: release notes, citation page, version flyout.
- Mapping: each story (S, V, P) to the pages that serve it.
- Migration: what moves where from the current docs.
