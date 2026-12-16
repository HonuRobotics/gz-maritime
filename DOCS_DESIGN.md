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

## Outline of the remaining sections

To be filled in after the use cases are agreed.

- Principles: simple things simple, complex things possible; no repetition; link prerequisites rather than teach them; guidelines, not rules.
- Page types and the style guide: Concept, Task, Tutorial, Reference, with their descriptions (honu-docs).
- Site architecture: gz-maritime as the front door and default home; what stays in each repo; ehukai.
- Navigation: how a reader moves from simple to complex, and how each audience enters (still open).
- Setup: the one supported setup page and the autopilot setup pages.
- Competition section: the VRX 2027 placeholder.
- Maturity signals: release notes, citation page, version flyout.
- Mapping: each story (S, V, P, C) to the pages that serve it.
- Migration: what moves where from the current docs.
