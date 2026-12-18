# Documentation design

This document covers how the documentation for the maritime simulation is organized, and why. 

It covers three documentation sites, [gz-maritime](https://github.com/HonuRobotics/gz-maritime), [bluerobotics_models](https://github.com/HonuRobotics/bluerobotics_models) and [holybro_models](https://github.com/HonuRobotics/holybro_models).  The docs are built with the shared [honu-docs](https://github.com/HonuRobotics/honu-docs) tooling. It is also the guide for authors: a new page is one of the four kinds below and follows the [goals](#goals).

## Summary

- The docs are designed around four audiences and their use cases, listed under [Use cases](#use-cases).
- Every page is one of the four [Diátaxis](https://diataxis.fr/) kinds, and the sidebar sections carry those names: Tutorials, How-to guides, Explanation, Reference.
- gz-maritime is the front door. Setup, the tutorials and anything that applies to every vehicle live there. Each vehicle repository documents only its own vehicles.
- The project is installed from source, and one page describes that installation. The environment underneath (Ubuntu, and binary installs of ROS 2 and Gazebo) is up to the developer; the drydock container is one option.
- The work is in two phases. Phase 1 put the existing pages into this structure with as little change to their text as possible. Phase 2 improves the content and fills the gaps.

## Goals

Simple things should be simple, and complex things should be possible. A newcomer finds the standard path without searching, and a reader with an unusual need can still reach the detail.

- Readers are developers. The docs link to prerequisites such as ROS 2, Gazebo and Docker rather than teaching them.
- A fact has one home, and other pages link to it. This keeps the docs cheap to maintain and stops two pages from drifting apart.
- The docs are guidelines for authors, not rules to enforce. A page may depart from them when that serves its reader.
- When the code is the best reference for a detail, the docs say so and link to it rather than restating it.
- The docs show a healthy project by being consistent and current. They do not address sponsors or ask for support.

## Audiences

| Audience | Who they are | What they need first |
|---|---|---|
| Maritime autonomy developers | Graduate students to professional developers, evaluating the simulator or already building on it | See what it does, get it running from one page, then build their own vehicle on it |
| VRX participants | Student teams preparing for VRX 2027, often new to Gazebo | Set up the competition environment now, and find the tasks when they are released |
| Sponsors | A secondary audience that reads the same pages as everyone else | Understand what the project does and see that it is active |
| Contributors | The people developing these repositories | How the docs are organized, and the design behind the code they are changing |

## Structure

### Four kinds of page

The structure follows Diátaxis, which ROS 2 and Gazebo are expected to adopt, so readers meet the same four words here and upstream.

| Section | Oriented toward | What a page does | Use cases |
|---|---|---|---|
| Tutorials | learning | Works through something people do with the simulator, end to end, from a stated starting point to a result | S2, S6 to S11, V1, V4 |
| How-to guides | goals | Addresses one task or feature, for a reader adapting the simulator to their own vehicle, world or code | S12, S15 |
| Explanation | understanding | Says how something works, why it was built that way, and its limits | S5, S14 |
| Reference | information | Holds exact details to look up, and the design documents | S13, C2, C3 |

Diátaxis defines the four kinds as follows.

Tutorial:

> A tutorial is an experience that takes place under the guidance of a tutor. A tutorial is always learning-oriented.

How-to guide:

> How-to guides are directions that guide the reader through a problem or towards a result. How-to guides are goal-oriented.

Explanation:

> Explanation is a discursive treatment of a subject, that permits reflection. Explanation is understanding-oriented.

Reference:

> Reference guides are technical descriptions of the machinery and how to operate it. Reference material is information-oriented.

Two things sit outside the four kinds: the home page, and Competitions.

### Tutorial or how-to guide

The two are easy to confuse, so the project uses this test.

| | Tutorial | How-to guide |
|---|---|---|
| Scope | End to end: a typical experience with the simulator | One task or one feature |
| Reader | Someone using the simulator | A developer or power user |
| Scenario | Runs what the project ships, with a result the page can promise | Changes something the reader owns |

When these point different ways, the [use cases](#use-cases) decide. An activity that is one of the named stories (drive a vehicle, change the conditions, run under an autopilot, your own vehicle, add sensors, worlds and several vehicles, prepare for VRX) is a tutorial. Anything else is a how-to guide.

A site does not need all four kinds. The vehicle sites have no Tutorials or Explanation section: their how-to pages are recipes for one vehicle's packages, and the tutorials and explanation live in gz-maritime.

### Three sites, one front door

```mermaid
graph LR
  GZ["gz-maritime (front door)<br/>Tutorials, How-to guides,<br/>Explanation, Reference,<br/>Competitions"]
  BR["bluerobotics_models<br/>BlueBoat and BlueROV2:<br/>manuals, how-to guides,<br/>reference, design"]
  HB["holybro_models<br/>X500: manual, how-to guides,<br/>reference, design"]
  BR -- "setup, tutorials,<br/>shared guides" --> GZ
  HB -- "setup, tutorials,<br/>shared guides" --> GZ
  GZ -- "vehicle manuals" --> BR
  GZ -- "vehicle manuals" --> HB
```

- gz-maritime is the default home for documentation. Setup, the tutorials, the autopilot setup, missions, worlds, several vehicles at once and troubleshooting are there, including the parts that use the BlueBoat, the BlueROV2 or the X500.
- A vehicle repository keeps what is specific to its own code: one manual per vehicle, how-to guides for its own packages (changing parts, tuning, teleoperation), its reference, its design documents, and how to contribute to it. Its home page sends new readers to gz-maritime.
- ehukai, the wave library, has a README and no site.
- honu-docs holds the machinery only: the theme, the version switcher, the edit links and the build workflow. It carries no content rules, so another project can use it with its own conventions.

Pages link to another site with a full URL. A page that could live in two places lives in gz-maritime.

### The gz-maritime site

| Section | Contents |
|---|---|
| Home | What the simulator is, what you get, three places to start, and a table of the sections |
| Tutorials | Start here, in order: set up the workspace, first simulation. Then in any order: sensors (sonar, acoustic pingers), wind and current, worlds and fleets, your own vehicle (a sequence, with the custom USV as the worked example), and autopilots (ArduPilot and PX4 setup, first runs, waypoint missions) |
| How-to guides | Sensors on your own vehicle (add a sonar, sonar features, cameras under water and in weather), your own world, ArduPilot with the launch, and troubleshooting |
| Explanation | The world and the vehicle, waves, buoyancy, underwater optics and cameras, sonar, acoustics |
| Reference | Launch files, worlds, one page per plugin, services and topics, the vehicle index, and the design documents, including this page |
| Competitions | VRX 2027 |

The vehicle sites share one shape: Home, Vehicles, How-to guides, Reference, Design, Contributing.

### Navigation

Many readers browse rather than follow a path, so browsing comes first. The sidebar shows the whole tree, and each section opens on an index page that lists its pages. The ordered sequences (Start here, Your own vehicle, the sonar tutorials) end each page with a "Next" line for readers who want the guided path.

The path from simple to complex should have no cliff. Where the next step really is the source code, the page says so and links to the right place, rather than leaving the reader to find it.

### Setup

The project is installed from source, with all the repositories in one workspace, `~/maritime_ws`. The installation is described in one place, the [setup tutorial](../../../tutorials/setup.md), so that it is as repeatable as possible; every other page assumes it, and no page describes a second way to install.

The environment underneath is left a little underspecified for now. The tutorial states minimum requirements (Ubuntu 26.04, and ROS 2 Lyrical and Gazebo Jetty from binary packages), and meeting them is up to the developer. The [drydock](https://github.com/HonuRobotics/drydock) `maritime` container is offered as one option. The project may later name one environment more exactly, such as a container, pixi or apt packages.

### Competitions

The VRX 2027 tasks are not released yet. The section says what VRX 2027 is and points to the [RobotX page](https://robotx.org/programs/vrx-2027/) for dates and announcements, tells a team what it can set up and practice now, and holds short placeholders for the tasks and for submitting a solution. Earlier competitions are linked and kept apart, since their instructions do not apply. This is the only section that publishes placeholder pages; elsewhere a page is added when it has content, because an empty page reads as a stale one.

## Decisions

| Decision | Why |
|---|---|
| Page kinds and section names follow Diátaxis | It is where ROS 2 and Gazebo are heading, so readers meet the same words here and upstream |
| A tutorial is end to end, for a user, on what the project ships; a how-to guide is one task or feature, for a developer; the use cases break ties | The Diátaxis definitions alone left half the pages arguable. Tying tutorials to the use cases makes the choice checkable |
| gz-maritime is the default home | One front door for every reader; the vehicle sites stay small |
| A vehicle's manual lives in the repository that owns the vehicle | The page changes with the code it describes |
| One source installation, described on one page | Source install is the level the team agrees on today. One description keeps the environment as repeatable as possible, and every command can be copied as written |
| The environment under the source install is up to the developer, with drydock as an option | There is no consensus yet on a single environment; minimum requirements are stated instead |
| The guidance for authors is part of this project, not of honu-docs | Other projects using honu-docs can keep their own conventions |
| The repositories follow honu-docs `main`, not a release tag, during the refactor | A change to the tooling reaches every site without a change in each repository. They return to release tags when a second distribution branch exists, since a tag is what lets an older distribution keep the look it shipped with |
| Redirects for moved pages are optional for now | The project is in active development, so the three sites only need to agree with each other |
| The long design documents stay in the site, under Reference | Contributors need them, and each has a short Explanation page in front of it |
| Release notes are out of scope | They belong to the release process, not to this refactor |

## Implementation

### Phase 1: restructure

Phase 1 moved every existing page into this structure, across the three repositories, changing its text as little as possible, so that the review can concentrate on the layout. Long pages were split with their text moved verbatim, a few pages were merged by appending one to the other, and the pages that duplicated the one setup were dropped.

The [review roadmap](review-roadmap.md) lists where every page went and sorts the pages by how much review each needs: unchanged, split, merged, dropped, edited or new. It also lists where phase 1 did less than this design, which is the start of the phase 2 list.

### Phase 2: content

In rough order, the evaluator's path first, then preparation for VRX, then the rest:

- First simulation with the BlueBoat, and separate tutorials for driving a vehicle from ROS 2 and for changing the conditions (sea state, wind, current, visibility).
- A short "what the simulator needs and why" table on the setup page.
- New pages: a waves guide, a visibility guide, wind and ocean current explanation, and an ehukai reference page.
- Even depth across the Explanation pages: each states the approach, the kind of model and its limits, and links to the code or the design document.
- A practice that keeps pages current: the docs build on every pull request, the tutorials are re-run from a clean workspace before a release, and stale pages are removed.
- Competition content as the VRX 2027 tasks are released.

Pages to revise so that they fit their category, found when the tutorial and how-to test was applied:

- Your own vehicle: written partly as explanation, and "Compose the Gazebo model" is long and reads like reference. As a tutorial it should build the custom USV step by step with a promised result, with the depth moved to Explanation and Reference.
- Several vehicles on one ocean: the main walkthrough is a tutorial; the two appended sections (several simulations, several X500s) are specific tasks and belong in How-to guides.
- See through the water: part tutorial on the shipped scene, part how-to guide for your own world and vehicle. Split it. The page carries a note saying so.
- Sail the competition sites: part tour, part list of venues. The list belongs in Reference.
- Dive in the aquatic centre: short, and could fold into the competition sites tutorial.
- Tone: a tutorial is written for someone using the simulator, with a stated start and an expected result. Several currently assume a developer.
- The vehicle sites: the two tuning pages call themselves walkthroughs but are verification procedures for a developer; revise them to read as how-to guides.
- How-to guides is a thin section after the moves, and gains pages as these splits are done.

## Open questions

1. Where do the support, contributing and citation pages go? They were planned under a Project section, which no longer exists.
2. Who re-runs the tutorials before a release, and is that a checklist or a job in CI?
3. Does the spectral wave library, ehukai, need more than a reference page here?

## Use cases

The user stories the design was built from. The identifiers (S, V, P, C) are the ones used in the tables above.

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
