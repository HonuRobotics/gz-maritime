# Documentation design

This document covers how the documentation for the maritime simulation is organized, and why. 

It covers three documentation sites, [gz-maritime](https://github.com/HonuRobotics/gz-maritime), [bluerobotics_models](https://github.com/HonuRobotics/bluerobotics_models) and [holybro_models](https://github.com/HonuRobotics/holybro_models).  The docs are built with the shared [honu-docs](https://github.com/HonuRobotics/honu-docs) tooling. It is also the guide for authors: a new page is one of the four kinds below and follows the [goals](#design-goals).

## Summary

- The docs are designed around four audiences and their use cases, listed under [Use cases](#use-cases).
- Every page is one of the four [Diátaxis](https://diataxis.fr/) kinds, and the sidebar sections carry those names: Tutorials, How-to guides, Explanation, Reference.
- gz-maritime is the front door. Setup, the tutorials and anything that applies to every vehicle live there. Each vehicle repository documents only its own vehicles.
- The project is installed from source, and one page describes that installation. The environment underneath (Ubuntu, and binary installs of ROS 2 and Gazebo) is up to the developer; the drydock container is one option.
- The work is in two phases. 
  - Phase 1 put the existing pages into this structure with as little change to their text as possible. 
  - Phase 2 improves the content and fills the gaps.

## Design Goals

- Simple things should be simple, and complex things should be possible. A newcomer finds the standard path without searching, and a reader with an unusual need can still reach the detail.
- Readers are developers. The docs link to prerequisites such as ROS 2, Gazebo and Docker rather than teaching them.
- A fact has one home, and other pages link to it. This keeps the docs cheap to maintain and stops two pages from drifting apart.
- The docs are guidelines for authors, not rules to enforce. A page may depart from them when that serves its reader.
- When the code is the best reference for a detail, the docs say so and link to it rather than restating it.
- The docs show a healthy project by being consistent and current. They do not address sponsors or ask for support.

## Audiences

| Audience | Who they are | What they need first |
|---|---|---|
| Maritime autonomy developers | Graduate students to professional developers, evaluating the simulator or already building on it | See what it does, get it running from one page, then build their own vehicle on it |
| VRX participants | Student teams preparing for VRX 2027 | Set up the competition environment now, and find the tasks when they are released |
| Sponsors | A secondary audience that reads the same pages as everyone else | Understand what the project does and see that it is active |
| Contributors | The people developing these repositories | How the docs are organized, and the design behind the code they are changing |

## Structure

### Four kinds of page

The structure follows Diátaxis, which ROS 2 and Gazebo are expected to adopt, so readers meet the same four words here and upstream.

| Section | Oriented toward | What a page does |
|---|---|---|
| Tutorials | learning | Works through something people do with the simulator, end to end, from a stated starting point to a result |
| How-to guides | goals | Helps a reader get a task of their own done, however long it is |
| Explanation | understanding | Says how something works, why it was built that way, and its limits |
| Reference | information | Holds exact details to look up |

The sites use Diátaxis and add two sections of their own, for material that fits none of the four kinds.

| Section | For | What it holds |
|---|---|---|
| Design | contributors, human and AI | The design documents and design specs the code is built against |
| Competitions | competitors | What a competition is and how to prepare for it with the simulator |

In the sidebar they follow the four: Home, Tutorials, How-to guides, Explanation, Reference, Design, Competitions.

Diátaxis defines the four kinds as follows.

Tutorial:

> A tutorial is an experience that takes place under the guidance of a tutor. A tutorial is always learning-oriented.

How-to guide:

> How-to guides are directions that guide the reader through a problem or towards a result. How-to guides are goal-oriented.

Explanation:

> Explanation is a discursive treatment of a subject, that permits reflection. Explanation is understanding-oriented.

Reference:

> Reference guides are technical descriptions of the machinery and how to operate it. Reference material is information-oriented.

Two kinds of document need a home alongside these four.

- A technical note gives the theory of operation of one model or one operation. It is an Explanation page.
- A design document or design spec records what was agreed and what the code is built against: requirements, theory, interface, implementation and testing. It is written for contributors, human and AI, and fits no single kind, so it has a section of its own, Design, at the top level of each site. Each has a short Explanation page in front of it.

Other projects that follow Diátaxis do the same: theory pages sit in Explanation, and design documents and proposals sit outside the four kinds, in a contributor section or outside the manual.

Two things sit outside the four kinds: the home page, and Competitions.

### Tutorial or How-to guide

The two are easy to confuse. The project uses the Diátaxis distinction, learning versus working.

| | Tutorial | How-to guide |
|---|---|---|
| Reader | Learning the simulator | Getting their own work done |
| Scenario | Uses what the project ships, with a result the page can promise | Applies to the reader's own vehicle, world or setup |
| Example | Drive the custom USV; fly a mission with the BlueBoat | Put your own vehicle on the ocean; install ArduPilot |

Length does not decide it: a how-to guide can be long. The [use cases](#use-cases) say which pages are needed, and learning versus working says where each one goes.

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

- gz-maritime is the default home for documentation. Setup, the tutorials, the autopilot setup, missions, worlds, several vehicles at once and troubleshooting are there, including the parts that use the BlueBoat, the BlueROV2 or the X500. That gives every reader one front door and keeps the vehicle sites small.
- A vehicle repository keeps what is specific to its own code: one manual per vehicle, how-to guides for its own packages (changing parts, tuning, teleoperation), its reference, its design documents, and how to contribute to it, so that a page changes with the code it describes. Its home page sends new readers to gz-maritime.
- ehukai, the wave library, has a README and no site.
- honu-docs holds the machinery only: the theme, the version switcher, the edit links and the build workflow. It carries no content rules, so another project can use it with its own conventions. Each repository pins a honu-docs release tag, so a change to the tooling cannot break its required docs check; moving to a new release is a pull request in each repository.

Pages link to another site with a full URL. A page that could live in two places lives in gz-maritime. There are no redirects for moved pages while the project is in active development: the three sites only need to agree with each other. They come back when the docs are released.

### Site Navigation

Many readers browse rather than follow a path, so browsing comes first. The sidebar shows the tree, and each section opens on an index page that lists its pages. 

### Dev Env Setup

The project is installed from source, with all the repositories in one workspace, `~/maritime_ws`. The installation is described in one place, the [setup tutorial](../../tutorials/setup.md), so that it is as repeatable as possible; every other page assumes it, and no page describes a second way to install. There is no consensus yet on a single environment underneath, so the tutorial states minimum requirements and offers the drydock container as one option.


### Competitions

The VRX 2027 tasks are not released yet. The section has one page, which says what VRX 2027 is and points to the [RobotX page](https://robotx.org/programs/vrx-2027/) 
## Implementation

### Phase 1: restructure

Phase 1 moved every existing page into this structure, across the three repositories, changing its text as little as possible, so that the review can concentrate on the layout. Long pages were split with their text moved verbatim, a few pages were merged by appending one to the other, and the pages that duplicated the one setup were dropped.

The [review roadmap](review-roadmap.md), a temporary page, lists which pages changed and which did not, with a suggested depth of review for each.

### Phase 2: content

In rough order, the evaluator's path first, then preparation for VRX, then the rest:

- First simulation with the BlueBoat, and separate tutorials for driving a vehicle from ROS 2 and for changing the conditions (sea state, wind, current, visibility).
- A short "what the simulator needs and why" table on the setup page.
- New pages: a waves guide, a visibility guide, wind and ocean current explanation, and an ehukai reference page.
- Even depth across the Explanation pages: each states the approach, the kind of model and its limits, and links to the code or the design document.
- A practice that keeps pages current: the docs build on every pull request, the tutorials are re-run from a clean workspace before a release, and stale pages are removed.
- Competition content as the VRX 2027 tasks are released.

Pages to revise so that they fit their category. The existing pages were written before these categories, so some do not fit cleanly and still need to move or be split:

- Your own vehicle: move to How-to guides, since the reader is working on their own vehicle. It is written partly as explanation, and "Compose the Gazebo model" is long and reads like reference; move that depth to Explanation and Reference.
- Autopilots: move the ArduPilot and PX4 setup pages to How-to guides. The first runs and missions with the shipped vehicles stay in Tutorials.
- Several vehicles on one ocean: the main walkthrough is a tutorial; the two appended sections (several simulations, several X500s) are specific tasks and belong in How-to guides.
- See through the water: part tutorial on the shipped scene, part how-to guide for your own world and vehicle. Split it. The page carries a note saying so.
- Sail the competition sites: part tour, part list of venues. The list belongs in Reference.
- Dive in the aquatic centre: short, and could fold into the competition sites tutorial.
- Tone: a tutorial is written for someone using the simulator, with a stated start and an expected result. Several currently assume a developer.
- The vehicle sites: the two tuning pages call themselves walkthroughs but are verification procedures for a developer; revise them to read as how-to guides.
- Render a ping without Gazebo: moved from Design to How-to guides, under Sensors, as the closest match. It is a how-to guide for contributors working on the sonar engine, the only such page, and the site has no place yet for contributor guides.
- Sonar performance: moved from Design to Explanation as the closest match. It is a set of measurements with recommendations; revise it to read as a technical note, or fold it into the Sonar explanation.
- Technical notes: the full theory of operation for sonar still sits inside its design document. Decide which theory belongs in Explanation and which stays in the design.
- How-to guides is a thin section after the moves, and gains pages as these splits are done.
- Reference pages that also explain or give steps: for example, Ocean current discusses the modeling choices, and Custom USV has "Run it" and "Drive it".
- Parameters documented only outside Reference: the GUI panels (in the wind and current tutorial), the lens drops (in the how-to guide) and the sonar (in the design).
- The Waves and Sonar explanations are only pointers, while the "Waves and physics today" text is in the Your own vehicle tutorial.
- Find an acoustic pinger, Change and see the wind and the current, PX4 or ArduPilot, and the BlueBoat waypoint mission each mix several kinds.
- The sea state command, the custom USV spawn and "one name per instance" are repeated on three or four pages. Give each one home.

Release notes are out of scope: they belong to the release process, not to this refactor.

## Open questions

1. Where do the support, contributing and citation pages go? They were planned under a Project section, which no longer exists.
2. Who re-runs the tutorials before a release, and is that a checklist or a job in CI?
3. Does the spectral wave library, ehukai, need more than a reference page here?

## Use cases

The design was built from user stories for four audiences. Each is summarized here by what the audience is trying to do and what matters most to it.

### Maritime autonomy developers

Groups developing maritime autonomy, from university labs to companies, with members from graduate students to professional developers. They know ROS 2, Gazebo and Linux well enough to follow linked prerequisites.

- An evaluator wants to see quickly what the simulator does, get from a clean machine to a running simulation from one page, and judge the approach behind each model, for example which wave, wind and current models are used and how detailed they are.
- A new user wants to drive a vehicle from ROS 2, change the conditions (sea state, wind, current, visibility) while the simulation runs, and run the vehicle under an autopilot.
- A user building on the simulator wants to put their own vehicle on the ocean, add sensors such as cameras and sonar, and work in the provided worlds or their own, with several vehicles at once.

The priority across all three is a gradual path: each step builds on the last, exact details can be looked up in a reference page, and where the source code really is the next step, the docs say so and point to it.

### VRX participants

Student teams preparing for VRX 2027, often new to Gazebo or to maritime simulation. The 2027 tasks are not released yet. Until they are, a team wants to set up the environment the competition uses, know what VRX is and where the tasks and rules will be published, and work through tutorials on the capabilities the tasks are likely to use, such as perception, navigation and autopilots. Once the tasks are released, a team wants each task's description, interface and scoring, and how to submit a solution. 

### Sponsors

A secondary, indirect audience: they read the same docs as everyone else, and nothing in the docs addresses them or asks for support. A sponsor wants to understand what the project does and for whom, see the simulator in use (the VRX competition, the supported vehicles, the competition sites), and judge the project's health from docs that are consistent and current.

### Contributors

Those developing these repositories, inside and outside Honu. A contributor wants to understand the documentation design principles, conventions and guidelines so that we have a common understanding for contributions and reviews.  