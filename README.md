# Autonomous Cleaning Robot — Project Documentation

A visual and technical record of the work completed by **Ervin Bolívar and Kevin** for the IA368II project at the University of Campinas (UNICAMP).

This repository explains the project through concise, English-language notes, diagrams, and photographs. It is a curated project record, and it also carries a runnable snapshot of the full system in `code/`.

## Project at a glance

> **Status:** Image roteiro drafted. 20 figures are in place and 22 reference images support the rest; the remaining screenshots and diagrams are listed in the [capture guide](docs/capture-guide.md).

- **Course:** IA368II — Intelligent Autonomous Robots
- **Team:** Ervin Bolívar and Kevin Inofuente
- **Project:** Autonomous cleaning robot
- **Robot:** SAM — Pepper's upper body with two Amazing Hands on a differential-drive base, simulated in CoppeliaSim with ROS 2 Jazzy
- **Core focus:** A service robot in a house that maps and navigates, finds the person who calls it, cleans the floor and recharges, and picks up objects to deliver them or drop them in a bin — coordinated by behavior trees and requested from a phone app

## Image roteiro

The [image roteiro](docs/image-roteiro.md) explains the project figure by figure, following one task from the request to the checked result:

| Act | Topic | Figures |
|---|---|---|
| 0 | Introduction: SAM and who does what | 01–02 |
| 1 | From Pepper to SAM: the ROS 2 port, the model and the shared interface | 03–08 |
| 2 | Simulation and basic motion: velocity commands, odometry, TF | 09–11 |
| 3 | Navigation: SLAM, AMCL, costmaps, NavFn + MPPI, places, visitors, cleaning | 12–18 |
| 4 | Object perception: RGB-D, point cloud, table, grasp target | 19–22 |
| 5 | Manipulation: kinematics, learning from demonstration (GMM), grasp, bin | 23–29 |
| 6 | Behavior trees, the phone app and the tree monitors (Groot2, Kervin panel) | 30–38 |
| 7 | Integration (“bring me the banana”), open issues and levels of evidence | 39–44 |

## Run it

```bash
./scripts/setup.sh    # once: dependencies, CoppeliaSim 4.10, ROS 2 workspace, Python environments
./scripts/start.sh    # CoppeliaSim + ROS 2 stack + phone-app bridge + Kervin panel; Ctrl+C stops everything
```

Ubuntu 24.04 + ROS 2 Jazzy, NVIDIA GPU for visitors/voice. Details, phone app (APK in the
[releases](https://github.com/cursos-unicamp/IA368II-autonomous-cleaning-robot/releases)), remote access and
troubleshooting: [docs/running.md](docs/running.md).

## Documentation

| Section | Description |
|---|---|
| [Running SAM](docs/running.md) | Clone-and-run guide: setup, start, phone app, remote access |
| [Image roteiro](docs/image-roteiro.md) | Figure-by-figure explanation of the project, with key messages and data |
| [Capture guide](docs/capture-guide.md) | Checklist and instructions for the pending screenshots and diagrams |
| [Project overview](docs/project-overview.md) | Goals, scope, and system summary |
| [Development log](docs/development-log.md) | Work completed and key decisions |
| [Figures and images](images/) | Project photos, diagrams, and screenshots, one folder per act |

## Repository structure

```text
.
├── code/                    # runnable snapshot: ROS 2 packages, house scene, phone app, Kervin panel
├── scripts/
│   ├── setup.sh             # one-time setup
│   └── start.sh             # start the whole stack
├── docs/
│   ├── running.md           # clone-and-run guide
│   ├── image-roteiro.md     # The presentation script, figure by figure
│   ├── capture-guide.md     # What is still to be captured or drawn
│   ├── project-overview.md
│   └── development-log.md
├── images/
│   ├── 00-introduction/     # each act may have a references/ subfolder
│   ├── 01-from-pepper-to-sam/
│   ├── 02-simulation/
│   ├── 03-navigation/
│   ├── 04-perception/
│   ├── 05-manipulation/
│   ├── 06-behavior-app-monitor/
│   └── 07-integration-and-closing/
└── README.md
```

## Using figures

Keep image files in `images/` and reference them with relative paths, for example:

```markdown
![SAM in the house](images/00-introduction/01-sam-in-the-house.png)
```

Figure files are numbered in presentation order. Pending figures are placeholders that say “PENDING SCREENSHOT” or “PENDING DIAGRAM”; replace them keeping the same file name.

`references/` subfolders hold supporting material for the figures, named after the figure they support (`16-ref-…`): drafts generated from recorded data, alternative photos, and style references from the earlier Pepper phase. Style references are marked “not for publication” in the roteiro and are not meant to appear in the presentation.

Add a short caption and relevant context for each figure. Do not include credentials, private data, or material that the team is not authorized to publish.

## Source code

The full development workspace is maintained separately. This repository is intended to present selected, reviewed explanations and visual evidence; it does not mirror the complete working tree.

## Acknowledgements

Project work by Ervin Bolívar and Kevin, as part of IA368II at UNICAMP.
