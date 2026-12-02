# Self-Correcting Embodied Manipulation Robot

![Python](https://img.shields.io/badge/python-3.12-blue)
![MuJoCo](https://img.shields.io/badge/MuJoCo-4.0-orange)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![License](https://img.shields.io/badge/license-MIT-green)

> A tabletop manipulation system that takes a short instruction, picks and places
> objects, and when a grasp fails it works out *why* and tries again.

Most pick-and-place demos assume the grasp will work. This one assumes it will not:
when the gripper closes on air, slips, or the path is blocked, the system
classifies the failure, re-observes the scene, and retries with a different
strategy — then reports how much that actually bought, on matched scenes.

## The loop

```mermaid
graph LR
  O[Observe] --> P[Plan]
  P --> A[Act]
  A --> V[Verify]
  V -->|success| R[Report]
  V -->|failure| C[Recover]
  C --> P
```

## The task

The table holds **2 tools**, **2 recyclables**, **2 containers** and **1 movable
obstacle**. The system is given one instruction:

```text
Put the tools in the toolbox and the recyclable objects in the green tray.
```

and must classify each object, order the operations, pick and place, verify every
step, correct and retry on failure, and print a task report.

## Status

| Area | State |
|---|---|
| Environment (WSL2, Ubuntu 24.04, ROS 2 Jazzy, MuJoCo 4.0) | done |
| Repository scaffold and documentation | done |
| Arm simulation, joint control, gripper | done — stage 1 gate, 24 Nov 2026 |
| Kinematics (forward, inverse, Jacobian) | next |
| Grasp state machine | not started |
| Vision-based picking | not started |
| Failure typing and recovery | not started |
| Matched-scene evaluation | not started |

Current target is **Level 1** — see [docs/roadmap.md](docs/roadmap.md).

### Stage 1 gate — passed 24 November 2026

| Check | Result | Gate |
|---|---|---|
| Joints under closed-loop control | 7 / 7 | all seven |
| Gripper open–close cycles | 10 / 10 | 10 |
| Maximum table penetration | 0.55 mm (joint 2) | < 2 mm |
| Minimum table clearance | 0.073 m (joint 4) | > 0 |
| Motion log | 2,001 rows over 20 s | logged |
| Motion video | 600 frames over 20 s | recorded |

Full table, per joint: [docs/stage1_report.md](docs/stage1_report.md).

## Repository layout

```text
self-correcting-robot/
├── configs/            parameters only: scene, camera, control, experiments
├── robot_description/  arm model, joint table, frame definitions
├── simulation/         scene assembly, reset, physics stepping
├── control/            forward/inverse kinematics, trajectories, joint control
├── perception/         camera, colour detection, calibration, homography
├── planning/           task planning, scene graph, skill library
├── failure_recovery/   failure classification and recovery strategies
├── learning/           demonstration data and behaviour cloning
├── ros2_ws/            ROS 2 packages, nodes and launch files
├── hardware/           real-arm configuration and calibration
├── evaluation/         batch trials, metrics, figures
├── tests/              pytest suites
├── scripts/            one-off utilities: environment checks, smoke tests
├── results/            experiment outputs (summaries tracked, raw output ignored)
├── docs/               devlog, design notes, failure cases, roadmap
└── media/              screenshots, GIFs, demo video
```

Each directory has its own README saying what belongs there and what does not.

## Quick start

### 1. Environment

The project is developed on WSL2 + Ubuntu 24.04, with ROS 2 Jazzy installed from
Debian packages and MuJoCo as a Python package.

```bash
git clone https://github.com/zc080930/self-correcting-robot.git
cd self-correcting-robot

python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 2. Verify the stack

```bash
python scripts/check_dependencies.py    # prints every core library version
python scripts/mujoco_smoke_test.py     # opens a viewer with one red cube
```

> Run both inside WSL. The Windows Python installation cannot load the MuJoCo
> shared library on this machine, and the project is Linux-first by design.
> The smoke test blocks the terminal until you close the viewer window.

### 3. ROS 2

```bash
sudo apt install ros-jazzy-desktop ros-dev-tools
source /opt/ros/jazzy/setup.bash
```

## Roadmap

Fourteen dependency-ordered stages, grouped into three levels. No calendar dates:
a stage advances when its gate passes.

| Level | Stages | Meaning |
|---|---|---|
| 1 | 0–5 | simulation, vision, closed-loop picking — resume-ready |
| 2 | 6–10 | three failure types, recovery, ROS 2 nodes, multi-step tidying, language |
| 3 | 11–13 | imitation learning, sim-to-real, real arm |

Stage-by-stage gates are in [docs/roadmap.md](docs/roadmap.md).

## Planned experiments

| Group | Question |
|---|---|
| A | does position generalisation hold at the workspace edges? |
| B | how fast does success fall as vision noise grows (2/5/10/15 mm)? |
| C | which part of recovery actually earns the gain? (ablation) |
| D | how large is the sim-to-real gap on matched scenes? |

The headline result will be the C group: task completion with and without
recovery, on 100 matched scenes, reported with confidence intervals.

## Technology stack

| Layer | Choice |
|---|---|
| OS | WSL2 + Ubuntu 24.04 |
| Middleware | ROS 2 Jazzy |
| Simulation | MuJoCo 4.x |
| Language | Python 3.12 |
| Vision | OpenCV (HSV segmentation, homography) |
| Control | NumPy, SciPy, hand-written damped-least-squares IK |
| Learning | PyTorch (behaviour cloning, later stage) |
| Data | Pandas, Matplotlib |
| Tests | pytest |

## Documentation

- [docs/roadmap.md](docs/roadmap.md) — the fourteen stages and their gates
- [docs/devlog/](docs/devlog/) — dated entries: what was done, what broke, what is next
- [docs/design_notes/](docs/design_notes/) — decisions and their reasons
- [docs/failure_cases/](docs/failure_cases/) — one file per failure, with root cause
- [docs/ai_usage.md](docs/ai_usage.md) — how AI tools were used in this project
- [docs/contribution_statement.md](docs/contribution_statement.md) — authorship statement

## Author

Cheng Zou
MEng Mechanical and Electrical Engineering, University of Bristol

## License

MIT — see [LICENSE](LICENSE).
