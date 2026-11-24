# Roadmap

Fourteen stages in dependency order. Each stage ends at a gate; the next stage
does not start until the gate passes. There are no dates on purpose — a stage
takes as long as it takes, and the gate is what protects the result.

## Level 1 — resume-ready

| # | Stage | Gate |
|---|---|---|
| 0 | Environment and scaffold | ROS 2 nodes talk, MuJoCo example runs, CI green |
| 1 | Simulation and arm | every joint controllable, no table penetration, gripper cycles 10x |
| 2 | Kinematics | 90 of 100 reachable targets converge, mean error under 15 mm |
| 3 | Grasp state machine | 50 grasps and 50 placements, both at 80% or better |
| 4 | Vision and localisation | mean error under 15 mm, max under 30 mm, colour accuracy above 95% |
| 5 | Closed-loop picking | 100 vision-only trials, first-grasp rate at 70% or better |

## Level 2 — strong portfolio

| # | Stage | Gate |
|---|---|---|
| 6 | Three failure types | 60 provoked failures, accuracy above 85%, latency under 1 s |
| 7 | Recovery and matched study | 100 paired trials per method, at least 10 points of gain |
| 8 | ROS 2 packaging and scene graph | one launch starts all nodes, skill whitelist rejects unknown skills |
| 9 | Multi-step tidying | single object, two-object sorting, three-step task with an obstacle |
| 10 | Language interface | 27 of 30 utterances parsed, ambiguity always refused |

## Level 3 — research extension

| # | Stage | Gate |
|---|---|---|
| 11 | Imitation learning | behaviour cloning trains and three policies are compared |
| 12 | Sim-to-real preparation | randomisation table and safety checklist complete |
| 13 | Real arm and release | 30+ real trials, sim-to-real comparison, v1.0 tagged |

## Research thread

The project is one falsifiable question, recorded in `docs/CLAIM.md`: does
failure typing actually pay, or is plain retry enough?

| Condition | Recovery | Uses failure type |
|---|---|---|
| R0 | no | no |
| R1 | yes | no (blind retry) |
| R2 | yes | detected type |
| R3 | yes | oracle label (upper bound) |

Each condition runs on three scene distributions and three seeds. Statistics
(Wilson intervals, paired McNemar) and the sample size (about 277 per cell for
a ten-point effect) are fixed in `evaluation/stats.py` before any batch run.

All three outcomes are informative: R2 close to R3 means detection is good
enough; a large R2-R3 gap means detection is the bottleneck; R1 close to R2
means the typing is decorative.

## Metrics

| Metric | Pass | Strong |
|---|---|---|
| First-grasp success | 70% | 85% |
| Final success with recovery | 85% | 95% |
| Mean end-effector error | under 15 mm | under 8 mm |
| Failure detection accuracy | 85% | 95% |
| Recoveries per task | under 1.5 | under 0.8 |
| Crashes per 100 trials | under 3 | 0 |

## Freeze rule

If first-grasp success drops below 80% (simulation) or 65% (real), localisation
error exceeds 20 mm, or runs crash within 20 trials, new features stop until the
regression is fixed.
