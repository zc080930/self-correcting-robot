# control/

Turns a target end-effector pose into joint commands.

| Belongs here | Does not belong |
|---|---|
| forward kinematics, damped-least-squares IK, trajectory interpolation, joint controller | task sequencing, camera code, simulator access |

The public surface is small on purpose: pose in, joint targets out. Anything that
needs to know *what* to do belongs in `planning/`.

**Stage:** 2, extended in 8.
