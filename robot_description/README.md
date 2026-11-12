# robot_description/

The arm model and the facts about it that the rest of the code depends on.

| Belongs here | Does not belong |
|---|---|
| MJCF/URDF files, mesh assets, the joint table (names, limits, directions) | control loops, scene furniture |

The joint table is the contract: every other module indexes joints through it, so
a wrong entry shows up as a wrong motion rather than a crash.

**Stage:** 1.
