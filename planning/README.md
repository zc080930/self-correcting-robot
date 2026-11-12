# planning/

Decides what to do and in what order.

| Belongs here | Does not belong |
|---|---|
| task planner, scene graph (is_on, is_inside, occluded_by), skill library, skill preconditions | joint angles, pixel coordinates, simulator handles |

The planner may only call the ten whitelisted skills. It never emits joint
targets, and a language model may not either.

**Stage:** 9, wired into ROS 2 in 8.
