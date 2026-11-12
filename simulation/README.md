# simulation/

Builds the world and steps it. This is the only place that may read simulator
ground truth, and even here it is marked explicitly.

| Belongs here | Does not belong |
|---|---|
| scene assembly, object placement by seed, reset, physics stepping, rendering | controllers, detectors, task logic |

**Stage:** 1, then every experiment runner.
**Rule** anything that reads ground truth must be marked and must not be imported by control or perception.
