# tests/

Fast checks that run on every commit.

| Belongs here | Does not belong |
|---|---|
| unit tests for transforms, IK, detection, verdicts, CSV fields; determinism tests | slow end-to-end runs, visual checks |

Two rules: every test is deterministic (fixed seeds), and no test takes more than a
few seconds.

**Stage:** 0, grown through 7.
