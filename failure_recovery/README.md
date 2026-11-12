# failure_recovery/

Decides whether an action worked, and what to do when it did not.

| Belongs here | Does not belong |
|---|---|
| failure classifier (empty grasp, slip, blocked path), thresholds and windows, recovery strategies, retry accounting | motion primitives, camera code |

Every verdict carries its evidence: the quantities and thresholds that produced it
are written to the trial CSV.

**Stage:** 6 and 7.
