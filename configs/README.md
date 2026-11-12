# configs/

All tunable parameters, as data. Read once at start-up, never imported as code.

| Belongs here | Does not belong |
|---|---|
| scene.yaml, camera.yaml, control.yaml, failure.yaml, evaluation.yaml | classes, functions, hard-coded defaults in Python |

**Used by** every stage from 1 onward.
**Rule** if a number can change between experiments, it lives here.
