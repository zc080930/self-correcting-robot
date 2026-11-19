# scripts/

Small utilities that you run by hand. Nothing here is imported by the library
code, so these files may use print statements and absolute paths.

| Script | Purpose |
|---|---|
| check_dependencies.py | prints the version of every core library, fails loudly if one is missing |
| mujoco_smoke_test.py | opens a MuJoCo viewer with a single red cube — confirms the GL stack works |
| view_scene.py | opens the tabletop scene in the viewer, or runs the stage-1 assertions with --check |
| verify_grip.py | no-slip check: places the block between the pads, closes, releases, wobbles the wrist |
| cycles.py | ten open/close rounds on the gripper, writes results/gripper_cycles.csv |

Run one:

```bash
python scripts/check_dependencies.py
```

Add a script here only if it is a one-off; anything reusable belongs in a package
directory such as `control/` or `evaluation/`.
