#!/usr/bin/env python3
"""Open the tabletop scene in the MuJoCo viewer, or check it headlessly.

    python scripts/view_scene.py            # interactive viewer (WSLg window)
    python scripts/view_scene.py --check    # headless assertions, exits 1 on failure
    python scripts/view_scene.py --model robot_description/panda/scene_tabletop.xml

Viewer controls: drag = orbit, right-drag = pan, scroll = zoom, Space = pause,
Ctrl+right-click a body = apply force, Esc = close.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

DEFAULT_MODEL = "robot_description/panda/scene_tabletop.xml"


def summarise(model: mujoco.MjModel) -> None:
    print(f"model      {model.nq} qpos, {model.nv} dof, {model.nu} actuators, "
          f"{model.ngeom} geoms")
    print(f"keyframes  {[model.key(i).name for i in range(model.nkey)]}")
    print(f"bodies     {[model.body(i).name for i in range(1, model.nbody)]}")
    print(f"sites      {[model.site(i).name for i in range(model.nsite)]}")


def check(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """The things that must hold before stage 1 can be called done."""
    assert model.key_qpos.shape == (model.nkey, model.nq), (
        f"keyframe width {model.key_qpos.shape[1]} != nq {model.nq}"
    )
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    names = [model.body(i).name for i in range(model.nbody)]
    for required in ("table", "block", "obstacle", "toolbox", "tray"):
        assert required in names, f"missing body {required!r}"

    start = {n: data.xpos[model.body(n).id].copy() for n in ("block", "obstacle")}
    for _ in range(1500):  # 3 s
        mujoco.mj_step(model, data)
    for n, p0 in start.items():
        drift = float(np.linalg.norm(data.xpos[model.body(n).id] - p0))
        assert drift < 2e-3, f"{n} drifted {drift * 1000:.2f} mm in 3 s"
        print(f"  {n:9s} drift {drift * 1000:.2f} mm")

    block = data.xpos[model.body("block").id]
    assert block[2] > 0.01, f"block fell through the table: z={block[2]:.4f}"
    assert int(data.warning.number.sum()) == 0, "MuJoCo emitted warnings"
    print("check      ok")


def run_viewer(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    try:
        import mujoco.viewer
    except Exception as exc:  # pragma: no cover - environment specific
        sys.exit(f"viewer unavailable: {exc}")

    mujoco.mj_resetDataKeyframe(model, data, 0)
    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.lookat[:] = [0.45, 0.0, 0.12]
            viewer.cam.distance = 1.35
            viewer.cam.azimuth = 150.0
            viewer.cam.elevation = -25.0
            print("viewer     running, close the window or press Esc to stop")
            while viewer.is_running():
                step_start = time.perf_counter()
                mujoco.mj_step(model, data)
                viewer.sync()
                lag = model.opt.timestep - (time.perf_counter() - step_start)
                if lag > 0:
                    time.sleep(lag)
    except Exception as exc:  # pragma: no cover
        sys.exit(f"viewer failed: {exc}\n"
                 "Inside WSL, check that WSLg works: echo $DISPLAY (expect :0)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--check", action="store_true",
                        help="headless: run the stage-1 assertions and exit")
    args = parser.parse_args()

    path = Path(args.model)
    if not path.exists():
        sys.exit(f"model not found: {path} (run from the repo root)")

    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    print(f"model      {path}")
    summarise(model)

    if args.check:
        check(model, data)
        return
    run_viewer(model, data)


if __name__ == "__main__":
    main()
