"""Smoke tests for the simulation core.

These run headless on purpose: no viewer, no Renderer, no OpenGL. That keeps them
fast and lets GitHub Actions run them on a plain Linux runner.
"""

import mujoco
import numpy as np

BOX = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <geom type="plane" size="2 2 0.1"/>
    <body pos="0 0 0.5" name="cube">
      <freejoint/>
      <geom type="box" size="0.05 0.05 0.05"/>
    </body>
  </worldbody>
</mujoco>
"""


def build():
    model = mujoco.MjModel.from_xml_string(BOX)
    data = mujoco.MjData(model)
    return model, data


def test_model_loads():
    model, _ = build()
    # A free joint contributes seven coordinates: three positions, four quaternion terms.
    assert model.nq == 7
    assert model.nbody == 2


def test_physics_advances():
    model, data = build()
    z_start = data.qpos[2]
    for _ in range(200):
        mujoco.mj_step(model, data)
    assert data.time > 0.0
    assert data.qpos[2] < z_start, "the cube should have fallen towards the plane"


def test_run_is_deterministic():
    model_a, data_a = build()
    model_b, data_b = build()
    for _ in range(100):
        mujoco.mj_step(model_a, data_a)
        mujoco.mj_step(model_b, data_b)
    assert data_a.time == data_b.time
    assert np.array_equal(data_a.qpos, data_b.qpos)
