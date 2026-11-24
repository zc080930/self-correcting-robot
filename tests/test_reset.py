"""S1-07：复位必须确定性——同 seed 一模一样，换 seed 必须不同。"""

import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.reset import arm_qpos_adr, home_key_id, reset_scene
from control.robot_interface import ARM_JOINTS

MODEL = "robot_description/panda/scene_tabletop.xml"
JITTER = 0.02


@pytest.fixture
def world():
    m = mujoco.MjModel.from_xml_path(MODEL)
    return m, mujoco.MjData(m)


def test_same_seed_gives_identical_state(world):
    """T1：同 seed 连做两次，qpos 与 ctrl 必须逐比特相同。"""
    m, d = world
    reset_scene(m, d, seed=7, jitter=JITTER)
    qpos, ctrl = d.qpos.copy(), d.ctrl.copy()
    reset_scene(m, d, seed=7, jitter=JITTER)
    assert np.array_equal(qpos, d.qpos)
    assert np.array_equal(ctrl, d.ctrl)


def test_dirty_state_returns_home(world):
    """T2：脏状态复位后，六块状态全部回到存档值。"""
    m, d = world
    d.qpos[:] += 0.3
    d.qvel[:] = 2.0
    d.ctrl[:] = 9.0
    d.time = 12.0
    reset_scene(m, d)

    key = home_key_id(m)
    np.testing.assert_array_equal(d.qpos, m.key_qpos[key])
    np.testing.assert_array_equal(d.ctrl, m.key_ctrl[key])
    np.testing.assert_array_equal(d.qvel, 0.0)
    assert d.time == 0.0
    assert np.abs(d.qacc_warmstart).max() == 0.0


def test_reset_pose_is_held(world):
    """T3：复位后空跑 0.5 秒，臂关节不能自己漂走。

    只查 7 根臂关节：手指的 key_ctrl 是 255（闭合指令）而 key_qpos 是张开，
    复位后手指本来就会合拢，那不是复位出错。
    """
    m, d = world
    reset_scene(m, d)
    adrs = arm_qpos_adr(m)
    q0 = d.qpos[adrs].copy()

    for _ in range(250):            # 250 × 2 ms = 0.5 s
        mujoco.mj_step(m, d)

    # 实测：正常复位漂移约 6.6e-3 rad（位置伺服的静态误差）；
    # 若 ctrl 没被复位（命令值留在 0），漂移会到 1.49 rad。阈值取 2e-2。
    drift = np.abs(d.qpos[adrs] - q0).max()
    assert drift < 2e-2, f"复位后 0.5 秒内臂关节漂移 {drift:.4f} rad"


def test_different_seed_differs(world):
    """T4：换 seed，开局必须不同（否则说明随机根本没生效）。"""
    m, d = world
    reset_scene(m, d, seed=7, jitter=JITTER)
    q7 = d.qpos.copy()
    reset_scene(m, d, seed=8, jitter=JITTER)
    assert not np.array_equal(q7, d.qpos)


def test_jitter_stays_inside_limits(world):
    """T5：抖动后的角度不越限，且幅度不超过 jitter。"""
    m, d = world
    reset_scene(m, d, seed=11, jitter=JITTER)
    for name in ARM_JOINTS:
        jid = m.joint(name).id
        adr = int(m.jnt_qposadr[jid])
        lo, hi = m.jnt_range[jid]
        assert lo <= d.qpos[adr] <= hi, f"{name} 抖动后越限"
        assert abs(d.qpos[adr] - m.key_qpos[0][adr]) <= JITTER + 1e-12
