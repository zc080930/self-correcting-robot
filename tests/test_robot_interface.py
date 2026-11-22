"""S1-05 验收：合法目标写进去，越界被拒。"""
import sys
from pathlib import Path

import mujoco
import pytest

# 让 pytest 能找到仓库根目录下的 control/ 包
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.robot_interface import ArmInterface


def make_arm():
    model = mujoco.MjModel.from_xml_path("robot_description/panda/scene_tabletop.xml")
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    return ArmInterface(model, data), data


def test_valid_target_is_written():
    arm, data = make_arm()
    target = [0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0]
    arm.set_joint_target(target)
    assert data.ctrl[3] == -1.0    # joint4 的目标角写进了 actuator4


def test_out_of_range_is_rejected():
    arm, _ = make_arm()
    with pytest.raises(ValueError):
        arm.set_joint_target([0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0])  # joint4 只能负，+0.5 越界
        