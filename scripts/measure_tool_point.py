"""测量夹爪的工具中心点（TCP），并换算到 hand 坐标系。

做法：把两根手指合拢，取两个指体位置的中点，再转到 hand 坐标系。
结果是一个常数偏移，阶段 2 做 IK 时用它把 hand 位姿换成抓取点。
"""
import argparse

import mujoco
import numpy as np

DEFAULT_MODEL = "mujoco_menagerie/franka_emika_panda/panda.xml"


def midpoint(m, data):
    left = data.body("left_finger").xpos.copy()
    right = data.body("right_finger").xpos.copy()
    return (left + right) / 2.0


def set_fingers(m, data, value):
    for name in ("finger_joint1", "finger_joint2"):
        data.qpos[int(m.joint(name).qposadr[0])] = value


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", nargs="?", default=DEFAULT_MODEL)
    args = parser.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(m)

    print(f"{'finger gap (m)':>16}  {'midpoint (world)':<30}{'offset in hand frame (m)'}")
    print("-" * 88)

    for gap in (0.0, 0.02, 0.04):
        set_fingers(m, data, gap)
        mujoco.mj_forward(m, data)

        mid = midpoint(m, data)
        hand = data.body("hand")
        rot = hand.xmat.reshape(3, 3)
        origin = hand.xpos.copy()
        offset = rot.T @ (mid - origin)

        print(f"{gap:>16.3f}  {str(np.round(mid, 4)):<30}{np.round(offset, 4)}")

    # 用合拢时的结果作为常数
    set_fingers(m, data, 0.0)
    mujoco.mj_forward(m, data)
    mid = midpoint(m, data)
    hand = data.body("hand")
    rot = hand.xmat.reshape(3, 3)
    offset = rot.T @ (mid - hand.xpos.copy())

    print()
    print("建议常数（合拢时）:")
    print(f"  TOOL_OFFSET = np.array([{offset[0]:.4f}, {offset[1]:.4f}, {offset[2]:.4f}])   # metres, in hand frame")
    print(f"  即 ({offset[0]*1000:.1f}, {offset[1]*1000:.1f}, {offset[2]*1000:.1f}) mm")
    print()
    print("如果以后改成在模型里加 site，这一行可以加在 <body name=\"hand\"> 里：")
    print(f"  <site name=\"tool\" pos=\"{offset[0]:.4f} {offset[1]:.4f} {offset[2]:.4f}\" size=\"0.008\" rgba=\"1 0 0 1\"/>")


if __name__ == "__main__":
    main()
