"""S1-06：键盘控制关节增量。

    python scripts/keyboard_control.py

按 1-7 增、Shift+1-7 减（每按一次动 0.1 弧度），q 退出。
越界时 ArmInterface 会 raise ValueError，这里接住并打印，程序不崩。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))  # 让脚本能 import control/

import mujoco

from control.robot_interface import ArmInterface

MODEL = "robot_description/panda/scene_tabletop.xml"
DELTA = 0.1  # 每按一次的增量（弧度）

# 按键 → (关节下标, 增量)。上档符号（Shift+数字）表示减。
KEYS = {
    "1": (0, +DELTA), "!": (0, -DELTA),
    "2": (1, +DELTA), "@": (1, -DELTA),
    "3": (2, +DELTA), "#": (2, -DELTA),
    "4": (3, +DELTA), "$": (3, -DELTA),
    "5": (4, +DELTA), "%": (4, -DELTA),
    "6": (5, +DELTA), "^": (5, -DELTA),
    "7": (6, +DELTA), "&": (6, -DELTA),
}


def main():
    model = mujoco.MjModel.from_xml_path(MODEL)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    arm = ArmInterface(model, data)

    print("按 1-7 增 / Shift+1-7 减，q 退出")
    while True:
        key = input("> ")
        if key == "q":
            break
        if key not in KEYS:
            print("  未知按键（1-7 增，Shift+1-7 减）")
            continue
        j, delta = KEYS[key]
        q = arm.get_joint_state()       # ① 读：拿当前 7 个角
        q[j] += delta                   # ② 改：给某根加增量
        try:
            arm.set_joint_target(q)     # ③ 写：越界会 raise
        except ValueError as exc:
            print("  拒绝：", exc)        # 接住，不崩、不往下走
            continue
        for _ in range(100):            # 让机器人实际动 100 步
            mujoco.mj_step(model, data)
        print("  关节角：", [round(x, 3) for x in arm.get_joint_state()])


if __name__ == "__main__":
    main()
