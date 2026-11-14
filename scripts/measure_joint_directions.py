"""测量每个关节"正转"在物理上意味着什么。

对每个关节：从 home 姿态出发，在限位允许的一侧加一小步，只跑运动学
（mj_forward），记录三样东西：
  - 这个关节在世界坐标系下绕哪根轴转
  - 末端位移（位置变化）
  - 末端姿态变化（自转类关节位置不变，只能看姿态）

输出是人读的表，属于文档，不是运行时配置。
"""
import argparse

import mujoco
import numpy as np

DEFAULT_MODEL = "mujoco_menagerie/franka_emika_panda/panda.xml"
STEP = 0.1  # rad

WORDS = {"x": ("前", "后"), "y": ("左", "右"), "z": ("上", "下")}


def dominant(vec):
    if float(np.linalg.norm(vec)) < 1e-6:
        return "位置不变"
    i = int(np.argmax(np.abs(vec)))
    axis = "xyz"[i]
    up, down = WORDS[axis]
    return f"{'+' if vec[i] >= 0 else '-'}{axis} {up if vec[i] >= 0 else down}"


def axis_word(v):
    i = int(np.argmax(np.abs(v)))
    return f"{'+' if v[i] >= 0 else '-'}{'xyz'[i]}"


def rotation_deg(r0, r1):
    cos = (np.trace(r0.T @ r1) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0))))


def reference_body(m, joint_index):
    body_name = m.body(int(m.jnt_bodyid[joint_index])).name
    return body_name if "finger" in body_name else "hand"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", nargs="?", default=DEFAULT_MODEL)
    parser.add_argument("--step", type=float, default=STEP)
    args = parser.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(m)
    if m.nkey:
        data.qpos[:] = m.key_qpos[0]
    mujoco.mj_forward(m, data)

    print(f"{'joint':<15}{'local axis':<11}{'world axis':<12}{'tried':>7}  "
          f"{'delta (m)':<25}{'meaning':<12}{'dR(deg)':>8}  note")
    print("-" * 108)

    for j in range(m.njnt):
        name = m.joint(j).name
        adr = int(m.jnt_qposadr[j])
        start = data.qpos.copy()
        q = float(start[adr])

        if m.jnt_limited[j]:
            lo, hi = float(m.jnt_range[j][0]), float(m.jnt_range[j][1])
        else:
            lo, hi = -np.inf, np.inf

        if lo <= q + args.step <= hi:
            delta, note = +args.step, ""
        elif lo <= q - args.step <= hi:
            delta, note = -args.step, ""
            if abs(q - hi) < 1e-9:
                note = "在上限，只能负向"
            elif abs(q - lo) < 1e-9:
                note = "在下限，只能正向"
        else:
            mid = 0.5 * (lo + hi)
            delta = float(np.clip(mid - q, -args.step, args.step))
            note = "步长超过量程，取中点方向"

        mujoco.mj_forward(m, data)
        ref = reference_body(m, j)
        p0 = data.body(ref).xpos.copy()
        r0 = data.body("hand").xmat.reshape(3, 3).copy()
        world_axis = data.xaxis[j].copy()

        data.qpos[adr] = q + delta
        mujoco.mj_forward(m, data)
        p1 = data.body(ref).xpos.copy()
        r1 = data.body("hand").xmat.reshape(3, 3).copy()

        data.qpos[:] = start
        mujoco.mj_forward(m, data)

        la = m.jnt_axis[j]
        local_text = f"[{la[0]:.0f},{la[1]:.0f},{la[2]:.0f}]"
        d = p1 - p0
        print(f"{name:<15}{local_text:<11}{axis_word(world_axis):<12}{delta:>+7.3f}  "
              f"{str(np.round(d, 3)):<25}{dominant(d):<12}{rotation_deg(r0, r1):>8.1f}  {note}")

    print()
    print("起点：模型 keyframe[0]（home）。world axis 是关节在当前姿态下的世界转轴。")
    print("正转 = 绕 world axis 按右手定则旋转；delta 那一列是实际施加的角度增量。")


if __name__ == "__main__":
    main()
