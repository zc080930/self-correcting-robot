"""打印 Panda 的关节表。

用法：
    python scripts/dump_joint_table.py
    python scripts/dump_joint_table.py path/to/model.xml

表里的每个数字都来自编译后的模型，不是手写的。
"""
import argparse

import mujoco

DEFAULT_MODEL = "mujoco_menagerie/franka_emika_panda/panda.xml"


def actuator_for_joint(m, j):
    """这个关节由哪个执行器驱动；没有就返回 None。"""
    for a in range(m.nu):
        if m.actuator_trntype[a] == 0 and m.actuator_trnid[a, 0] == j:
            return m.actuator(a).name
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", nargs="?", default=DEFAULT_MODEL)
    args = parser.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)

    # 手指没有独立执行器，由一根 tendon 联动
    tendon_actuator = None
    for a in range(m.nu):
        if int(m.actuator_trntype[a]) == int(mujoco.mjtTrn.mjTRN_TENDON):
            tendon_actuator = m.actuator(a).name

    print(f"{'name':<15}{'qpos':>5}  {'limited':>7}  {'lower':>9}  {'upper':>9}  "
          f"{'axis':<10}{'actuator':<14}body")
    print("-" * 95)

    for i in range(m.njnt):
        name = m.joint(i).name
        adr = m.jnt_qposadr[i]
        limited = bool(m.jnt_limited[i])
        lo, hi = m.jnt_range[i]
        axis = m.jnt_axis[i]
        axis_text = f"[{axis[0]:.0f},{axis[1]:.0f},{axis[2]:.0f}]"
        body = m.body(m.jnt_bodyid[i]).name

        act = actuator_for_joint(m, i)
        if act is None:
            act = f"via:{tendon_actuator}" if tendon_actuator else "-"

        lo_text = f"{lo:.4f}" if limited else "-"
        hi_text = f"{hi:.4f}" if limited else "-"

        print(f"{name:<15}{adr:>5}  {str(limited):>7}  {lo_text:>9}  {hi_text:>9}  "
              f"{axis_text:<10}{act:<14}{body}")

    if m.nsite == 0:
        print("\n模型里没有 <site>，工具点暂时用 hand body 的位置。")


if __name__ == "__main__":
    main()
