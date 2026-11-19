"""Ten open/close cycles on the gripper; writes results/gripper_cycles.csv.

    python scripts/cycles.py        (run from the repo root)
"""
import csv
from pathlib import Path

import mujoco

m = mujoco.MjModel.from_xml_path("robot_description/panda/scene_tabletop.xml")
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)

act8 = m.actuator("actuator8").id
j1 = int(m.jnt_qposadr[m.joint("finger_joint1").id])

rows = []
for i in range(10):
    d.ctrl[act8] = 0        # 闭合
    for _ in range(300):
        mujoco.mj_step(m, d)
    g_closed = 2 * float(d.qpos[j1])

    d.ctrl[act8] = 118      # 打开到 37 mm
    for _ in range(300):
        mujoco.mj_step(m, d)
    g_open = 2 * float(d.qpos[j1])

    rows.append((i, g_open * 1000, g_closed * 1000))
    print("round %2d: open=%.1f mm  closed=%.1f mm" % (i, g_open * 1000, g_closed * 1000))

Path("results").mkdir(exist_ok=True)
with open("results/gripper_cycles.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["round", "open_gap_mm", "closed_gap_mm"])
    w.writerows(rows)
print("saved results/gripper_cycles.csv")
