"""Print the joint table of an MJCF model."""
'''import argparse
import mujoco

parser = argparse.ArgumentParser()
parser.add_argument("model", nargs="?", default="mujoco_menagerie/franka_emika_panda/panda.xml")
args = parser.parse_args()

m = mujoco.MjModel.from_xml_path()

# TODO 1: 打印表头，列：name / qpos / limited / lower / upper
# TODO 2: 用 for i in range(m.njnt) 逐行打印
#         - 名字用 m.joint(i).name
#         - 下标用 m.jnt_qposadr[i]
#         - 限位用 m.jnt_limited[i] 和 m.jnt_range[i]
#         - 没限位的关节，lower/upper 打印 "-"'''
'''import mujoco
m=mujoco.MjModel.from_xml_path("mujoco_menagerie/franka_emika_panda/panda.xml")
for i in range(m.njnt):
    name = m.joint(i).name
    adr = m.jnt_qposadr[i]
    limited = m.jnt_limited[i]
    lo, hi = m.jnt_range[i]
    print(f"{name:<15}{adr:>5}  {str(limited):>5}  {lo:>9.4f}{hi:>9.4f}")'''
import argparse
import mujoco
print(f"{'name':<15}{'qpos':>5}  {'limited':>7}  {'lower':>9}  {'upper':>9}")
print("-" * 51)

parser = argparse.ArgumentParser()
parser.add_argument("model", nargs="?", default="mujoco_menagerie/franka_emika_panda/panda.xml")
args = parser.parse_args()

m = mujoco.MjModel.from_xml_path(args.model)

for i in range(m.njnt):
    name = m.joint(i).name
    adr = m.jnt_qposadr[i]
    limited = m.jnt_limited[i]
    lo, hi = m.jnt_range[i]
    print(f"{name:<15}{adr:>5}  {str(limited):>5}  {lo:>9.4f}{hi:>9.4f}")
