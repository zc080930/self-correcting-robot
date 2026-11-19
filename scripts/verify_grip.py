import math
import mujoco

m = mujoco.MjModel.from_xml_path("robot_description/panda/scene_tabletop.xml")
d = mujoco.MjData(m)

def qpos_adr(joint_name):
    return int(m.jnt_qposadr[m.joint(joint_name).id])   # 别靠顺序猜

# ① home 姿态
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)

# ② 两垫片中心 → 方块放中间（用真实几何，不靠手算偏移）
lf, rf = m.body("left_finger").id, m.body("right_finger").id
pads = [g for g in range(m.ngeom)
        if m.geom_bodyid[g] in (lf, rf) and abs(float(m.geom_size[g, 1]) - 0.004) < 1e-6]
p1 = d.geom_xpos[pads[0]]           # 分别是左右指的主垫片中心
p2 = d.geom_xpos[pads[1]]
mid = (p1 + p2) / 2
b = qpos_adr("block_free")
d.qpos[b:b+3] = mid                 # 方块中心 = 两垫片中点
d.qpos[b+3:b+7] = [1, 0, 0, 0]      # 四元数：不旋转
mujoco.mj_forward(m, d)
print("pad centers:", p1.round(3), p2.round(3), "block:", mid.round(3))

# ③ 闭合到 28.8 mm（实测：37/40 mm 目标会打滑，需 ~11 mm 闭合量才夹得稳），
#    闭合阶段锁住方块（模拟环境把方块摆在指间），闭合完成后放开
act8 = m.actuator("actuator8").id
j1 = qpos_adr("finger_joint1")
bd = int(m.jnt_dofadr[m.joint("block_free").id])
d.ctrl[act8] = 90
for _ in range(300):
    d.qpos[b:b+3] = mid
    d.qpos[b+3:b+7] = [1, 0, 0, 0]
    d.qvel[bd:bd+6] = 0
    mujoco.mj_step(m, d)
for _ in range(300):                # 放开，让物理接管
    mujoco.mj_step(m, d)
gap = 2 * float(d.qpos[j1])
z0 = float(d.body("block").xpos[2])
print("after release: gap=%.1f mm  ncon=%d  block_z=%.3f" % (gap*1000, d.ncon, z0))

# ④ 扰动 3 秒（腕关节 ±0.15 rad）；判据用"方块相对手的位置漂移"，而不是世界坐标
rel0 = (d.body("block").xpos - d.body("hand").xpos).copy()
act7 = m.actuator("actuator7").id
q7 = qpos_adr("joint7")
q7_home = float(d.qpos[q7])
t = 0.0
for _ in range(1500):
    d.ctrl[act7] = q7_home + 0.15 * math.sin(2 * t)
    t += 0.002
    mujoco.mj_step(m, d)
gap2 = 2 * float(d.qpos[j1])
drift = float(((d.body("block").xpos - d.body("hand").xpos - rel0) ** 2).sum() ** 0.5)
print("after perturb: gap=%.1f mm  drift=%.1f mm  ncon=%d" % (gap2*1000, drift*1000, d.ncon))
