"""S1-05：7 根臂关节的读写封装 + 限位检查。

读 = data.qpos（当前角，弧度）
写 = data.ctrl（目标角，弧度）
越界 = raise ValueError，不是 clamp。
手指两根（finger_joint1/2）暂不在这里，留给夹爪方法再处理。
"""
import mujoco

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]


class ArmInterface:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.m = model
        self.d = data
        self.names = ARM_JOINTS

        # 启动时把「读索引 / 写索引 / 限位」一次性查好，存起来
        self._read = []
        self._write = []
        self._lo = []
        self._hi = []
        for name in self.names:
            jnt_id = model.joint(name).id
            self._read.append(int(model.jnt_qposadr[jnt_id]))
            self._lo.append(float(model.jnt_range[jnt_id][0]))
            self._hi.append(float(model.jnt_range[jnt_id][1]))
        for i in range(7):
            self._write.append(model.actuator(f"actuator{i+1}").id)

    def get_joint_state(self):
        """读：机器人 → 你，返回 7 个关节角（弧度）。"""
        angles = []
        for adr in self._read:
            angles.append(self.d.qpos[adr])
        return angles

    def set_joint_target(self, q):
        """写：你 → 机器人。目标角（弧度），越界直接 raise，合法才写。"""
        if len(q) != 7:
            raise ValueError(f"需要 7 个关节角，收到 {len(q)} 个")

        # 先全部检查，任何一根越界就拒
        for i, value in enumerate(q):
            if value < self._lo[i] or value > self._hi[i]:
                raise ValueError(
                    f"{self.names[i]} 越界：给 {value:.4f}，"
                    f"合法区间 [{self._lo[i]:.4f}, {self._hi[i]:.4f}]"
                )

        # 全合法，才写进 ctrl
        for i, value in enumerate(q):
            self.d.ctrl[self._write[i]] = value
