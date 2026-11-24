"""S1-07：确定性复位（reset）。

一次复位要恢复的不止 qpos。MuJoCo 的状态有六块：
qpos / qvel / ctrl / act / time / qacc_warmstart，少清一块，
批量实验里就会变成"同一个 seed，两种结果"。

mj_resetDataKeyframe 内部已经调用 mj_resetData：
它会把 qpos 摆回存档、qvel / act / time / qacc_warmstart 清零、
ctrl 设成 key_ctrl。这里额外做的只有两件事——按需抖动臂关节、
刷新派生量（xpos / site_xpos）。
"""

import hashlib

import mujoco
import numpy as np

from control.robot_interface import ARM_JOINTS

HOME_KEY_NAMES = ("home", "start", "rest")


def home_key_id(model):
    """返回 home 关键帧的编号；模型里一个关键帧都没有时返回 None。"""
    names = [model.key(i).name for i in range(model.nkey)]
    for candidate in HOME_KEY_NAMES:
        if candidate in names:
            return names.index(candidate)
    return 0 if names else None


def arm_qpos_adr(model):
    """7 根臂关节在 qpos 里的下标（不要假设是 0..6）。"""
    return [int(model.jnt_qposadr[model.joint(name).id]) for name in ARM_JOINTS]


def state_fingerprint(data):
    """把 qpos 压成 8 位短码，用来比较两次开局是否逐比特一致。"""
    return hashlib.sha1(np.ascontiguousarray(data.qpos).tobytes()).hexdigest()[:8]


def reset_scene(model, data, seed=None, jitter=0.0):
    """复位到 home。

    seed=None          → 精确回 home，机器人保持不动。
    seed=int, jitter>0 → 在 home 附近 ±jitter 弧度随机起步；
                         这是整个函数里唯一的随机来源。
    """
    key_id = home_key_id(model)
    if key_id is None:
        mujoco.mj_resetData(model, data)
    else:
        mujoco.mj_resetDataKeyframe(model, data, key_id)

    if seed is not None and jitter > 0.0:
        rng = np.random.default_rng(seed)
        offsets = rng.uniform(-jitter, jitter, size=len(ARM_JOINTS))
        for i, (name, offset) in enumerate(zip(ARM_JOINTS, offsets)):
            jid = model.joint(name).id
            adr = int(model.jnt_qposadr[jid])
            lo, hi = model.jnt_range[jid]
            q = float(np.clip(data.qpos[adr] + offset, lo, hi))
            data.qpos[adr] = q
            # 命令值跟着抖后的姿态走，否则位置伺服会把手臂拉回 home
            data.ctrl[model.actuator(f"actuator{i + 1}").id] = q

    mujoco.mj_forward(model, data)   # 刷新 xpos / site_xpos
    return state_fingerprint(data)
