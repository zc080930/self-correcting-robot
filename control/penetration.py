"""S1-08：桌面穿透判据。

判据 = 运动部件（排除固定在桌上的底座 link0）到 table_top 的最小有符号距离：
  > 0  分开，数值是间隙
  = 0  贴住
  < 0  穿透，绝对值是深度（米）
阈值不写 0：静止接触天然有约 1e-4 m 的数值穿透。
"""

import mujoco
import numpy as np

TABLE_GEOM = "table_top"
BASE_BODY = "link0"
ROBOT_BODY_PREFIXES = ("link", "hand", "left_finger", "right_finger")


def table_geom_id(model):
    return model.geom(TABLE_GEOM).id


def robot_geoms(model, include_base=False):
    """参与判据的 geom：机械臂 + 夹爪，默认排除底座。"""
    ids = []
    for g in range(model.ngeom):
        body = model.body(model.geom_bodyid[g]).name
        if not any(body.startswith(p) for p in ROBOT_BODY_PREFIXES):
            continue
        if not include_base and body == BASE_BODY:
            continue
        ids.append(g)
    return ids


def min_table_distance(model, data, geoms=None, distmax=0.5):
    """返回 (最小有符号距离, 对应 body 名)。调用前会 mj_forward。"""
    mujoco.mj_forward(model, data)
    tid = table_geom_id(model)
    geoms = robot_geoms(model) if geoms is None else geoms
    fromto = np.zeros(6)
    best_dist, best_body = float(distmax), None
    for g in geoms:
        dist = float(mujoco.mj_geomDistance(model, data, g, tid, distmax, fromto))
        if dist < best_dist:
            best_dist, best_body = dist, model.body(model.geom_bodyid[g]).name
    return best_dist, best_body


def table_contacts(model, data, geoms=None):
    """当前与桌面接触的 (body, dist)，dist 为负表示穿入。"""
    tid = table_geom_id(model)
    geoms = set(robot_geoms(model) if geoms is None else geoms)
    hits = []
    for i in range(data.ncon):
        c = data.contact[i]
        if tid not in (c.geom1, c.geom2):
            continue
        other = c.geom2 if c.geom1 == tid else c.geom1
        if other in geoms:
            hits.append((model.body(model.geom_bodyid[other]).name, float(c.dist)))
    return hits


def penetration_depth(model, data, tol=0.0, geoms=None):
    """穿透深度（米）= max(0, -min_dist - tol)。tol 为允许的数值误差。"""
    dist, body = min_table_distance(model, data, geoms=geoms)
    return max(0.0, -(dist + tol)), body
