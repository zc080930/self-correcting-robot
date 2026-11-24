"""S1-08：逐关节扫掠，检查机械臂是否穿桌面。

一次只动一根关节，其余回 home；每个目标点先收敛再测。
判据见 control/penetration.py（排除底座 link0）。
"""

import argparse
import csv
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.penetration import min_table_distance, table_contacts
from control.reset import arm_qpos_adr, reset_scene
from control.robot_interface import ARM_JOINTS

MODEL = "robot_description/panda/scene_tabletop.xml"


def set_arm(m, d, q):
    for i, value in enumerate(q):
        d.ctrl[m.actuator(f"actuator{i + 1}").id] = value


def run_sweep(m, d, points=21, steps=400, margin=0.02):
    """返回 (rows, home)。每行一根关节的一个目标点。"""
    reset_scene(m, d)
    adrs = arm_qpos_adr(m)
    home = [float(d.qpos[a]) for a in adrs]
    rows = []
    for idx, name in enumerate(ARM_JOINTS):
        jid = m.joint(name).id
        lo, hi = (float(x) for x in m.jnt_range[jid])
        for target in np.linspace(lo + margin, hi - margin, points):
            reset_scene(m, d)
            q = list(home)
            q[idx] = float(target)
            set_arm(m, d, q)
            for _ in range(steps):
                mujoco.mj_step(m, d)
            dist, body = min_table_distance(m, d)
            hits = table_contacts(m, d)
            rows.append(
                {
                    "joint": name,
                    "target": round(float(target), 4),
                    "qpos": round(float(d.qpos[adrs[idx]]), 4),
                    "settle": round(abs(float(d.qpos[adrs[idx]]) - float(target)), 4),
                    "min_dist": round(dist, 5),
                    "body": body or "",
                    "contacts": len(hits),
                    "depth": round(max(0.0, -dist), 5),
                }
            )
    return rows, home


def summarise(rows):
    out = []
    for name in ARM_JOINTS:
        sub = [r for r in rows if r["joint"] == name]
        worst = min(sub, key=lambda r: r["min_dist"])
        out.append(
            {
                "joint": name,
                "min_dist": worst["min_dist"],
                "at_target": worst["target"],
                "body": worst["body"],
                "max_depth": max(r["depth"] for r in sub),
                "contacts": sum(r["contacts"] for r in sub),
            }
        )
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--points", type=int, default=21)
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--margin", type=float, default=0.02)
    ap.add_argument("--tol", type=float, default=0.002, help="允许的穿透（米）")
    ap.add_argument("--out", default="results/s1_08_joint_sweep.csv")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    rows, home = run_sweep(m, d, args.points, args.steps, args.margin)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summary = summarise(rows)
    print(f"{'joint':8s} {'min_dist':>9s} {'at':>8s} {'depth':>8s} {'body':>13s} {'contacts':>8s}")
    for s in summary:
        print(
            f"{s['joint']:8s} {s['min_dist']:9.5f} {s['at_target']:8.3f} "
            f"{s['max_depth']:8.5f} {s['body']:>13s} {s['contacts']:8d}"
        )

    worst = min(s["max_depth"] for s in summary)
    print(f"rows={len(rows)} home={[round(x,3) for x in home]}")
    print(f"worst depth = {worst:.5f} m (tol {args.tol}) -> {'PASS' if worst <= args.tol else 'FAIL'}")
    return 0 if worst <= args.tol else 1


if __name__ == "__main__":
    raise SystemExit(main())
