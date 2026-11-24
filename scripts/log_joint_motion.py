"""S1-09：录一段 20 秒关节运动到 CSV。

轨迹 = home + 三根关节的正弦，写在 json 之外只靠参数复现（seed 留在 meta）。
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.motion_log import CsvLogger, git_commit
from control.penetration import min_table_distance
from control.reset import arm_qpos_adr, reset_scene
from control.robot_interface import ARM_JOINTS

MODEL = "robot_description/panda/scene_tabletop.xml"
MOVING = (0, 3, 5)          # joint1 / joint4 / joint6


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--rate", type=float, default=100.0, help="采样频率 Hz")
    ap.add_argument("--amp", type=float, default=0.25, help="正弦幅度 rad")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="results/s1_09_joint_motion.csv")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    reset_scene(m, d)
    adrs = arm_qpos_adr(m)
    hand = m.body("hand").id
    home = np.array([float(d.qpos[a]) for a in adrs])

    rng = np.random.default_rng(args.seed)
    phases = rng.uniform(0, 2 * np.pi, len(MOVING))
    freq = 0.2
    sample_dt = 1.0 / args.rate
    next_sample = 0.0
    rows = 0

    meta = {
        "model": MODEL,
        "commit": git_commit(),
        "timestep": float(m.opt.timestep),
        "seed": args.seed,
        "seconds": args.seconds,
        "rate_hz": args.rate,
        "amp_rad": args.amp,
        "joints_moving": [ARM_JOINTS[i] for i in MOVING],
        "home": [round(float(x), 4) for x in home],
    }

    with CsvLogger(args.out, meta=meta) as log:
        while d.time < args.seconds:
            q = home.copy()
            for k, idx in enumerate(MOVING):
                q[idx] += args.amp * np.sin(2 * np.pi * freq * d.time + phases[k])
                jid = m.joint(ARM_JOINTS[idx]).id
                lo, hi = m.jnt_range[jid]
                q[idx] = float(np.clip(q[idx], lo, hi))
            for i, value in enumerate(q):
                d.ctrl[m.actuator(f"actuator{i + 1}").id] = float(value)

            mujoco.mj_step(m, d)

            if d.time >= next_sample:
                dist, _ = min_table_distance(m, d)
                row = {"t": round(float(d.time), 4), "seed": args.seed}
                for i, adr in enumerate(adrs):
                    row[f"q{i + 1}"] = round(float(d.qpos[adr]), 6)
                    row[f"qd{i + 1}"] = round(float(d.qvel[adr]), 6)
                    row[f"ctrl{i + 1}"] = round(float(q[i]), 6)
                row["ee_x"] = round(float(d.xpos[hand][0]), 5)
                row["ee_y"] = round(float(d.xpos[hand][1]), 5)
                row["ee_z"] = round(float(d.xpos[hand][2]), 5)
                row["grip"] = round(float(np.mean(d.qpos[7:9])), 6)
                row["table_dist"] = round(float(dist), 5)
                log.log(row)
                rows += 1
                next_sample += sample_dt

    out = Path(args.out)
    print(f"rows={rows} seconds={d.time:.2f} file={out} size={out.stat().st_size} B")
    print(f"max |qvel| = {np.abs(d.qvel[:7]).max():.3f} rad/s")


if __name__ == "__main__":
    raise SystemExit(main())
