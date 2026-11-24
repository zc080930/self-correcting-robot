"""S1-10：画坐标系示意图（front x-z / top x-y），并导出 frame CSV。

桌面用 geom 的世界位姿画，不假设它在原点：table_top 中心在 (0.3, 0, -0.02)。
"""

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.penetration import min_table_distance
from control.reset import reset_scene
from control.robot_interface import ARM_JOINTS

MODEL = "robot_description/panda/scene_tabletop.xml"


def draw_arrow(ax, origin, vec, color, label):
    ax.arrow(
        origin[0], origin[1], vec[0], vec[1],
        head_width=0.012, head_length=0.018, length_includes_head=True,
        color=color, linewidth=1.2,
    )
    ax.text(origin[0] + vec[0] * 1.08, origin[1] + vec[1] * 1.08, label, color=color, fontsize=7)


def main():
    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    reset_scene(m, d)

    hand = d.xpos[m.body("hand").id].copy()
    clearance, body = min_table_distance(m, d)

    joint_ids = [m.joint(name).id for name in ARM_JOINTS]
    anchors = np.array([d.xanchor[j] for j in joint_ids])
    axes = np.array([d.xaxis[j] for j in joint_ids])

    tid = m.geom("table_top").id
    tc = d.geom_xpos[tid]
    ts = m.geom_size[tid]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5.2))

    # front view: x-z
    ax1.add_patch(plt.Rectangle((tc[0] - ts[0], tc[2] - ts[2]), 2 * ts[0], 2 * ts[2],
                                color="#c9b18a", alpha=0.85))
    ax1.text(tc[0] - ts[0] + 0.02, tc[2] + 0.004, "table_top (z = 0)", fontsize=7, color="#5a4a2f")
    draw_arrow(ax1, (0, 0), (0.14, 0), "#c0392b", "x")
    draw_arrow(ax1, (0, 0), (0, 0.14), "#2c3e50", "z")
    for i, (a, ax_) in enumerate(zip(anchors, axes), start=1):
        ax1.plot(a[0], a[2], "o", ms=4, color="#1f6feb")
        ax1.text(a[0] + 0.012, a[2] + 0.012 + 0.02 * (i % 2), f"j{i}", fontsize=7)
        ax1.arrow(a[0], a[2], ax_[0] * 0.07, ax_[2] * 0.07,
                  head_width=0.008, color="#7d3c98", alpha=0.75, linewidth=0.9)
    ax1.plot(hand[0], hand[2], "*", ms=12, color="#d35400")
    ax1.text(hand[0] + 0.015, hand[2] + 0.02, "hand", fontsize=7, color="#d35400")
    ax1.set_xlim(-0.3, 1.0)
    ax1.set_ylim(-0.12, 1.05)
    ax1.set_aspect("equal")
    ax1.set_xlabel("x [m]")
    ax1.set_ylabel("z [m]")
    ax1.set_title("Front view (x-z)", fontsize=10)
    ax1.grid(alpha=0.25)

    # top view: x-y
    ax2.add_patch(plt.Rectangle((tc[0] - ts[0], tc[1] - ts[1]), 2 * ts[0], 2 * ts[1],
                                color="#c9b18a", alpha=0.35))
    for name, marker in (("block", "s"), ("obstacle", "^"), ("toolbox", "P"), ("tray", "o")):
        p = d.xpos[m.body(name).id]
        ax2.plot(p[0], p[1], marker, ms=6, color="#444444")
        ax2.text(p[0] + 0.02, p[1] + 0.02, name, fontsize=7, color="#444444")
    draw_arrow(ax2, (0, 0), (0.14, 0), "#c0392b", "x")
    draw_arrow(ax2, (0, 0), (0, 0.14), "#27ae60", "y")
    for i, (a, ax_) in enumerate(zip(anchors, axes), start=1):
        ax2.plot(a[0], a[1], "o", ms=4, color="#1f6feb")
        ax2.text(a[0] + 0.015, a[1] + 0.015 + 0.035 * (i % 3), f"j{i}", fontsize=7)
        ax2.arrow(a[0], a[1], ax_[0] * 0.07, ax_[1] * 0.07,
                  head_width=0.008, color="#7d3c98", alpha=0.75, linewidth=0.9)
    ax2.plot(hand[0], hand[1], "*", ms=12, color="#d35400")
    ax2.set_xlim(-0.3, 1.0)
    ax2.set_ylim(-0.55, 0.55)
    ax2.set_aspect("equal")
    ax2.set_xlabel("x [m]")
    ax2.set_ylabel("y [m]")
    ax2.set_title("Top view (x-y)", fontsize=10)
    ax2.grid(alpha=0.25)

    fig.suptitle(
        f"Robot frames at home: hand ({hand[0]:.2f}, {hand[1]:.2f}, {hand[2]:.2f}) m, "
        f"min clearance to table = {clearance:.3f} m ({body})",
        fontsize=9,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))

    out = Path("media/s1_10_frames.png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)

    csv_path = Path("media/s1_10_frames.csv")
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["kind", "name", "x", "y", "z"])
        w.writerow(["body", "hand", *[round(float(v), 4) for v in hand]])
        for i, a in enumerate(anchors, start=1):
            w.writerow(["joint", f"joint{i}", *[round(float(v), 4) for v in a]])
        for name in ("block", "obstacle", "toolbox", "tray"):
            p = d.xpos[m.body(name).id]
            w.writerow(["body", name, *[round(float(v), 4) for v in p]])
    print(f"figure={out} csv={csv_path}")
    print(f"hand=({hand[0]:.3f}, {hand[1]:.3f}, {hand[2]:.3f}) clearance={clearance:.4f} via {body}")


if __name__ == "__main__":
    raise SystemExit(main())
