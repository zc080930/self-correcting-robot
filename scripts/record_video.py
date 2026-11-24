"""S1-10：录 20 秒运动视频（离屏渲染）。

时间基准是仿真时间：帧数 = seconds * fps，每帧之间推进 1/(fps*timestep) 步。
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.reset import arm_qpos_adr, reset_scene
from control.robot_interface import ARM_JOINTS

MODEL = "robot_description/panda/scene_tabletop.xml"
MOVING = (0, 3, 5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--amp", type=float, default=0.25)
    ap.add_argument("--out", default="media/s1_10_motion.mp4")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    reset_scene(m, d)
    adrs = arm_qpos_adr(m)
    home = np.array([float(d.qpos[a]) for a in adrs])

    rng = np.random.default_rng(0)
    phases = rng.uniform(0, 2 * np.pi, len(MOVING))
    freq = 0.2

    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.38, 0.0, 0.22]
    cam.distance = 1.55
    cam.azimuth = 135.0
    cam.elevation = -22.0

    renderer = mujoco.Renderer(m, height=args.height, width=args.width)
    frames = []
    n_frames = int(round(args.seconds * args.fps))
    step_dt = 1.0 / (args.fps * m.opt.timestep)

    frame_idx = 0
    next_frame_time = 0.0
    while frame_idx < n_frames:
        q = home.copy()
        for k, idx in enumerate(MOVING):
            q[idx] += args.amp * np.sin(2 * np.pi * freq * d.time + phases[k])
            jid = m.joint(ARM_JOINTS[idx]).id
            lo, hi = m.jnt_range[jid]
            q[idx] = float(np.clip(q[idx], lo, hi))
        for i, value in enumerate(q):
            d.ctrl[m.actuator(f"actuator{i + 1}").id] = float(value)

        mujoco.mj_step(m, d)

        if d.time >= next_frame_time - 1e-9:
            renderer.update_scene(d, camera=cam)
            frames.append(renderer.render())
            frame_idx += 1
            next_frame_time = frame_idx / args.fps

    renderer.close()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        import imageio.v2 as imageio

        with imageio.get_writer(
            out, fps=args.fps, codec="libx264", quality=8, macro_block_size=16
        ) as writer:
            for frame in frames:
                writer.append_data(frame)
        print(f"video={out} frames={len(frames)} fps={args.fps} seconds={len(frames)/args.fps:.2f}")
        print(f"size={out.stat().st_size} B")
    except Exception as exc:  # 没有编码器时退化成 PNG 序列
        png_dir = out.with_suffix("")
        png_dir.mkdir(parents=True, exist_ok=True)
        import imageio.v2 as imageio

        for i, frame in enumerate(frames):
            imageio.imwrite(png_dir / f"frame_{i:04d}.png", frame)
        print(f"video encoder failed ({exc}); wrote {len(frames)} PNGs to {png_dir}")


if __name__ == "__main__":
    raise SystemExit(main())
