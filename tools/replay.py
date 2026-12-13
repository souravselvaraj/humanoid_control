#!/usr/bin/env python3
"""Replay a humanoid_mujoco qpos log (format "HCQPOS1": magic[8], int32 nq, then records of float64 t and
float64 qpos[nq]) with the same MuJoCo version as the C++ plant. Development tool only: the controllers and
the simulator never need Python.

  uv run --locked --group viz python tools/replay.py LOG --video out.mp4 [--fps 50] [--width 960 --height 540]
  uv run --locked --group viz python tools/replay.py LOG --view            (interactive, needs a display)
  uv run --locked --group viz python tools/replay.py LOG --frame out.png --at 2.5

Offscreen rendering backend: MUJOCO_GL=egl (default here) or osmesa. Videos are encoded by the system ffmpeg.
"""
import argparse
import os
import struct
import subprocess
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import mujoco  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MJCF = os.path.join(ROOT, "humanoid_examples", "humanoid_g1", "description", "g1_23dof_rev_1_0.xml")


def find_mesh_dir():
    for preset in ("release", "dev", "release-cuda"):
        d = os.path.join(ROOT, "build", preset, "_deps", "unitree_rl_gym-src", "resources", "robots", "g1_description", "meshes")
        if os.path.isdir(d):
            return d
    sys.exit("meshes not found: configure the C++ build first (CMake fetches them)")


def load_log(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != b"HCQPOS1\n":
        sys.exit(f"{path}: not a HCQPOS1 log")
    (nq,) = struct.unpack("<i", data[8:12])
    rec = np.frombuffer(data[12:], dtype="<f8")
    rec = rec[: (rec.size // (nq + 1)) * (nq + 1)].reshape(-1, nq + 1)
    return rec[:, 0], rec[:, 1:]


def load_model(mesh_dir):
    spec = mujoco.MjSpec.from_file(MJCF)
    spec.meshdir = mesh_dir
    return spec.compile()


def camera():
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = 1  # pelvis
    cam.distance, cam.azimuth, cam.elevation = 2.8, 135.0, -15.0
    return cam


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--video")
    ap.add_argument("--frame")
    ap.add_argument("--at", type=float, default=0.0)
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--fps", type=int, default=50)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=540)
    a = ap.parse_args()
    t, qpos = load_log(a.log)
    model = load_model(find_mesh_dir())
    if qpos.shape[1] != model.nq:
        sys.exit(f"log nq {qpos.shape[1]} != model nq {model.nq}")
    data = mujoco.MjData(model)

    def set_state(i):
        data.qpos[:] = qpos[i]
        mujoco.mj_forward(model, data)

    if a.view:
        import importlib  # a local "import mujoco.viewer" would shadow the module name in main()
        viewer = importlib.import_module("mujoco.viewer")
        with viewer.launch_passive(model, data) as v:
            t0 = time.time()
            for i in range(len(t)):
                set_state(i)
                v.sync()
                time.sleep(max(0.0, t[i] - (time.time() - t0)))
        return
    # Offscreen framebuffer of this tool's compiled copy (the MJCF default is 640 x 480; file untouched).
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, a.width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, a.height)
    renderer = mujoco.Renderer(model, a.height, a.width)
    cam = camera()
    if a.frame:
        set_state(int(np.searchsorted(t, a.at)))
        renderer.update_scene(data, cam)
        img = renderer.render()
        # Minimal PNG via ffmpeg (no imaging dependency).
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{a.width}x{a.height}",
                        "-i", "-", a.frame], input=img.tobytes(), check=True)
        print(f"wrote {a.frame} (t = {t[int(np.searchsorted(t, a.at))]:.3f} s)")
        return
    if a.video:
        ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{a.width}x{a.height}",
                               "-r", str(a.fps), "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", a.video], stdin=subprocess.PIPE)
        frames = 0
        for tf in np.arange(t[0], t[-1], 1.0 / a.fps):
            set_state(min(int(np.searchsorted(t, tf)), len(t) - 1))
            renderer.update_scene(data, cam)
            ff.stdin.write(renderer.render().tobytes())
            frames += 1
        ff.stdin.close()
        ff.wait()
        print(f"wrote {a.video}: {frames} frames, {t[-1] - t[0]:.2f} s")
        return
    ap.print_help()


if __name__ == "__main__":
    main()
