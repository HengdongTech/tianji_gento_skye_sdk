"""Render saved dynamics with reference TCPs in green."""
import os
import subprocess

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj
import numpy as np

from solve import OUT
import sys

folder = OUT / "live" if "--live" in sys.argv else OUT
if "--bag-delay" in sys.argv:
    folder = OUT / "live_delay"
fps = 15 if folder != OUT else 30

m = mj.MjModel.from_xml_path(str(OUT/'skye.xml'))
m.vis.headlight.ambient[:] = 0.55
d = mj.MjData(m)
cam = mj.MjvCamera()
mj.mjv_defaultCamera(cam)
cam.lookat[:] = [.26, 0, .86]
cam.distance, cam.azimuth, cam.elevation = 2.55, 150, -13
logs = [np.load(folder/f'{mode}_sim.npz') for mode in ('sdk', 'v5')]
t = logs[0]['t']
overlay = ','.join(f"drawtext=text='{label}':x={x}:y=18:fontsize=21:fontcolor=white"
                   for label, x in [('SDK default', 20), ('Plan 5', 500)])
with mj.Renderer(m, height=480, width=480) as renderer, subprocess.Popen([
        'ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pixel_format', 'rgb24',
        '-video_size', '960x480', '-framerate', str(fps), '-i', '-', '-vf', overlay,
        '-vcodec', 'libx264', '-pix_fmt', 'yuv420p', str(folder/'compare.mp4')],
        stdin=subprocess.PIPE) as proc:
    for ts in np.arange(0, t[-1]+1e-8, 1/fps):
        i = np.abs(t-ts).argmin()
        frames = []
        for log in logs:
            d.qpos[:] = log['qpos'][i]
            mj.mj_forward(m, d)
            renderer.update_scene(d, camera=cam)
            scene = renderer.scene
            for p in log['target'][i]:
                mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_SPHERE,
                                np.full(3, .027), p[:3], np.eye(3).flatten(),
                                np.array([.1, 1., .4, .85], dtype=np.float32))
                scene.ngeom += 1
            frames.append(renderer.render().copy())
        proc.stdin.write(np.hstack(frames).tobytes())
if proc.returncode:
    raise RuntimeError('ffmpeg failed')
