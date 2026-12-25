#!/usr/bin/env python3
import csv
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from robot import Robot, pose_error

# Compare every remaining XML element, ignoring comments and formatting.
here = Path(__file__).resolve().parent
root = ET.parse(here.parent / 'Gento_Skye_v1_mj_sdk.urdf').getroot()
for node in root.iter():
    for child in list(node):
        if child.tag in ('visual', 'collision'):
            node.remove(child)
expected = ET.canonicalize(ET.tostring(root, encoding='unicode'), strip_text=True)
stored = ET.canonicalize(from_file=here / 'urdf' / 'Gento_Skye_wbc.urdf', strip_text=True)
assert stored == expected, 'Stored URDF differs from the stripped root URDF; run wbc_alg/make_urdf.py'

rng = np.random.default_rng(42)
q0 = np.r_[.54, -.3, 0., np.tile([.2, -.5, .4, -.8, .3, .2, -.3], 2)]
w = Robot()
h = 1e-6
for trial in range(5):
    q = q0 + rng.uniform(-.1, .1, 17)
    poses, J = w.kinematics(q); ms, grad = w.manipulability(J)
    for j in range(17):
        x = q.copy(); x[j] += h
        p2, J2 = w.kinematics(x)
        for arm in range(2):
            assert np.max(np.abs(pose_error(poses[arm], p2[arm]) / h - J[arm, :, j])) < 2e-6
        if j >= 3:
            numerical = (w.manipulability(J2)[0][(j-3)//7] - ms[(j-3)//7]) / h
            assert abs(numerical - grad[j]) < 2e-5, (numerical, grad[j])
base = Path(__file__).resolve().parents[2] / 'ik_replay_specified'
if not base.exists():
    print('SKIP initial FK: data folder absent')
else:
    with (base / 'initial.csv').open(encoding='utf-8-sig', newline='') as f: rows = list(csv.reader(f))[1:]
    assert len(rows) == 7
    for row in rows:
        q = np.array(row[3:20], float); poses, _ = w.kinematics(q)
        tcp = np.load(base / row[0], allow_pickle=False)['tcp_mm'][0]
        expected = tcp[:, :3, 3] / 1000 + [0.18048, 0, 0.36213]
        assert np.max(np.linalg.norm(poses[:, :3, 3] - expected, axis=1)) < .00002, row[0]
        assert np.max(np.linalg.norm(Rotation.from_matrix(tcp[:, :3, :3] @ poses[:, :3, :3].transpose(0, 2, 1)).as_rotvec(), axis=1)) < 1e-4
print('All robot tests passed')
