import subprocess
import sys
from pathlib import Path

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
IK = HERE / '.ik'
SCRIPTS = IK / 'scripts/tcp_ik'


def demo():
    t = np.arange(241) / 30
    s = np.sin(t * np.pi / 8)**2
    w = np.sin(t * np.pi / 4)
    a = np.zeros((len(t), 21))
    for sign, start in [(1, 0), (-1, 8)]:
        q = np.tile([17.47, -43.308, 11.804, -79.761, -10.7, -2.874, 9.134], (len(t), 1))
        q[:, 0] += 18*s + sign*6*w
        q[:, 1] += 12*w
        q[:, 3] += 43*s
        q[:, 4] += 15*w
        q[:, ::2] *= sign
        a[:, start:start+7] = np.radians(q)
    a[:, 16] = .55 + .09*s
    a[:, 17] = np.radians(17*w)
    a[:, 18] = np.radians(-6-26*s)
    path = OUT / 'demo.h5'
    with h5py.File(path, 'w') as f:
        f['action'] = a
        f['timestamps/action_ns'] = np.rint(t*1e9).astype('int64')
    return path


def solve(path, mode):
    suffix = {'sdk': 'sdk_default', 'v5': 'realtime'}[mode]
    log = OUT / (mode + '.npz')
    subprocess.run([sys.executable, SCRIPTS / f'replay_wholebody_ik_{suffix}.py',
                    '--episode-path', path, '--dry-run', '--sdk-dir', IK / 'SDK/00040701',
                    '--arm-ini', IK / 'arm.ini', '--log', log, '--speed', '1000'], check=True)
    return np.load(log)


if __name__ == '__main__':
    path = demo()
    for mode in ('sdk', 'v5'):
        solve(path, mode)
