"""Validate streamed joint solutions against the two unmodified dry-run loops."""
import subprocess
import sys

import h5py
import numpy as np

from run import joints
from solve import IK, OUT, SCRIPTS

folder = OUT/'live'
data = np.load(folder/'tcp.npz')
a = np.zeros((len(data['t']), 21))
a[:, :7], a[:, 8:15] = np.radians(data['arms_deg']).transpose(1,0,2)
a[:, 16] = data['body_mm_deg'][:,0]/1000
a[:, [18,17]] = np.radians(data['body_mm_deg'][:,1:])
path = folder/'feedback_as_action.h5'
with h5py.File(path, 'w') as f:
    f['action'] = a
    f['timestamps/action_ns'] = data['timestamp_ns']
for mode, suffix in [('sdk','sdk_default'), ('v5','realtime')]:
    file = folder/f'{mode}_reference.npz'
    subprocess.run([sys.executable, SCRIPTS/f'replay_wholebody_ik_{suffix}.py',
                    '--episode-path', path, '--dry-run', '--sdk-dir', IK/'SDK/00040701',
                    '--arm-ini', IK/'arm.ini', '--log', file, '--speed', '1000'], check=True)
    ref = np.load(file)
    live = np.load(folder/f'{mode}_sim.npz')
    np.testing.assert_array_equal(ref['fail'].reshape(len(a),-1)!=0, live['fail'])
    np.testing.assert_allclose(joints(ref['body'], ref['q']), live['goal'], atol=1e-8, rtol=0)
    print(mode, 'passed', len(a), flush=True)

# Export world-frame target matrices and per-frame errors to a spreadsheet-friendly file.
columns = ['time_s']
values = [data['t']]
for i, side in enumerate(['left', 'right']):
    for row in range(3):
        for col in range(4):
            columns.append(f'{side}_T{row}{col}' + ('_mm' if col == 3 else ''))
            values.append(data['tcp_mm'][:,i,row,col])
for mode in ['sdk', 'v5']:
    log = np.load(folder/f'{mode}_sim.npz')
    columns.extend([mode+'_fail', mode+'_ik_ms'])
    values.extend([log['fail'].any(1), log['ik_ms']])
    for i, side in enumerate(['left','right']):
        columns.append(f'{mode}_{side}_urdf_error_mm')
        values.append(1000*np.linalg.norm(log['actual'][:,i,:3]-log['target'][:,i,:3],axis=1))
np.savetxt(folder/'frames.csv', np.column_stack(values), delimiter=',', fmt='%.10g',
           header=','.join(columns), comments='')
