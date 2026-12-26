"""Offline Home check for the original V5 replay. No controller I/O."""
import csv
import json
import sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

import h5py
import numpy as np

OUT = Path(__file__).resolve().parent / 'out/apex/home'
HOME = np.array([.659999, -3.74507e-08, -7.49014e-08,
                 1.57926, -1.13496, -1.18044, -1.56286, -.430087, -.141804, .301389,
                 -1.58092, -1.12866, 1.17558, -1.56508, .421145, -.145694, -.303004])
ORDER = [16, 18, 17, *range(7), *range(8, 15)]


def inspect(path):
    row = dict(file='/'.join(path.parts[-2:]))
    try:
        with h5py.File(path, 'r') as h:
            states = h['states/values']
            ns = h['states/timestamp_ns'][:].astype('int64')
            names = json.loads(h.attrs['joint_names'])
            units = json.loads(h.attrs['state_units'])
            if ([names[i] for i in ORDER] != ['lift','waist_pitch','waist_yaw'] +
                    [f'{s}_joint_{i}' for s in ('left','right') for i in range(7)]
                    or [units[i] for i in ORDER] != ['meter']+['radian']*16
                    or states.shape != (len(ns), 21) or len(ns)<2
                    or np.any(np.diff(ns)<1000000)):
                raise ValueError('schema/clock')
            row.update(n=len(ns), start_ns=int(ns[0]))
            modes = [('raw', 0)]
            if 'actions/timestamp_ns' in h and len(h['actions/timestamp_ns']):
                t0 = int(h['actions/timestamp_ns'][0])
                i = int(np.argmin(np.abs(ns-t0)))
                row.update(action_idx=i, offset_ms=(ns[i]-t0)/1e6, preroll_s=(ns[i]-ns[0])/1e9)
                if abs(ns[i]-t0)<=20_000_000 and i<len(ns)-1:
                    modes.append(('aligned', i))
            for label,i in modes:
                x = states[i].astype(float)[ORDER]
                if not np.isfinite(x).all():
                    raise ValueError('nonfinite')
                err = np.abs(x-HOME)
                row[label+'_lift_mm'] = 1000*err[0]
                row[label+'_angle_deg'] = np.degrees(err[1:].max())
                row[label+'_q'] = x.tolist()
    except Exception as e:
        row['error']=str(e)
    return row


if __name__ == '__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    files = sorted(Path(sys.argv[1]).glob('*/*.hdf5'))
    with ProcessPoolExecutor(6) as pool, (OUT/'starts.jsonl').open('w') as f:
        for i,r in enumerate(pool.map(inspect,files,chunksize=4)):
            print(json.dumps(r),file=f,flush=True)
            if (i+1)%100==0: print(i+1,flush=True)
