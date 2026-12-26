"""Negative input tests and legacy 21-column HDF5 layout checks without ROS."""
import argparse
from pathlib import Path
import subprocess
import tempfile

import h5py
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        ep = Path(tmp) / 'test.h5'
        q = np.zeros((4, 21))
        q[:, 16], q[:, 17], q[:, 18] = .55, .1, -.2
        # Use a nonsingular start. At low manipulability a stationary TCP allows null-space motion.
        q[:, :7] = q[:, 8:15] = [.2, -.5, .4, -.8, .3, .2, -.3]
        q[:, 19], q[:, 20] = .03, .13
        q[:, 7], q[:, 15] = 1., .25
        ts = np.arange(4, dtype=np.int64)*33333333
        base = [args.exe.resolve(), ep, '--model', args.model, '--fixed']
        for i, (values, stamps) in enumerate([('action','timestamps/action_ns'),
                                              ('actions/values','actions/timestamp_ns'),
                                              ('states/values','states/timestamp_ns')]):
            with h5py.File(ep, 'a') as f:
                q[:, 16] += .01
                f[values] = q
                f[stamps] = ts
            path = Path(tmp) / f'{i}.csv'
            subprocess.run([*base,'--log',path], check=True, capture_output=True)
            data = np.loadtxt(path, skiprows=1, delimiter=',')
            np.testing.assert_allclose(data[0, 8:25], q[0, [16,18,17,*range(7),*range(8,15)]], atol=1e-12)
            np.testing.assert_allclose(data[0, 42:44], q[0,19:21], atol=1e-12)
            if np.max(abs(data[:,8:25] - data[0,8:25])) > 1e-8:
                raise AssertionError('static replay drift')
        for invalid in (['--execute'],['--speed','nan'],['--source-hz','0'],['--filter-hz','31']):
            if not subprocess.run([*base,*invalid], input=b'', capture_output=True).returncode:
                raise AssertionError('unexpected success '+str(invalid))
        for states, times in [(q[:,:20],ts), (q,ts[::-1]), (q,ts[1:]), (q*np.nan,ts)]:
            with h5py.File(ep, 'w') as f:
                f['states/values'] = states
                f['states/timestamp_ns'] = times
            if not subprocess.run(base, capture_output=True).returncode:
                raise AssertionError('invalid episode accepted')
        print('Episode layout and input rejection tests passed')


if __name__ == '__main__':
    main()
