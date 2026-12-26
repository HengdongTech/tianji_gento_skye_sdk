"""Run on a PC or Orin, only against the non-ROS executable and a temporary data directory."""
import argparse
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import numpy as np


def run(exe, root, models, cwd, mode, fault, full, name):
    cmd = [str(exe), str(root), name, mode, str(models), "-", fault]
    if full:
        cmd += ['--speed', '1']
    result = subprocess.run(cmd, cwd=cwd, env=dict(os.environ, PY=sys.executable),
                            timeout=80, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    print(result.stdout, flush=True)
    if result.returncode != 1:
        raise AssertionError("expected a controlled abort")
    return (cwd/"result.txt").read_text(), np.loadtxt(cwd/'sent.csv', delimiter=',', skiprows=1)


def test(args):
    root, exe, model = (x.resolve() for x in [args.root, args.exe, args.models])
    if exe.name != 'reach_online_check':
        raise ValueError('use the offline-only test executable')
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        # No plans/ directory is mounted. The same worker and only the input HDF5 are available.
        (tmp/'data').symlink_to(root/'data')
        (tmp/'wbc_alg').mkdir()
        src = (root/'wbc_alg'/'online_reach570.py').read_text()
        code = "import sys\nsys.path.insert(0, " + repr(str((root/'wbc_alg').resolve())) + ")\n" + src
        for fault, expected in [('interrupt','interrupted'),('nan','invalid IK sequence'),
                                ('sequence','invalid IK sequence'),('feedback','injected feedback failure'),
                                ('EOF','IK worker'),('hang','online IK timeout')]:
            insert = ''
            if fault == 'EOF':
                insert = 'if i == 500: return\n            '
            if fault == 'hang':
                insert = 'if i == 12: time.sleep(1.)\n            '
            worker = code.replace('start = time.monotonic_ns()',insert+'start = time.monotonic_ns()')
            (tmp/'wbc_alg'/'online_reach570.py').write_text(worker)
            dst = tmp/fault
            dst.mkdir()
            info, rows = run(exe,tmp,model,dst,'--clock' if fault=='hang' else '--verify',fault,args.full,args.name)
            assert expected in info, info
            if fault == 'feedback':
                assert len(rows) == 700
            else:
                assert np.all(rows[-40:,3] == 4)
                assert np.max(abs(np.diff(rows[-40:,5:22],axis=0))) < 1e-10
            assert np.isfinite(rows).all()
            vel = np.diff(rows[:,5:22],axis=0)/.005
            acc = np.r_[1.5, np.radians([400,400]+[450,450,900,900,900,900,900]*2)]
            assert (abs(np.diff(vel,axis=0)) <= .005*acc+1e-7).all()
    print('All producer, interruption and feedback failure tests passed')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--models', type=Path, required=True)
    p.add_argument('--exe', type=Path, required=True)
    p.add_argument('--full',action='store_true')
    p.add_argument('--name', choices=('flip71', '000049', '000001'), default='flip71')
    test(p.parse_args())
