"""Read existing bench_orin.py outputs. No ROS imports or robot access."""
import argparse
from pathlib import Path
import numpy as np


def report(folder):
    wall, cpu = np.loadtxt(folder / 'steps.csv', delimiter=',', ndmin=2).T
    with np.load(folder / 'dry.npz', allow_pickle=False) as log:
        missed = np.count_nonzero(log['lateness'] > .005)
        gaps = np.diff(log['t']) * 1000
        reason = str(log['reason'])
        max_step = log['step_time'].max() * 1000
    print(folder.name, reason)
    for name, vals in [('wall', wall), ('thread CPU', cpu)]:
        n = np.count_nonzero(vals >= 5)
        print(f'  {name:10s} >=5ms {n:4d}/{len(vals)} ({100*n/len(vals):.2f}%)  '
              f'p99 {np.percentile(vals,99):.3f} ms  max {vals.max():.3f} ms')
    i = np.argmax(wall)
    print(f'  worst wall step: CPU {cpu[i]:.3f} ms, other {wall[i]-cpu[i]:.3f} ms')
    print(f'  missed ticks {missed}; log intervals >=10 ms {np.count_nonzero(gaps>=10)}, '
          f'max {gaps.max(initial=0):.3f} ms')
    if reason != 'completed' or missed or not max_step < 5:
        print('  FAIL: dry-run criteria not met')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    for directory in parser.parse_args().directories:
        report(directory)
