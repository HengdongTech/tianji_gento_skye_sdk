"""Exercise the six built-in stress cases and 40 seeded motions. Never connects to ROS."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import io
from pathlib import Path
import subprocess
import sys

sys.path.append(str(Path(__file__).resolve().parents[1]))
from run_robot import EpisodeSource, recorded_q, DT
from collision import SelfCollision
from robot import Robot
from target_filter import TargetFilter
from solver import WBC, Params
from run import random_targets, stress_targets
import numpy as np

STRESS = ('right_hand_to_chest','left_hand_to_chest','arms_cross','hands_together',
          'right_hand_to_head','left_hand_to_column')


def run_case(args):
    exe, model, initial, case = args
    source = random_targets if case.isdigit() else stress_targets
    _, targets, start = source(case, initial, Robot(), 200)
    filt = TargetFilter(targets[0], 10.)
    prev = targets[0]
    rows = []
    for raw in targets:
        target = filt.step(raw, DT)
        rows.append(np.concatenate((target.ravel(), prev.ravel())))
        prev = target
    inp = io.StringIO()
    print(len(rows), 1, file=inp)
    np.savetxt(inp, start, fmt='%.17g')
    np.savetxt(inp, rows, fmt='%.17g')
    out = subprocess.run([exe, model, '--timing'], input=inp.getvalue(), stdout=subprocess.PIPE, text=True, check=True)
    result = np.loadtxt(io.StringIO(out.stdout), ndmin=2)
    if result.shape != (len(rows),40) or not np.isfinite(result).all():
        raise ValueError('bad solver output')
    check = SelfCollision()
    q, v = result[:,:17], result[:,17:34]
    w = WBC(start, Params(collision=False))
    lo = np.min([check.minimum(x) for x in q], axis=0)*1000
    ok = (np.all(abs(v)<=w.speed+1e-7)
          and np.all(abs(np.diff(v,axis=0,prepend=np.zeros((1,17)))) <= w.acc*DT+1e-6)
          and np.all(lo >= [9.99,2.99]))
    return case, len(q), lo, ok, int(result[-1,38]), result[:,39]


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--exe', type=Path, required=True)
    p.add_argument('--model', type=Path, required=True)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--episode', type=Path)
    group.add_argument('--initial-csv', type=Path)
    p.add_argument('--jobs', type=int, default=2)
    p.add_argument('--stress-only', action='store_true', help='Only the six near-collision motions')
    opt = p.parse_args()
    if opt.initial_csv:
        import csv
        with opt.initial_csv.open(encoding='utf-8-sig', newline='') as f:
            rows = csv.reader(f)
            next(rows)
            initial = np.array(next(rows)[3:20],float)
    else:
        initial = recorded_q(EpisodeSource(opt.episode).states[0])
    print('Initial posture', initial, flush=True)
    cases = list(STRESS)
    if not opt.stress_only:
        cases.extend(str(k) for k in range(40))
    with ProcessPoolExecutor(max_workers=opt.jobs) as pool:
        results = list(pool.map(run_case, [(opt.exe.resolve(),opt.model,initial,c) for c in cases]))
    failed = []
    for name,n,lo,ok,brakes,ms in results:
        print(name, n, 'min body/hand mm',lo, 'brakes', brakes, 'max solver ms', round(ms.max(), 3),
              'OK' if ok else 'FAIL')
        if not ok:
            failed.append(name)
    print('Steps:', sum(r[1] for r in results), 'min clearance mm:', np.min([r[2] for r in results],axis=0))
    ms = np.concatenate([r[5] for r in results])
    print('Offline solver only, jobs', opt.jobs, 'mean/p99/max ms',
          np.array([ms.mean(), np.percentile(ms, 99), ms.max()]), '>=5 ms', np.sum(ms >= 5.))
    if failed:
        raise SystemExit(f'check failed: {failed}')
