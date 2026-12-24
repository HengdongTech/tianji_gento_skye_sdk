"""Kinematics-only V5 ablation. Try nearby yaw after both standard attempts fail."""
import argparse
import json
import time

import numpy as np

from live import Solver, config, read, v5
from solve import OUT


def rescue(solver, target):
    # On failure V5 leaves the previous body, joints and elbow angles intact.
    choices = []
    for delta in (.25, -.25, .5, -.5, 1., -1.):
        body = solver.b + [0, 0, delta]
        if not solver.kin.lo[2] <= body[2] <= solver.kin.hi[2]:
            continue
        arms = []
        for i, base in enumerate(solver.kin.bases(body)):
            local = np.linalg.inv(base) @ target[i]
            q, phi, step, _ = solver.kin.arms.track(i, local, solver.q[i], solver.phi[i])
            # Only additional candidates must pass this strict step check.
            if q is None or step > solver.args.step_limit_deg:
                break
            arms.append((q, phi, step))
        if len(arms) == 2:
            score = max(a[2] for a in arms) + .02 * abs(delta)
            choices.append((score, body, arms))
    if not choices:
        return False
    _, solver.b, arms = min(choices, key=lambda item: item[0])
    solver.q = np.array([a[0] for a in arms])
    solver.phi = [a[1] for a in arms]
    return True


def evaluate(path, data, gains, retry):
    _, t, body, q, targets = data
    args = config(v5, path)
    args.sdk_k_body = gains
    solver = Solver(v5, args, body[0], q[0], targets[0])
    failed, attempted, ms, steps = [], [], [], []
    try:
        for i, target in enumerate(targets):
            previous = solver.q.copy()
            start = time.perf_counter()
            fail = solver.step(target)[0][0]
            if retry and fail:
                attempted.append(i)
                fail = not rescue(solver, target)
            ms.append(1000*(time.perf_counter()-start))
            steps.append(np.max(np.abs(solver.q-previous)))
            if fail:
                failed.append(i)
    finally:
        solver.worker.close()
        solver.worker.proc.join()
    return dict(k_body=gains, retry=retry, frames=len(t), retries=len(attempted),
                failed=len(failed), first_failed_s=float(t[failed[0]]) if failed else None,
                max_step_deg=float(max(steps)), timeouts=solver.worker.timeouts,
                p99_ms=float(np.percentile(ms,99)), peak_ms=max(ms),
                over_interval=int(np.sum(np.array(ms[:-1]) > np.diff(t)*1000)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('episode')
    path = parser.parse_args().episode
    data = read(path)
    runs = [evaluate(path, data, [.5,3,yaw], retry)
            for yaw, retry in [(1,False),(1.5,False),(1.5,True)]]
    (OUT/'yaw_probe.json').write_text(json.dumps(dict(episode=path,runs=runs),indent=2)+'\n')
