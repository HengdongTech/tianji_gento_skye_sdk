"""Offline only. Change just the 570 mm projection in the SDK solver on logged targets.

Run from the project root with OPENBLAS_NUM_THREADS=1 wbc_alg/cpp/build/.venv/bin/python
-B work/orin_wbc/reach570_three_live/projection.py. Source indices start at zero.
The phase-0 command is the closest logged start pose, not a separately saved IK seed.
"""
from pathlib import Path
import json
import sys
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'wbc_alg'))
import scheme5_reach as s5
from prepare_reach570 import errors, Robot

RUNS = {'flip71-1x.ezENY2XX': 781, '000049-1x.8OLLJbpu': 1306, '000001-1x.gCZb7Itv': 897}
DT = .020


def segments(mask):
    idx = np.flatnonzero(mask)
    return [[int(s[0]), int(s[-1])] for s in np.split(idx, np.where(np.diff(idx)>1)[0]+1) if len(s)]


def solve(seed, targets, reach):
    solver = s5.Scheme5(seed.copy(), targets[0], reach=reach)
    project = s5.project
    rows, before, changes, selected = [], [], [], []
    failure = None
    arms = solver.kin.arms
    track, legal = arms.track, arms.legal
    attempted, checked = [], []

    def observe_legal(side, q):
        checked.append(q.copy())
        return legal(side, q)

    def observe_track(side, goal, *args):
        checked.clear()
        result = track(side, goal, *args)
        info = dict(side=('left', 'right')[side], success=result[0] is not None,
                    attempted_offsets=result[3], sdk_candidates=len(checked))
        if checked and result[0] is None:
            qs = np.asarray(checked)
            info.update(joint_min_deg=qs.min(axis=0), joint_max_deg=qs.max(axis=0),
                        software_lower_deg=arms.lo[side], software_upper_deg=arms.hi[side],
                        below_lower_counts=(qs<arms.lo[side]).sum(axis=0),
                        above_upper_counts=(qs>arms.hi[side]).sum(axis=0))
        attempted.append(info)
        return result

    def watch(kin, want, target, threshold, lo, hi):
        # Same candidate and per-axis clipping as Scheme5.step without the projection.
        unprojected = np.clip(want, lo, hi)
        projected = project(kin, want, target, threshold, lo, hi)
        before.append(s5.distances(kin, unprojected, target))
        changes.append(projected - unprojected)  # body units mm and degrees
        selected.append(projected)
        return projected

    try:
        with (patch.object(s5, 'project', watch),
              patch.object(arms, 'track', observe_track),
              patch.object(arms, 'legal', observe_legal)):
            for i, goal in enumerate(targets):
                attempted.clear()
                solver.step(goal, targets[max(0, i-1)], DT)
                if solver.fail2 or not np.isfinite(solver.q).all():
                    raise RuntimeError(f'Invalid paired run at frame {i}, timeout or nonfinite result')
                if solver.fail1:
                    failure = dict(index=i, recorded_s=i*DT, reason='no valid IK candidate',
                                   attempts=attempted.copy())
                    break
                rows.append(solver.q.copy())
    finally:
        solver.close()
    solved = np.asarray(rows).reshape(-1,17)
    summary = dict(solved=len(solved), failure=failure)
    if len(solved):
        error = errors(Robot(), solved, targets[:len(solved)])
        summary.update(peak_tcp_mm_deg=error.max(axis=(0,1)),
                       tcp_over_1mm_or_half_deg=(error>[1.,.5]).any(axis=(1,2)).sum())
    if reach is not None:
        d = np.array(before)
        delta = np.array(changes)
        changed = (abs(delta)>1e-8).any(axis=1)
        actual = np.c_[solved[:,0]*1000, np.degrees(solved[:,1:3])]
        used = np.max(abs(np.array(selected)[:len(solved)]-actual),axis=1)<1e-8
        summary.update(project_calls=len(before), unprojected_candidate_peak_mm=d.max(axis=0),
                       above_reach=(d>reach).any(axis=1).sum(), changed_candidates=changed.sum(),
                       changed_and_accepted=(changed[:len(used)] & used).sum(),
                       changed_ranges_inclusive=segments(changed), peak_projection_mm_deg_deg=abs(delta).max(axis=0))
    return solved, summary


def compare(a,b):
    n = min(len(a),len(b))
    if not n:
        return dict(common=0)
    delta = abs(a[:n]-b[:n])
    return dict(common=n, lift_mm=delta[:,0].max()*1000, angle_deg=np.degrees(delta[:,1:].max()),
                different_frames_above_1e_8=(delta.max(axis=1)>1e-8).sum())


def peak_distance(q):
    model = Robot()
    values = []
    for row in q:
        model.kinematics(row)
        values.append(1000*model.distances())
    return np.max(values,axis=0) if values else None


def run(name,n):
    path = HERE/'logs/online_logs'/name
    key = name.split('-')[0]
    assert f'name={key} mode=--execute speed=1 reason=completed' in (path/'result.txt').read_text()
    ik = np.loadtxt(path/'ik.csv',delimiter=',',skiprows=1)
    first = np.loadtxt(path/'sent.csv',delimiter=',',skiprows=1,max_rows=1)
    assert ik.shape==(n,71) and np.array_equal(ik[:,0],np.arange(n)) and np.isfinite(ik).all()
    assert first[3]==0 and np.isfinite(first).all()
    goals, raw, seed = ik[:,39:].reshape(-1,2,4,4), ik[:,5:22], first[5:22]
    on, projected = solve(seed, goals, 570.)
    off, unprojected = solve(seed, goals, None)
    right_j2 = np.degrees(raw[:,11])
    if unprojected['failure'] is not None:
        unprojected['failure']['live_raw_right_j2_deg'] = right_j2[len(off)]
    return dict(run=name, frames=n, projected=projected, off=unprojected, on_vs_raw=compare(on,raw),
                live_raw_right_j2_min_deg=right_j2.min(), live_raw_right_j2_min_index=right_j2.argmin(),
                on_vs_off=compare(on,off), live_raw_peak_mm=peak_distance(raw), off_peak_mm=peak_distance(off))


if __name__=='__main__':
    result = {name.split('-')[0]: run(name,n) for name,n in RUNS.items()}
    content = json.dumps(result,indent=2,allow_nan=False,default=lambda x:x.tolist())+'\n'
    (HERE/'projection.json').write_text(content)
    print(content,end='')
