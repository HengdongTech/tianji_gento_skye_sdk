"""Merge V5 gain sweeps and rank full runs by continuity and TCP accuracy."""
import csv
from statistics import mean
from pathlib import Path

root = Path(__file__).resolve().parent/'out'
dest = root/'k_body_final'
rows = []
for folder in ['k_body_scan','k_body_refine','k_body_final']:
    with (root/folder/'episodes.csv').open() as f:
        rows.extend(csv.DictReader(f))

def write(name,data):
    with (dest/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0].keys())
        w.writeheader()
        w.writerows(data)

stats=[]
for k in sorted({r['k_body'] for r in rows}):
    group=[r for r in rows if r['k_body']==k]
    assert len({(r['dataset'],r['split']) for r in group})==len(group)
    counts={c:sum(int(float(r[c])) for r in group) for c in ['frames','failure','held','timeouts','missing']}
    complete=all(r['mean_mm'] for r in group)
    tested=len(group)==12
    clean=not any(counts[c] for c in ('failure','timeouts','missing'))
    if clean and not tested:
        raise ValueError(f'Missing holdout for {k}')
    def aggregate(c,func=mean,split=None):
        values=[float(r[c]) for r in group if r[c] and (not split or r['split']==split)]
        return round(func(values),5) if values and complete else None
    step=aggregate('max_arm_step_deg',max)
    status='timeout' if not complete else 'failed' if not clean else 'over6' if step>6 else 'pass'
    stats.append(dict(k_body=k,status=status,episodes=len(group),**counts,
                      mean_mm=aggregate('mean_mm'),p95_mm=aggregate('p95_mm'),
                      peak_mm=aggregate('peak_mm',max),mean_deg=aggregate('mean_deg'),
                      max_step_deg=step,ik_peak_mm=aggregate('ik_peak_mm',max),
                      train_mm=aggregate('mean_mm',split='train'),test_mm=aggregate('mean_mm',split='test'),
                      holdout_mm=aggregate('mean_mm',split='holdout')))
stats.sort(key=lambda r:(['pass','over6','failed','timeout'].index(r['status']),r['mean_mm'] or 1e9))
write('ranking.csv',stats)
write('all_episodes.csv',rows)
