"""Run the unmodified 22701ff regression evaluator on a frozen Home cohort."""
import argparse
import csv
import hashlib
import json
import os
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import h5py
import numpy as np

root=Path(__file__).resolve().parents[1]
out=root/'sim/out/apex/home702'
sys.path.insert(0,str(out/'ref/wbc_alg'))
from run import process

def prepare(job):
    data,row=job
    rel=row['file']
    i=int(row['action_idx'])
    path=out/'input'/rel
    path.parent.mkdir(exist_ok=True,parents=True)
    with h5py.File(data/rel) as f:
        ns=f['states/timestamp_ns'][:].astype('int64')
        first=int(f['actions/timestamp_ns'][0])
        assert len(ns)==int(row['n']) and int(np.argmin(abs(ns-first)))==i
        assert abs(ns[i]-first)<=20_000_000 and np.all(np.diff(ns)>0)
        ns=ns[i:]
        x=f['states/values'][i:]
        assert x.shape==(len(ns),21) and np.isfinite(x).all()
    sha=hashlib.sha256(ns.tobytes()+x.tobytes()).hexdigest()
    if path.exists():
        with h5py.File(path) as f:
            assert np.array_equal(ns,f['states/timestamp_ns'][:]) and np.array_equal(x,f['states/values'][:])
    else:
        with h5py.File(path.with_suffix('.tmp'),'w') as g:
            g['states/timestamp_ns']=ns
            g['states/values']=x
        path.with_suffix('.tmp').replace(path)
    return dict(file=rel,start=i,frames=len(ns),seconds=float((ns[-1]-ns[0])*1e-9),sha256=sha)

def evaluate(job):
    row,method=job
    path=out/'input'/row['file']
    folder=out/method
    name=path.parent.name+'__'+path.stem
    dest=folder/(name+'.json')
    if not dest.exists():
        cfg={'collision':True} if method=='wbc-qp' else {}
        result=process(('regression',str(path),None,cfg,str(folder),method,570.,200.,10.))
        assert result['episode']==name and result['frames']==len(np.arange(0,row['seconds'],.005))
        result['sha256']=row['sha256']
        dest.with_suffix('.tmp').write_text(json.dumps(result,allow_nan=False))
        dest.with_suffix('.tmp').replace(dest)
    result=json.loads(dest.read_text())
    assert result['sha256']==row['sha256']
    return result['frames'],result['failed_frames']

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data',type=Path)
    parser.add_argument('--workers',type=int,default=22)
    args=parser.parse_args()
    start=time.monotonic()
    with (root/'docs/IK_Home_screen.csv').open(encoding='utf-8-sig') as f:
        selected=[r for r in csv.DictReader(f) if r['aligned_match']=='True']
    with (root/'docs/IK_Home_results.csv').open(encoding='utf-8-sig') as f:
        tested={r[1]:int(r[3]) for r in csv.reader(f) if r[0]=='动作对齐' and r[2]=='是'}
    assert len(selected)==len(tested)==702 and all(tested[r['file']]==int(r['action_idx']) for r in selected)
    with ProcessPoolExecutor(7) as pool:
        rows=list(pool.map(prepare,[(args.data,r) for r in selected]))
    assert sum(r['frames'] for r in rows)==1174242
    (out/'manifest.json').write_text(json.dumps(rows,indent=2))
    print('prepared',len(rows),'seconds',round(time.monotonic()-start,1),flush=True)
    rows.sort(key=lambda r:('1045/raw_episode_000049' not in r['file'],-r['seconds']))
    jobs=[(r,m) for r in rows for m in ('wbc-qp','scheme5')]
    failed=0
    with ProcessPoolExecutor(args.workers) as pool:
        futures={pool.submit(evaluate,j):j for j in jobs}
        for i,f in enumerate(as_completed(futures),1):
            r,m=futures[f]
            try:
                n,bad=f.result()
                print(i,round(time.monotonic()-start,1),m,r['file'],n,bad,flush=True)
            except Exception:
                traceback.print_exc()
                print('ERROR',m,r['file'],flush=True)
                failed+=1
    print('done',len(jobs),'errors',failed,flush=True)
    if failed: raise SystemExit(1)

if __name__=='__main__':
    main()
