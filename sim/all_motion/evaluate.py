"""Score all three raw solves on identical targets; separately exercise the 1x publisher."""
from solve_batch import BASE, ROOT, OUT, atomic, key
import argparse
import json
import subprocess
import sys
import tempfile
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache
import numpy as np

MODEL = ROOT/'wbc_alg/cpp/build/models'
HISTORY = {'r570': ('reach570/regression_reach','reach'), 'v5': ('scheme5','scheme5')}


@lru_cache(None)
def historical():
    records=json.loads((BASE/'reach570/verified.json').read_text())
    return {row['file']:row for row in records}


def sdk(row, method):
    name=key(row)+'.npz'
    if row['old']:
        folder,label=HISTORY[method]
        record=historical()[row['file']]
        assert row['sha256']==record['sha256']
        with np.load(BASE/folder/name) as z:
            return z['q'],z['qd'],[record[label]['counter1'],record[label]['counter2']]
    with np.load(OUT/method/name) as z:
        assert row['sha256']==z['digest'].item()
        q=z['q']
        return q,np.diff(q,axis=0,prepend=z['initial'][None])/.005,z['counts'][-1]


def score(row):
    name=key(row)+'.npz'
    dest=OUT/'metrics'/name
    if dest.exists():
        with np.load(dest) as r:
            assert r['digest'].item()==row['sha256']
        return 'cached'
    with np.load(OUT/'targets'/name) as z:
        assert row['sha256']==z['digest'].item()
        raw,goal,seed=z['raw'],z['goal'],z['q0']
    n=len(goal)
    assert n==len(np.arange(0,row['seconds'],.005))
    args=[raw.reshape(n,32),goal.reshape(n,32)]
    fields={'digest':row['sha256']}
    for m in ('v5','r570'):
        q,qd,counters=sdk(row,m)
        assert q.shape==(n,17) and qd.shape==q.shape
        args.append(q)
        fields[m+'_qd']=qd
        fields[m+'_counts']=counters
    content=seed.astype('<f8').tobytes()+np.column_stack(args).astype('<f8',copy=False).tobytes()
    data=subprocess.run([OUT/'score',MODEL,str(n),'2'],input=content,stdout=subprocess.PIPE,check=True)
    y=np.frombuffer(data.stdout,dtype='<f8').reshape(n,69)
    assert np.isfinite(y).all()
    fields.update(qp_q=y[:,:17],qp_qd=y[:,17:34],qp_counts=y[:,34:39].astype(np.int32),
                  qp=y[:,39:49],v5=y[:,49:59],r570=y[:,59:69])
    atomic(dest,**fields)
    return ' '.join(f'{m}={int(np.any(fields[m][:,:4]>[1,.5,1,.5],axis=1).sum())}' for m in ['qp','v5','r570'])


def stream(row):
    name=key(row)
    dest=OUT/'stream_results'/(name+'.json')
    if dest.exists():
        assert json.loads(dest.read_text())['digest']==row['sha256']
        return 'cached'
    with np.load(OUT/'r50'/(name+'.npz')) as z, np.load(OUT/'targets'/(name+'.npz')) as inp:
        assert z['digest'].item()==inp['digest'].item()==row['sha256']
        seed=inp['q0']
        goal=inp['goal']
        q=z['q']
        fail=np.flatnonzero(z['counts'].any(axis=1))
        n=len(q)
        assert len(goal[::4])==n
        frames=np.column_stack([q,goal[::4].reshape(n,32)])
    with tempfile.NamedTemporaryFile(dir=OUT,suffix='.bin') as tmp:
        tmp.write(seed.astype('<f8').tobytes())
        tmp.write(frames.astype('<f8',copy=False).tobytes())
        tmp.flush()
        output=dest.with_suffix('.tmp')
        cmd=[OUT/'stream',MODEL,tmp.name,output]
        if fail.size: cmd.append(str(fail[0]))
        subprocess.run(cmd,stdout=subprocess.DEVNULL,check=True)
        result=json.loads(output.read_text())
    assert result['requested']==n and result['over']<=result['matched']<=n
    if result['ok']:
        assert result['accepted']==n and not fail.size
    result.update(digest=row['sha256'],remaining_grid_steps=(len(goal)-1)%4,
                  ik_failure_index=int(fail[0]) if fail.size else None)
    output.write_text(json.dumps(result,allow_nan=False)+'\n')
    output.replace(dest)
    return result['reason']


def evaluate(row,actions):
    return [f'{f.__name__} {f(row)}' for f in (score,stream) if f.__name__ in actions]


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('actions',nargs='+',choices=['score','stream'])
    p.add_argument('--match',default='')
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--follow',action='store_true',help='consume completed SDK solves until the SDK job exits')
    a=p.parse_args()
    pending={key(r):r for r in json.loads((OUT/'manifest.json').read_text()) if a.match in r['file']}
    t=time.monotonic()
    errors=0
    done=0
    with ProcessPoolExecutor(a.workers) as pool:
        futures={}
        while pending or futures:
            available={f.stem for f in (OUT/'r50').glob('*.npz')}
            ready=[r for k,r in pending.items() if k in available]
            ready.sort(key=lambda r:-r['seconds'])
            for row in ready:
                del pending[key(row)]
                futures[pool.submit(evaluate,row,a.actions)]=row
            if futures:
                for f in as_completed(tuple(futures)):
                    row=futures.pop(f)
                    done+=1
                    try:
                        msg=f.result()
                    except Exception:
                        errors+=1
                        msg='ERROR '+traceback.format_exc()
                    print(done,round(time.monotonic()-t,1),key(row),msg,flush=True)
                    if not pending or len(futures)>=2*a.workers: continue
                    break
            elif pending:
                if not a.follow or '\nerrors ' in (OUT/'solve.log').read_text(): break
                time.sleep(2)
    print('done',done,'missing',len(pending),'errors',errors,flush=True)
    sys.exit(bool(errors or pending))
