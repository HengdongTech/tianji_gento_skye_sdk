"""Local-only diagnostics on already recorded Home inputs. No changes to upstream files."""
from pathlib import Path
import json,sys,os
from concurrent.futures import ProcessPoolExecutor,as_completed
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
import h5py
import numpy as np
D=Path(__file__).resolve().parent/'out/apex/home702'
OUT=D/'diag65'
sys.path.insert(0,str(D/'ref/wbc_alg'))
import run,solver
from unittest.mock import patch
base=solver.WBC

def trial(job):
    row,mode=job
    dest=OUT/mode
    path=D/'input'/row['file']
    name=path.parent.name+'__'+path.stem
    done=dest/(name+'.json')
    if done.exists(): return json.loads(done.read_text())['failed_frames']
    diag=[]
    class Observe(base):
        def step(self,target,prev,dt):
            a,b=self.fail1,self.fail2
            result=super().step(target,prev,dt)
            diag.append([self.fail1-a,self.fail2-b])
            return result
        def solve_levels(self,J,v,lo,hi,d,g,exact_box=False):
            if mode=='no_acc_box':
                lo,hi,_=self.bounds()
            return super().solve_levels(J,v,lo,hi,d,g,exact_box)
    if mode=='half':
        copy=OUT/'half_inputs'/row['file']
        copy.parent.mkdir(parents=True,exist_ok=True)
        with h5py.File(path) as f,h5py.File(copy,'w') as g:
            ns=f['states/timestamp_ns'][:].astype('int64')
            g['states/values']=f['states/values'][:]
            g['states/timestamp_ns']=ns[0]+2*(ns-ns[0])
        path=copy
    removed=0
    if mode=='dedup':
        copy=OUT/'dedup_inputs'/row['file']
        copy.parent.mkdir(parents=True,exist_ok=True)
        with h5py.File(path) as f,h5py.File(copy,'w') as g:
            ns=f['states/timestamp_ns'][:]
            x=f['states/values'][:]
            joint=x[:,[16,18,17,*range(7),*range(8,15)]]
            keep=np.r_[True,(np.diff(joint,axis=0)!=0).any(axis=1)]
            keep[-1]=True
            removed=int((~keep).sum())
            g['states/values']=x[keep]
            g['states/timestamp_ns']=ns[keep]
        path=copy
    settings={}
    with patch.object(solver,'WBC',Observe):
        r=run.process(('regression',str(path),None,settings,str(dest),'wbc-qp',570.,200.,10.))
    r['removed']=removed
    r['qp_ticks']=[[i,*v] for i,v in enumerate(diag) if any(v)]
    if mode=='baseline':
        with np.load(dest/(name+'.npz')) as x,np.load(D/'default'/(name+'.npz')) as y:
            assert all(np.array_equal(x[k],y[k]) for k in ['t','q','errors'])
    done.write_text(json.dumps(r,allow_nan=False))
    return r['failed_frames']

if __name__=='__main__':
    rows=[r for r in json.loads((D/'paired.json').read_text()) if r['default']['bad']]
    assert len(rows)==65
    rows.sort(key=lambda r:-r['n'])
    jobs=[]
    for mode in sys.argv[1:]:
        assert mode in ['baseline','no_acc_box','half','dedup']
        (OUT/mode).mkdir(exist_ok=True,parents=True)
        jobs.extend((r,mode) for r in rows)
    with ProcessPoolExecutor(21) as pool:
        futures={pool.submit(trial,j):j for j in jobs}
        for i,f in enumerate(as_completed(futures),1):
            r,m=futures[f]
            print(i,m,r['file'],f.result(),flush=True)
