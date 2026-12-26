"""Independent rerun using the author's full Python process() and its original metric path."""
from solve_batch import OUT, key, BASE
from concurrent.futures import ProcessPoolExecutor
from run import process
import json
import numpy as np
from pathlib import Path

def check(job):
    file, short, method=job
    p=OUT/'input'/file
    name=key({'file':file})+'.npz'
    dst=OUT/'reference'/short
    dst.mkdir(parents=True,exist_ok=True)
    cfg={'collision':True} if short=='qp' else {}
    stats=process(('regression',str(p),None,cfg,str(dst),method,570.,200.,10.))
    with np.load(OUT/'metrics'/name) as data, np.load(dst/name) as ref:
        if short=='qp':
            q=data['qp_q']
        else:
            with np.load(OUT/short/name) as z: q=z['q']
        y=data[short]
        failed=(y[:,:4]>[1,.5,1,.5]).any(axis=1)
        ref_failed=(ref['errors']>[1,.5]).any(axis=(1,2))
        qd=data[short+'_qd']
        original=np.column_stack([ref['errors'].reshape(len(q),4),ref['errors_total'].reshape(len(q),4),ref['clearance']])
        result=dict(file=file,method=short,steps=len(q),errors=int(failed.sum()),reference_errors=stats['failed_frames'],
                    differing_steps=int(np.count_nonzero(failed!=ref_failed)),max_joint_si=float(abs(q-ref['q']).max()),
                    max_metric_delta=abs(y-original).max(0).tolist(),
                    peak_velocity_delta=float(abs(qd-ref['qd']).max()))
        return result

if __name__=='__main__':
    tests=[('opensmall_20260905_1415/raw_episode_000055.hdf5','v5','scheme5'),
           ('opensmall_20260905_1415/raw_episode_000055.hdf5','r570','reach'),
           ('OpenSmall_20260827_1620/raw_episode_000000.hdf5','qp','wbc-qp')]
    with ProcessPoolExecutor(2) as pool:
        out=list(pool.map(check,tests))
    (OUT/'reference/results.json').write_text(json.dumps(out,indent=2))
    print(json.dumps(out,indent=2))
    for r in out:
        assert r['differing_steps']==0
        if r['method']!='qp':
            assert r['max_joint_si']<1e-10 and max(r['max_metric_delta'])<1e-7
